"""Executable S4 preparation components."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import json
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import multiprocessing as mp
from typing import Iterable, Mapping, Sequence

import numpy as np
import torch

from .contact_environment import (AirframeModel, CTBRActionConfig, ContactEnvironment,
                                  ContactTaskSpec, EpisodeRecipe, PlatformSpec)
from .contact_proxy import load_proxy_airframe, proxy_airframe, proxy_summary
from .contact_recipes import WorldFrameRecipe
from .contact_scorer_v2 import ContactScorerV2Config


def _episode_recipe_dict(recipe: EpisodeRecipe) -> dict:
    return {"recipe_id": recipe.recipe_id, "standoff_m": recipe.standoff_m,
            "tangent_offset_m": recipe.tangent_offset_m.tolist(),
            "inward_speed_m_s": recipe.inward_speed_m_s,
            "attitude_error_deg": recipe.attitude_error_deg.tolist(),
            "tangent_velocity_m_s": recipe.tangent_velocity_m_s.tolist(),
            "body_rate_rad_s": recipe.body_rate_rad_s.tolist()}


def _proxy_process_main(connection, proxy_path: str, observation_variant: str,
                        action_config: tuple[float, float, float], seed: int | None = None):
    if seed is not None:
        import random
        random.seed(seed)
        np.random.seed(seed)
        torch.manual_seed(seed)
    platform = PlatformSpec.m2_inclined_27p5()
    airframe = load_proxy_airframe(Path(proxy_path))
    config = CTBRActionConfig(*action_config)
    worker = ContactEnvironment(airframe, platform, (EpisodeRecipe("process-worker"),),
                                action_config=config, observation_variant=observation_variant)
    while True:
        message = connection.recv()
        if message[0] == "close":
            return
        if message[0] == "reset":
            recipe = EpisodeRecipe(**message[1])
            observation = worker.reset(recipe)
            connection.send({"policy": observation["policy"].cpu().numpy(),
                             "critic": observation["critic"].cpu().numpy()})
            continue
        if message[0] == "observe":
            observation = worker.observation()
            connection.send({"policy": observation["policy"].cpu().numpy(),
                             "critic": observation["critic"].cpu().numpy()})
            continue
        if message[0] == "step_many":
            action = np.asarray(message[1], dtype=float)
            physics_steps = 0
            for _ in range(int(message[2])):
                worker.backend.set_action(action)
                physics_steps += len(worker.backend.step_control())
            connection.send(physics_steps)
            continue
        if message[0] != "step":
            raise ValueError(f"Unknown proxy worker message: {message[0]}")
        observation, reward, terminated, truncated, info = worker.step(np.asarray(message[1], dtype=float)[None])
        connection.send({"policy": observation["policy"].cpu().numpy(),
                         "critic": observation["critic"].cpu().numpy(),
                         "reward": reward.cpu().numpy(), "terminated": terminated.cpu().numpy(),
                         "truncated": truncated.cpu().numpy(), "info": info})


@dataclass(frozen=True)
class CurriculumStage:
    name: str
    source: str
    normal_distance_range_m: tuple[float, float]
    tangent_speed_scale: float
    description: str
    difficulty_range: tuple[float, float] | None = None


DEFAULT_REVERSE_CURRICULUM = (
    CurriculumStage("terminal_ignition", "synthetic_terminal", (.003, .007), 0.,
                    "Short free flight from an aligned non-contact state."),
    CurriculumStage("near_board", "native_or_witness", (.03, .10), .35,
                    "Begin from validated near-board states without teacher actions."),
    CurriculumStage("witness_neighborhood", "native_witness_bank", (.10, .25), .65,
                    "Expand around independently validated witness resets."),
    CurriculumStage("approach", "frozen_world_recipe", (.25, .50), 1.0,
                    "Expand to the frozen world-frame approach distribution."),
)


# Each interval shares its upper reset parameters with the next lower endpoint.
ROUND4_CURRICULUM = tuple(
    CurriculumStage(name, "interpolated_reset", distances, end, "Continuous difficulty", (start, end))
    for name, distances, start, end in (
        ("terminal_ignition", (.005, .015), 0., .04),
        ("short_approach", (.015, .040), .04, .15),
        ("near_board", (.040, .100), .15, .40),
        ("witness_neighborhood", (.100, .250), .40, .80),
        ("extended_approach", (.250, .500), .80, 1.),
    )
) + (DEFAULT_REVERSE_CURRICULUM[-1],)


class ReverseCurriculumSampler:
    """Sample reset states from reverse curriculum stages without actions."""

    def __init__(self, recipes: Sequence[WorldFrameRecipe], platform: PlatformSpec,
                 seed: int = 20261206, stages: Sequence[CurriculumStage] = DEFAULT_REVERSE_CURRICULUM,
                 stage_ratios: Mapping[str, float] | None = None):
        if not recipes:
            raise ValueError("At least one frozen WorldFrameRecipe is required")
        self.recipes = tuple(recipes)
        self.platform = platform
        self.stages = tuple(stages)
        self.rng = np.random.default_rng(seed)
        self.index = 0
        self.stage_ratios = None
        if stage_ratios is not None:
            self.set_stage_ratios(stage_ratios)

    def set_stage_ratios(self, ratios: Mapping[str, float]) -> None:
        if not ratios or any(value < 0 for value in ratios.values()):
            raise ValueError("Curriculum stage ratios must be non-negative and non-empty")
        known = {stage.name for stage in self.stages}
        if any(name not in known for name in ratios):
            raise ValueError("Curriculum ratio names must match registered stages")
        total = float(sum(ratios.values()))
        if total <= 0:
            raise ValueError("At least one curriculum stage ratio must be positive")
        self.stage_ratios = {name: float(value) / total for name, value in ratios.items() if value > 0}

    def sample(self, stage: str | None = None,
               stage_ratios: Mapping[str, float] | None = None) -> EpisodeRecipe:
        if stage is not None:
            chosen = next((item for item in self.stages if item.name == stage), None)
        else:
            if stage_ratios is not None:
                self.set_stage_ratios(stage_ratios)
            if self.stage_ratios is None:
                chosen = self.stages[self.index % len(self.stages)]
            else:
                names = list(self.stage_ratios)
                chosen_name = str(self.rng.choice(names, p=[self.stage_ratios[name] for name in names]))
                chosen = next(item for item in self.stages if item.name == chosen_name)
        if chosen is None:
            raise ValueError(f"Unknown curriculum stage: {stage}")
        world = self.recipes[int(self.rng.integers(len(self.recipes)))]
        base = world.to_episode_recipe(self.platform)
        if chosen.name == "approach":
            from dataclasses import replace
            self.index += 1
            return replace(base, recipe_id=f"{world.recipe_id}__approach")
        distance = float(self.rng.uniform(*chosen.normal_distance_range_m))
        if chosen.difficulty_range is not None:
            difficulty = np.interp(distance, chosen.normal_distance_range_m, chosen.difficulty_range)
            blend = float(difficulty)
            speed = (1 - blend) * self.rng.uniform(.12, .18) + blend * base.inward_speed_m_s
            # Bound the uphill entry velocity to that of the ignition segment.
            # Blending with the frozen entry velocity removes it at the far end.
            gravity = (self.platform.rotation.T @ np.array([0., 0., -9.81]))[:2]
            uphill = -gravity * min(distance / speed, .05) + self.rng.uniform(-.015, .015, 2)
            tangent = (1 - blend) * uphill + blend * base.tangent_velocity_m_s
            aim = (1 - blend) * self.rng.uniform(-.008, .008, 2)
            offset = aim + (self.platform.rotation.T @ world.world_tangent_offset_m)[:2] - tangent * distance / speed
            attitude = (1 - blend) * self.rng.uniform(-.35, .35, 3) + blend * base.attitude_error_deg
            self.index += 1
            return EpisodeRecipe(f"{world.recipe_id}__{chosen.name}", distance, offset, speed,
                                 attitude, tangent, blend * base.body_rate_rad_s)
        if chosen.name == "terminal_ignition":
            speed = float(self.rng.uniform(.12, .18))
            gravity = self.platform.rotation.T @ np.array([0., 0., -9.81])
            tangent = -gravity[:2] * distance / speed + self.rng.uniform(-.015, .015, 2)
            self.index += 1
            return EpisodeRecipe(f"{world.recipe_id}__terminal_ignition", distance,
                                 self.rng.uniform(-.008, .008, 2), speed,
                                 self.rng.uniform(-.35, .35, 3), tangent)
        platform_rotation = self.platform.rotation
        azimuth = np.deg2rad(world.approach_azimuth_deg)
        approach_direction = (-np.cos(azimuth) * platform_rotation[:, 0]
                              + np.sin(azimuth) * platform_rotation[:, 1])
        tangent_velocity_world = (world.world_horizontal_speed_m_s
                                  * chosen.tangent_speed_scale * approach_direction)
        tangent_velocity = (platform_rotation.T @ tangent_velocity_world)[:2]
        upstream_offset_world = -tangent_velocity_world * distance / max(base.inward_speed_m_s, 1e-9)
        tangent_offset = (platform_rotation.T @ (upstream_offset_world + world.world_tangent_offset_m))[:2]
        if chosen.name == "near_board":
            attitude = base.attitude_error_deg * .25
        elif chosen.name == "witness_neighborhood":
            tangent_offset = tangent_offset + self.rng.normal(0., .01, 2)
            attitude = base.attitude_error_deg + self.rng.normal(0., .8, 3)
        else:
            attitude = base.attitude_error_deg
        self.index += 1
        return EpisodeRecipe(
            recipe_id=f"{world.recipe_id}__{chosen.name}", standoff_m=distance,
            tangent_offset_m=tangent_offset, inward_speed_m_s=base.inward_speed_m_s,
            attitude_error_deg=attitude, tangent_velocity_m_s=tangent_velocity,
            body_rate_rad_s=base.body_rate_rad_s)


class ProxyVectorEnvironment:
    """Vector environment with independent proxy MuJoCo worlds."""

    def __init__(self, worker_count: int, *, observation_variant: str = "baseline",
                 action_config: CTBRActionConfig | None = None,
                 sampler: ReverseCurriculumSampler | None = None,
                 output_dir: Path | None = None,
                 parallel_backend: str = "thread", episode_budget: int | None = None,
                 worker_seeds: Sequence[int] | None = None):
        if worker_count < 1:
            raise ValueError("worker_count must be positive")
        if parallel_backend not in {"thread", "process"}:
            raise ValueError("parallel_backend must be thread or process")
        if episode_budget is not None and (episode_budget < worker_count or sampler is None or parallel_backend != "process"):
            raise ValueError("A bounded run requires one initial recipe per spawned worker")
        self.episode_budget = episode_budget
        self.episodes_started = worker_count
        self.active = [True] * worker_count
        self.episode_events = []
        if worker_seeds is not None and len(worker_seeds) != worker_count:
            raise ValueError("Expected one seed per worker")
        self.worker_count = worker_count
        self.parallel_backend = parallel_backend
        self.platform = PlatformSpec.m2_inclined_27p5()
        self.observation_variant = observation_variant
        self.action_config = CTBRActionConfig.baseline() if action_config is None else action_config
        self.sampler = sampler
        proxy_path = (Path(".agents/runs/s4-prep") if output_dir is None else Path(output_dir)) / "proxy_model.xml"
        self.proxy_path = proxy_path
        task = ContactTaskSpec.m2_default()
        self.substeps = round(task.control_dt_s / task.physics_dt_s)
        if parallel_backend == "thread":
            airframe = proxy_airframe(proxy_path)
            self.workers = [ContactEnvironment(airframe, self.platform, (EpisodeRecipe(f"worker-{i}"),),
                                                action_config=self.action_config,
                                                observation_variant=observation_variant)
                            for i in range(worker_count)]
            self._executor = ThreadPoolExecutor(max_workers=worker_count)
            self._processes = []
            self._connections = []
            for worker in self.workers:
                if self.sampler is not None:
                    worker.reset(self.sampler.sample())
        else:
            proxy_airframe(proxy_path)
            context = mp.get_context("spawn")
            self._executor = None
            self.workers = []
            self._connections = []
            self._processes = []
            action_tuple = (self.action_config.rate_limit_rad_s,
                            self.action_config.thrust_factor_min,
                            self.action_config.thrust_factor_max)
            for index in range(worker_count):
                parent, child = context.Pipe()
                process = context.Process(target=_proxy_process_main,
                                           args=(child, str(proxy_path), observation_variant, action_tuple,
                                                 worker_seeds[index] if worker_seeds is not None else None),
                                           name=f"rm27-contact-proxy-{index}")
                process.start()
                child.close()
                self._connections.append(parent)
                self._processes.append(process)
            if self.sampler is not None:
                for connection in self._connections:
                    connection.send(("reset", _episode_recipe_dict(self.sampler.sample())))
                for connection in self._connections:
                    connection.recv()
        self.step_error_m = 0.0
        self.completed_episodes = 0
        self.outcome_counts = {outcome: 0 for outcome in ("SUCCESS", "CRASH", "MISS", "INVALID")}
        self.outcome_history: list[str] = []

    def _stack_observations(self, observations: Sequence[dict]) -> dict[str, torch.Tensor]:
        return {key: torch.cat([item[key] for item in observations], dim=0)
                for key in ("policy", "critic")}

    def observation(self) -> dict[str, torch.Tensor]:
        if self.parallel_backend == "thread":
            return self._stack_observations([worker.observation() for worker in self.workers])
        observations = []
        for connection in self._connections:
            connection.send(("observe",))
        for connection in self._connections:
            result = connection.recv()
            observations.append({"policy": torch.from_numpy(result["policy"]),
                                 "critic": torch.from_numpy(result["critic"])})
        return self._stack_observations(observations)

    def step(self, actions: torch.Tensor):
        actions = actions.detach().cpu()
        if actions.shape != (self.worker_count, 4):
            raise ValueError(f"Expected [{self.worker_count}, 4] actions")
        if self.parallel_backend == "thread":
            futures = [self._executor.submit(worker.step, actions[index:index + 1])
                       for index, worker in enumerate(self.workers)]
            results = [future.result() for future in futures]
            observations, rewards, terminated, truncated, infos = zip(*results)
            observations = list(observations)
            if self.sampler is not None:
                for index, info in enumerate(infos):
                    if info.get("final_result") is not None:
                        observations[index] = self.workers[index].reset(self.sampler.sample())
        else:
            active_indices = [i for i, active in enumerate(self.active) if active]
            for index in active_indices:
                self._connections[index].send(("step", actions[index].numpy()))
            dim = 27 if self.observation_variant == "diagnostic" else 22
            observations = [dict(policy=torch.zeros(1, dim), critic=torch.zeros(1, dim))
                            for _ in self.active]
            rewards = [torch.zeros(1) for _ in self.active]
            terminated = [torch.ones(1, dtype=torch.bool) for _ in self.active]
            truncated = [torch.zeros(1, dtype=torch.bool) for _ in self.active]
            infos = [{"inactive": True} for _ in self.active]
            for index in active_indices:
                connection = self._connections[index]
                result = connection.recv()
                rewards[index] = torch.from_numpy(result["reward"])
                terminated[index] = torch.from_numpy(result["terminated"])
                truncated[index] = torch.from_numpy(result["truncated"])
                infos[index] = result["info"]
                if self.sampler is not None and infos[index].get("final_result") is not None:
                    if self.episode_budget is None or self.episodes_started < self.episode_budget:
                        connection.send(("reset", _episode_recipe_dict(self.sampler.sample())))
                        result = connection.recv()
                        self.episodes_started += 1
                    else:
                        self.active[index] = False
                observations[index] = {key: torch.from_numpy(result[key]) for key in ("policy", "critic")}
        for info in infos:
            final_result = info.get("final_result")
            if final_result is not None:
                outcome = str(final_result.get("outcome", "INVALID"))
                if outcome not in self.outcome_counts:
                    outcome = "INVALID"
                self.outcome_counts[outcome] += 1
                self.outcome_history.append(outcome)
                self.episode_events.append({"recipe_id": info["recipe_id"], "outcome": outcome,
                                            "reason": final_result["reason"],
                                            "kinematic_failures": final_result.get("kinematic_failures", [])})
        self.completed_episodes += sum(info.get("final_result") is not None for info in infos)
        if self.parallel_backend == "thread":
            self.step_error_m = float(np.mean([worker.step_error_m for worker in self.workers]))
        else:
            self.step_error_m = 0.0
        return (self._stack_observations(observations), torch.cat(rewards),
                torch.cat(terminated), torch.cat(truncated), list(infos))

    def step_many(self, action: np.ndarray, control_steps: int) -> int:
        """Run fixed-action backend steps with one IPC round per worker."""
        if self.parallel_backend != "process":
            raise ValueError("step_many is available for the process backend")
        action = np.asarray(action, dtype=float)
        if action.shape != (4,) or control_steps < 1:
            raise ValueError("step_many expects one 4D action and positive steps")
        for connection in self._connections:
            connection.send(("step_many", action, control_steps))
        return sum(connection.recv() for connection in self._connections)

    def close(self) -> None:
        if self.parallel_backend == "thread":
            self._executor.shutdown(wait=True)
        else:
            for connection in self._connections:
                connection.send(("close",))
            for process in self._processes:
                process.join(timeout=10)
                if process.is_alive():
                    process.terminate()


def collect_episode_budget(learner, environment: ProxyVectorEnvironment,
                           episode_budget: int) -> dict:
    """Collect exactly one completed episode per worker for the smoke path.

    The resulting terminal windows are packed into the existing PPO rollout
    tensor, so the normal optimizer update is exercised without starting a
    continuing training loop.
    """
    from simpleflight_lab.ppo import ROLLOUT_STEPS, compute_gae
    if episode_budget != environment.worker_count:
        raise ValueError("The bounded dry-run budget must equal worker_count")
    workers = environment.workers
    observations = [worker.observation() for worker in workers]
    trajectories = [[] for _ in workers]
    active = set(range(environment.worker_count))
    total_steps = 0
    max_steps = round(workers[0].task.horizon_s / workers[0].task.control_dt_s) + 1
    while active:
        if total_steps > max_steps * episode_budget:
            raise RuntimeError("Episode budget collection exceeded the horizon bound")
        futures = {}
        for index in sorted(active):
            observation = observations[index]
            with torch.no_grad():
                action, log_prob = learner.actor.sample(observation["policy"])
                value = learner.critic(observation["critic"])
            futures[index] = environment._executor.submit(workers[index].step, action)
            trajectories[index].append({"policy": observation["policy"].clone(),
                                        "critic": observation["critic"].clone(),
                                        "action": action.clone(), "log_prob": log_prob.clone(),
                                        "value": value.clone()})
        for index in sorted(active):
            observation, reward, terminated, truncated, info = futures[index].result()
            row = trajectories[index][-1]
            row.update(reward=reward.clone(), done=(terminated | truncated).clone())
            observations[index] = observation
            if info.get("final_result") is not None:
                active.remove(index)
        total_steps += 1
    batch = learner.rollout
    for index, trajectory in enumerate(trajectories):
        window = trajectory[-ROLLOUT_STEPS:]
        padding = ROLLOUT_STEPS - len(window)
        if padding:
            template = window[0]
            window = [{"policy": template["policy"].clone(), "critic": template["critic"].clone(),
                       "action": torch.zeros_like(template["action"]),
                       "log_prob": torch.zeros_like(template["log_prob"]),
                       "value": torch.zeros_like(template["value"]),
                       "reward": torch.zeros_like(template["reward"]),
                       "done": torch.ones_like(template["done"])} for _ in range(padding)] + window
        for step, row in enumerate(window):
            batch["policy"][step, index].copy_(row["policy"].squeeze(0))
            batch["critic"][step, index].copy_(row["critic"].squeeze(0))
            batch["action"][step, index].copy_(row["action"].squeeze(0))
            batch["log_prob"][step, index].copy_(row["log_prob"].squeeze(0))
            batch["value"][step, index].copy_(row["value"].squeeze(0))
            batch["reward"][step, index].copy_(row["reward"].squeeze(0))
            batch["done"][step, index].copy_(row["done"].squeeze(0))
    values = learner.normalizer.denormalize(batch["value"])
    next_value = torch.zeros_like(values[0])
    advantages, returns = compute_gae(batch["reward"], batch["done"], values, next_value,
                                      gamma=learner.gamma, lmbda=learner.gae_lambda)
    batch["advantage"] = (advantages.squeeze(-1) - advantages.mean()) / (advantages.std() + 1e-8)
    learner.normalizer.update(returns)
    batch["return"] = learner.normalizer.normalize(returns)
    return {"episodes_completed": len(trajectories),
            "episode_transitions": [len(trajectory) for trajectory in trajectories],
            "total_proxy_transitions": sum(len(trajectory) for trajectory in trajectories),
            "rollout_steps": ROLLOUT_STEPS}


class CheckpointStore:
    """Write and read auditable dry-run checkpoints."""

    @staticmethod
    def _config_hash(metadata: dict) -> str:
        return hashlib.sha256(json.dumps(metadata, sort_keys=True).encode()).hexdigest()

    def save(self, path: Path, learner, *, observation_variant: str,
             action_config: CTBRActionConfig, proxy_meta: dict, dry_run: bool,
             training_transitions: int = 0, episodes_completed: int = 0,
             experiment_id: str | None = None, curriculum_stage: str | None = None,
             updates: int = 0, training_wall_clock_s: float | None = None) -> dict:
        metadata = {
            "observation_variant": observation_variant,
            "action_config": asdict(action_config),
            "scorer_config_sha256": ContactScorerV2Config().sha256,
            "proxy_manifest_sha256": proxy_meta["manifest_sha256"],
            "proxy_manifest_entries": proxy_meta["entry_count"],
            "proxy_compiled_geoms": 3522,
            "mujoco_version": __import__("mujoco").__version__,
            "dry_run": dry_run,
            "formal_training_transitions": 0 if dry_run else training_transitions,
            "training_transitions": training_transitions,
            "episodes_completed": episodes_completed,
            "experiment_id": experiment_id,
            "curriculum_stage": curriculum_stage,
            "updates": updates,
            "training_wall_clock_s": training_wall_clock_s,
        }
        metadata["collective_mapping"] = "hover_centered"
        metadata["config_sha256"] = self._config_hash(metadata)
        payload = {"metadata": metadata, "actor": learner.actor.state_dict(),
                   "critic": learner.critic.state_dict(),
                   "normalizer": learner.normalizer.state_dict(),
                   "actor_optimizer": learner.actor_opt.state_dict(),
                   "critic_optimizer": learner.critic_opt.state_dict()}
        path.parent.mkdir(parents=True, exist_ok=True)
        torch.save(payload, path)
        metadata["checkpoint_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
        return metadata

    def load(self, path: Path, learner=None) -> dict:
        payload = torch.load(path, map_location="cpu", weights_only=False)
        metadata = payload.get("metadata", {})
        if metadata.get("mujoco_version") != "3.12.0":
            raise ValueError("Checkpoint MuJoCo version is not pinned to 3.12.0")
        if learner is not None:
            learner.actor.load_state_dict(payload["actor"])
            learner.critic.load_state_dict(payload["critic"])
            if "normalizer" in payload:
                learner.normalizer.load_state_dict(payload["normalizer"])
            learner.actor_opt.load_state_dict(payload["actor_optimizer"])
            learner.critic_opt.load_state_dict(payload["critic_optimizer"])
        return metadata

    def load_actor(self, path: Path, observation_dim: int):
        """Load only the policy actor for independent detailed evaluation."""
        from simpleflight_lab.ppo import Actor
        payload = torch.load(path, map_location="cpu", weights_only=False)
        metadata = payload.get("metadata", {})
        expected_dim = 27 if metadata.get("observation_variant") == "diagnostic" else 22
        if observation_dim != expected_dim:
            raise ValueError("Checkpoint observation variant does not match requested evaluator input")
        actor = Actor(observation_dim, initial_std=.2)
        actor.load_state_dict(payload["actor"])
        actor.eval()
        return actor, metadata


def detailed_evaluate(recipes: Sequence[WorldFrameRecipe | EpisodeRecipe], *, action_config: CTBRActionConfig,
                      checkpoint: Path | None = None, actor=None,
                      observation_variant: str | None = None, trajectory_digest: bool = False) -> dict:
    """Evaluate a deterministic actor or zero-action policy on detailed MuJoCo."""
    if checkpoint is not None and actor is not None:
        raise ValueError("Pass either checkpoint or actor, not both")
    checkpoint_metadata = None
    if checkpoint is not None:
        if observation_variant is None:
            metadata = torch.load(checkpoint, map_location="cpu", weights_only=False)["metadata"]
            observation_variant = metadata["observation_variant"]
        observation_dim = 27 if observation_variant == "diagnostic" else 22
        actor, checkpoint_metadata = CheckpointStore().load_actor(checkpoint, observation_dim)
    if observation_variant is None:
        observation_variant = "baseline"
    environment = ContactEnvironment(AirframeModel.asm2(), PlatformSpec.m2_inclined_27p5(),
                                     action_config=action_config,
                                     observation_variant=observation_variant)
    if environment.backend.model.ngeom != 11889:
        raise RuntimeError("Detailed evaluator model geometry changed")
    rows = []
    for world_recipe in recipes:
        trace_hash = hashlib.sha256() if trajectory_digest else None
        environment.reset(world_recipe if isinstance(world_recipe, EpisodeRecipe) else
                          world_recipe.to_episode_recipe(environment.platform))
        info = {}
        for _ in range(round(environment.task.horizon_s / environment.task.control_dt_s)):
            if actor is None:
                action = np.zeros((1, 4))
            else:
                with torch.no_grad():
                    action = actor(environment.observation()["policy"])
            if trace_hash is not None:
                trace_hash.update(environment.backend.state().astype("<f8").tobytes())
                trace_hash.update(np.asarray(action, dtype="<f8").tobytes())
            _, _, terminated, truncated, info = environment.step(action)
            if bool(terminated.item() or truncated.item()):
                break
        result = info["final_result"]
        rows.append({"recipe_id": world_recipe.recipe_id, "outcome": result["outcome"],
                     "reason": result.get("reason", "UNKNOWN"),
                     "first_touch": result.get("first_touch"),
                     "first_designated": result.get("first_designated"),
                     "qualified_tick": result.get("qualified_tick"),
                     "tc_minus_one_tick": result.get("tc_minus_one_tick"),
                     "metrics": result.get("metrics"),
                     "kinematic_failures": result.get("kinematic_failures", [])})
        if trace_hash is not None:
            rows[-1]["state_action_sha256"] = trace_hash.hexdigest()
    return summarize_outcomes(rows) | {"cases": rows, "model": "detailed_11889_geom_mujoco",
                                      "observation_variant": observation_variant,
                                      "deterministic": True,
                                      "checkpoint_metadata": checkpoint_metadata}


def wilson_interval(successes: int, total: int, z: float = 1.959963984540054) -> tuple[float, float]:
    if total <= 0 or successes < 0 or successes > total:
        raise ValueError("Wilson interval counts are invalid")
    p = successes / total
    denominator = 1. + z * z / total
    center = (p + z * z / (2. * total)) / denominator
    radius = z * ((p * (1. - p) / total + z * z / (4. * total * total)) ** .5) / denominator
    return max(0., center - radius), min(1., center + radius)


def summarize_outcomes(results: Iterable[dict]) -> dict:
    rows = list(results)
    counts = {outcome: sum(row.get("outcome") == outcome for row in rows)
              for outcome in ("SUCCESS", "MISS", "CRASH", "INVALID")}
    failures = {}
    for row in rows:
        reason = row.get("reason", "UNKNOWN")
        failures[reason] = failures.get(reason, 0) + 1
    lo, hi = wilson_interval(counts["SUCCESS"], len(rows)) if rows else (0., 0.)
    return {"denominator": len(rows), "counts": counts, "failure_reasons": failures,
            "success_wilson_95": [lo, hi]}


__all__ = ["CheckpointStore", "CurriculumStage", "DEFAULT_REVERSE_CURRICULUM",
           "ProxyVectorEnvironment", "ReverseCurriculumSampler", "collect_episode_budget",
           "detailed_evaluate", "summarize_outcomes", "wilson_interval"]

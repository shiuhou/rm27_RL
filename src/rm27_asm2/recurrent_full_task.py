"""Isolated full-task recurrent PPO primitives; no simulator or launch path.

Raw Gaussian actions use [p,q,r,T]. Physical accepted CTBR uses [T,p,q,r].
Archive observations are development inputs, never estimated-runtime evidence.
Rewards and physical episode stepping deliberately remain external/unapproved.
"""
from __future__ import annotations

import copy
from dataclasses import asdict, dataclass, fields
import math

import torch
from torch import nn
from torch.nn import functional as F

from simpleflight_lab.ppo import (
    ACTION_DIM, CLIP, EPOCHS, GAMMA, GAE_LAMBDA, HUBER_DELTA, LR, ROLLOUT_STEPS,
    MAX_GRAD_NORM, ValueNorm1, log_prob, network,
)

VERSION = "rm27.normal_entry_recurrent/1"
CUDA_CHECKPOINT_VERSION = "rm27.normal_entry_recurrent_cuda/1"
OBSERVATION_VERSION = "original45-plus-previous-accepted-ctbr/1"
HIDDEN = 128
CONTROL_DT_S = .005
HORIZON_STEPS = 600


def _finite(value, shape=None):
    if (not isinstance(value, torch.Tensor) or not value.is_floating_point()
            or (shape is not None and value.shape != shape) or not torch.isfinite(value).all()):
        raise ValueError("Expected finite floating tensor with the declared shape")


def decode_action(raw_action, hover_thrust_N):
    """Same decoder as TerminalEnvironment, without allocating or applying motors."""
    _finite(raw_action)
    if raw_action.shape[-1] != 4 or not math.isfinite(hover_thrust_N) or hover_thrust_N <= 0:
        raise ValueError("Expected raw [p,q,r,T] and positive hover thrust")
    a = raw_action.tanh()
    return torch.cat((hover_thrust_N * (1 + .5 * a[..., 3:]), 2 * a[..., :3]), -1)


def actor_input(observation45, accepted_ctbr, *, hover_thrust_N, observation_time_s,
                command_apply_time_s, source_id, epoch, input_kind):
    """Append the last *accepted* physical command; never a pending request.

    Metadata is required at this local boundary but is not an admission profile.
    ESTIMATED_REGISTERED requires an upstream verified 45D projection receipt.
    The caller retains that receipt, frame/clock mapping and command ACK evidence.
    """
    _finite(observation45)
    _finite(accepted_ctbr, (*observation45.shape[:-1], 4))
    if (observation45.shape[-1] != 45 or not source_id or not epoch
            or input_kind not in {"ESTIMATED_REGISTERED", "SIMULATOR_DEVELOPMENT", "SYNTHETIC_TEST"}
            or not math.isfinite(hover_thrust_N) or hover_thrust_N <= 0
            or not math.isfinite(observation_time_s) or not math.isfinite(command_apply_time_s)
            or command_apply_time_s > observation_time_s):
        raise ValueError("Missing provenance or predecessor command is from the future")
    rel = observation45[..., :3].repeat(*([1] * (observation45.ndim - 1)), 10)
    if not torch.equal(observation45[..., :30], rel):
        raise ValueError("Original 0:30 features must repeat the current goal-COM ten times")
    rates = accepted_ctbr[..., 1:] / 2
    collective = 2 * (accepted_ctbr[..., :1] / hover_thrust_N - 1)
    previous = torch.cat((rates, collective), -1)
    if torch.any(previous.abs() > 1 + 1e-6):
        raise ValueError("Accepted CTBR is outside the existing Actor interface")
    return torch.cat((observation45, previous), -1)


class RecurrentHead(nn.Module):
    """Separate 45D LayerNorm encoder and explicit 4D command; no LN49."""
    def __init__(self, output_dim):
        super().__init__()
        self.encoder = network(45, HIDDEN, actor=False)
        self.memory = nn.GRUCell(HIDDEN + 4, HIDDEN)
        self.output = nn.Linear(HIDDEN, output_dim)
        nn.init.xavier_uniform_(self.output.weight, gain=.01)
        nn.init.zeros_(self.output.bias)

    def forward(self, observations, hidden, episode_start, valid):
        _finite(observations)
        if observations.ndim != 3 or observations.shape[-1] != 49:
            raise ValueError("Expected time-major [T,B,49] observations")
        t, b, _ = observations.shape
        _finite(hidden, (b, HIDDEN))
        if (episode_start.shape != (t, b) or valid.shape != (t, b)
                or episode_start.dtype != torch.bool or valid.dtype != torch.bool
                or torch.any(episode_start & ~valid)
                or (t > 1 and torch.any(valid[1:] & ~valid[:-1]))):
            raise ValueError("Invalid episode-start/padding masks")
        outputs = []
        for i in range(t):
            before = torch.where(episode_start[i, :, None], torch.zeros_like(hidden), hidden)
            features = torch.cat((self.encoder(observations[i, :, :45]), observations[i, :, 45:]), -1)
            updated = self.memory(features, before)
            hidden = torch.where(valid[i, :, None], updated, hidden)
            outputs.append(self.output(hidden))
        if not outputs:
            return observations.new_empty((0, b, self.output.out_features)), hidden
        return torch.stack(outputs), hidden


class RecurrentActor(RecurrentHead):
    def __init__(self, initial_std=1.):
        if not math.isfinite(initial_std) or initial_std <= 0:
            raise ValueError("Positive finite Gaussian scale required")
        super().__init__(4)
        self.log_std = nn.Parameter(torch.full((4,), math.log(initial_std)))


def gae(rewards, values, next_values, terminated, truncated, valid, *, gamma=GAMMA, lmbda=GAE_LAMBDA):
    """Raw-value GAE with each transition's *pre-reset* next-state value.

    The finite 3s task deadline is terminated. A 64-step rollout cut is neither
    terminal nor truncated; external time-limit truncation bootstraps but stops
    the recursion. Padding is not a transition and cannot leak into returns.
    """
    _finite(rewards)
    shape = rewards.shape
    if rewards.ndim != 2 or 0 in shape or not 0 <= gamma <= 1 or not 0 <= lmbda <= 1:
        raise ValueError("Expected [T,B] rewards and valid GAE settings")
    for value in (values, next_values):
        _finite(value, shape)
    for mask in (terminated, truncated, valid):
        if mask.shape != shape or mask.dtype != torch.bool:
            raise ValueError("GAE masks must be boolean [T,B]")
    if (torch.any(terminated & truncated) or torch.any((terminated | truncated) & ~valid)
            or (shape[0] > 1 and torch.any(valid[1:] & ~valid[:-1]))):
        raise ValueError("Invalid terminal or padding masks")
    advantage = torch.zeros_like(values)
    tail = torch.zeros_like(values[0])
    for t in reversed(range(shape[0])):
        delta = rewards[t] + gamma * next_values[t] * (~terminated[t]) - values[t]
        tail = torch.where(valid[t], delta + gamma * lmbda * (~(terminated[t] | truncated[t])) * tail, 0.)
        advantage[t] = tail
    return advantage, torch.where(valid, advantage + values, 0.)


@dataclass(frozen=True)
class Settings:
    gamma: float = GAMMA
    gae_lambda: float = GAE_LAMBDA
    learning_rate: float = LR
    clip: float = CLIP
    epochs: int = EPOCHS
    minibatches: int = 16
    max_grad_norm: float = MAX_GRAD_NORM
    huber_delta: float = HUBER_DELTA


@dataclass
class SequenceBatch:
    observations: torch.Tensor  # Full same-episode prefix followed by loss tokens.
    episode_start: torch.Tensor
    valid: torch.Tensor
    raw_actions: torch.Tensor
    old_log_prob: torch.Tensor
    old_values_raw: torch.Tensor
    advantages: torch.Tensor
    returns_raw: torch.Tensor
    burn_in: int
    initial_actor_hidden: torch.Tensor | None = None
    initial_critic_hidden: torch.Tensor | None = None

    def to(self, device):
        """Move tensor storage only; episode masks and target semantics stay fixed."""
        return SequenceBatch(**{f.name: getattr(self, f.name).to(device)
            if isinstance(getattr(self, f.name), torch.Tensor) else getattr(self, f.name)
            for f in fields(self)})

    def validate(self):
        _finite(self.observations)
        if self.observations.ndim != 3 or self.observations.shape[-1] != 49:
            raise ValueError("Expected [T,B,49]")
        t, b, _ = self.observations.shape
        if (not 0 <= self.burn_in < t <= HORIZON_STEPS + ROLLOUT_STEPS
                or t-self.burn_in > ROLLOUT_STEPS or b < 1):
            raise ValueError("Sequence length/burn-in exceeds the finite task")
        for mask in (self.episode_start, self.valid):
            if mask.shape != (t, b) or mask.dtype != torch.bool:
                raise ValueError("Invalid sequence masks")
        if ((self.initial_actor_hidden is None) != (self.initial_critic_hidden is None)
                or (self.initial_actor_hidden is None and not self.episode_start[0].all())
                or (self.initial_actor_hidden is not None and (
                    self.initial_actor_hidden.shape != (b, HIDDEN)
                    or self.initial_critic_hidden.shape != (b, HIDDEN)))
                or not self.valid[:self.burn_in+1].all()
                or torch.any(self.episode_start & ~self.valid)
                or torch.any(self.valid[1:] & ~self.valid[:-1])):
            raise ValueError("Reject missing same-episode history or interior padding")
        if self.initial_actor_hidden is not None:
            _finite(self.initial_actor_hidden, (b, HIDDEN))
            _finite(self.initial_critic_hidden, (b, HIDDEN))
        lengths = torch.zeros(b, dtype=torch.long, device=self.valid.device)
        for i in range(t):
            lengths = torch.where(self.episode_start[i], 0, lengths)+self.valid[i]
            if torch.any(lengths > HORIZON_STEPS):
                raise ValueError("An individual episode exceeds the finite task")
        _finite(self.raw_actions, (t, b, 4))
        for value in (self.old_log_prob, self.old_values_raw, self.advantages, self.returns_raw):
            _finite(value, (t, b))


@dataclass
class RecurrentCursor:
    """Learner continuation; does not claim physical branch restoration.

    history contains real input tokens strictly before next control_index.
    These must be supplied by the same source/epoch; no manufactured history.
    """
    actor_hidden: torch.Tensor
    critic_hidden: torch.Tensor
    previous_accepted_ctbr: torch.Tensor
    history: torch.Tensor
    source_id: str
    epoch: str
    episode_id: int
    control_index: int

    def to(self, device):
        return RecurrentCursor(**{f.name: getattr(self, f.name).to(device)
            if isinstance(getattr(self, f.name), torch.Tensor) else getattr(self, f.name)
            for f in fields(self)})

    def validate(self):
        if type(self.control_index) is not int or type(self.episode_id) is not int:
            raise ValueError("Integer episode and control indices required")
        _finite(self.actor_hidden, (1, HIDDEN))
        _finite(self.critic_hidden, (1, HIDDEN))
        _finite(self.previous_accepted_ctbr, (1, 4))
        _finite(self.history, (self.control_index, 1, 49))
        if (not self.source_id or not self.epoch or self.episode_id < 0
                or not 0 <= self.control_index <= HORIZON_STEPS):
            raise ValueError("Invalid sequence/source cursor")
        if self.control_index == 0 and (self.actor_hidden.any() or self.critic_hidden.any()):
            raise ValueError("A new episode must start with zero GRU state")


class RecurrentPPO:
    """Tensor-only updater. No collector, environment, reward, or training CLI."""
    def __init__(self, settings=Settings(), *, initial_std=1., device="cpu"):
        if (settings.epochs < 1 or settings.minibatches < 1
                or not 0 <= settings.gamma <= 1 or not 0 <= settings.gae_lambda <= 1
                or any(not math.isfinite(v) or v <= 0 for v in
                       (settings.learning_rate, settings.clip, settings.max_grad_norm, settings.huber_delta))):
            raise ValueError("Invalid PPO settings")
        self.device = torch.device(device)
        if self.device.type not in {"cpu", "cuda"}:
            raise ValueError("Only explicit CPU or CUDA execution is supported")
        if self.device.type == "cpu":
            self.device = torch.device("cpu")
        if self.device.type == "cuda":
            if not torch.cuda.is_available():
                raise ValueError("Requested CUDA is unavailable; no implicit CPU fallback")
            self.device = torch.device("cuda", self.device.index if self.device.index is not None
                                       else torch.cuda.current_device())
            if self.device.index >= torch.cuda.device_count():
                raise ValueError("Requested CUDA device is unavailable")
        self.settings = settings
        # Initialize on CPU before moving, preserving the original seeded weights.
        self.actor = RecurrentActor(initial_std).to(self.device)
        self.critic = RecurrentHead(1).to(self.device)
        self.normalizer = ValueNorm1((1,), beta=.995).to(self.device)
        self.actor_opt = torch.optim.Adam(self.actor.parameters(), lr=settings.learning_rate)
        self.critic_opt = torch.optim.Adam(self.critic.parameters(), lr=settings.learning_rate)
        self.tensor_updates = 0

    def prepare_batch(self, observations, episode_start, valid, raw_actions, old_log_prob,
                      old_values_raw, next_values_raw, rewards, terminated, truncated, *, burn_in,
                      initial_actor_hidden=None, initial_critic_hidden=None):
        """Wire explicitly supplied transition evidence into recurrent PPO targets.

        next_values_raw must be measured before any reset. No reward function is
        selected here. First-contact events have no termination path in this API.
        """
        observations, episode_start, valid, raw_actions, old_log_prob, old_values_raw, next_values_raw, rewards, terminated, truncated = (
            t.to(self.device) for t in (observations, episode_start, valid, raw_actions, old_log_prob,
                                      old_values_raw, next_values_raw, rewards, terminated, truncated))
        advantage, returns = gae(rewards, old_values_raw, next_values_raw, terminated, truncated,
                                valid, gamma=self.settings.gamma, lmbda=self.settings.gae_lambda)
        if (episode_start.shape != valid.shape or episode_start.dtype != torch.bool
                or torch.any((episode_start[1:] != (terminated | truncated)[:-1]) & valid[1:])):
            raise ValueError("Episode reset masks disagree with terminal transition evidence")
        if initial_actor_hidden is not None:
            initial_actor_hidden = initial_actor_hidden.to(self.device)
        if initial_critic_hidden is not None:
            initial_critic_hidden = initial_critic_hidden.to(self.device)
        result = SequenceBatch(observations, episode_start, valid, raw_actions, old_log_prob,
                               old_values_raw, advantage.detach(), returns.detach(), burn_in,
                               initial_actor_hidden, initial_critic_hidden)
        result.validate()
        return result

    @staticmethod
    def _sequence(model, batch, indices, initial_hidden):
        """Rebuild the *entire* history using current weights before each loss."""
        x = batch.observations[:, indices]
        start, valid = batch.episode_start[:, indices], batch.valid[:, indices]
        hidden = x.new_zeros((len(indices), HIDDEN)) if initial_hidden is None else initial_hidden[indices]
        k = batch.burn_in
        if k:
            with torch.no_grad():
                _, hidden = model(x[:k], hidden, start[:k], valid[:k])
        out, _ = model(x[k:], hidden.detach(), start[k:], valid[k:])
        return out

    def update(self, batch, *, actor_update=True, bc_actor=None,
               bc_anchor_weight=0.0, anchor_mask=None, anchor_means=None):
        if not isinstance(actor_update, bool):
            raise TypeError("actor_update must be boolean")
        if not math.isfinite(bc_anchor_weight) or bc_anchor_weight < 0.0:
            raise ValueError("BC anchor weight must be finite and non-negative")
        if bc_actor is not None:
            if not isinstance(bc_actor, RecurrentActor):
                raise TypeError("BC anchor must use a RecurrentActor")
            if next(bc_actor.parameters()).device != self.device:
                raise ValueError("BC anchor actor must be on the learner device")
            bc_actor.eval()
            for parameter in bc_actor.parameters():
                if parameter.requires_grad:
                    raise ValueError("BC anchor actor must be frozen")
        batch = batch.to(self.device)
        batch.validate()
        k, cfg = batch.burn_in, self.settings
        valid = batch.valid[k:]
        if anchor_mask is not None and (anchor_mask.shape != batch.valid.shape
                                        or anchor_mask.dtype != torch.bool):
            raise ValueError("Anchor mask must be a time-major boolean rollout mask")
        if anchor_means is not None:
            _finite(anchor_means, batch.raw_actions.shape)
        advantage = batch.advantages[k:][valid]
        normalized = (advantage - advantage.mean()) / (advantage.std(unbiased=False) + 1e-8)
        advantages = torch.zeros_like(batch.advantages[k:])
        advantages[valid] = normalized
        self.normalizer.update(batch.returns_raw[k:][valid].unsqueeze(-1))
        targets = self.normalizer.normalize(batch.returns_raw[k:, :, None]).squeeze(-1)
        old_values = self.normalizer.normalize(batch.old_values_raw[k:, :, None]).squeeze(-1)
        metrics = []
        # Shuffle only sequence columns, never their timesteps.
        for _ in range(cfg.epochs):
            order = torch.randperm(batch.observations.shape[1], device=self.device)
            for ids in order.tensor_split(min(cfg.minibatches, len(order))):
                mask = valid[:, ids]
                mean = self._sequence(self.actor, batch, ids, batch.initial_actor_hidden)
                lp = log_prob(batch.raw_actions[k:, ids][mask], mean[mask], self.actor.log_std)
                log_ratio = lp - batch.old_log_prob[k:, ids][mask]
                ratio = log_ratio.exp()
                surrogate = torch.minimum(ratio * advantages[:, ids][mask],
                    ratio.clamp(1-cfg.clip, 1+cfg.clip) * advantages[:, ids][mask])
                actor_loss = -ACTION_DIM * surrogate.mean()
                eligible = mask if anchor_mask is None else mask & anchor_mask[k:, ids]
                if bc_actor is not None and bc_anchor_weight and eligible.any():
                    with torch.no_grad():
                        bc_mean = (self._sequence(bc_actor, batch, ids, batch.initial_actor_hidden)
                                   if anchor_means is None else anchor_means[k:, ids])
                        bc_log_std = bc_actor.log_std.detach()
                    current_log_std = self.actor.log_std
                    mean_delta = mean[eligible] - bc_mean[eligible]
                    variance_ratio = torch.exp(2.0 * (current_log_std - bc_log_std))
                    gaussian_kl = (
                        bc_log_std - current_log_std
                        + (variance_ratio + mean_delta.square()
                           / torch.exp(2.0 * bc_log_std) - 1.0) * 0.5
                    ).mean()
                    # Saturating the penalty keeps a late PPO outlier from
                    # dominating the bounded actor objective while preserving
                    # a gradient near the BC policy.
                    actor_loss = actor_loss + bc_anchor_weight * torch.tanh(gaussian_kl)
                if actor_update:
                    self.actor_opt.zero_grad(set_to_none=True)
                    actor_loss.backward()
                    actor_grad = nn.utils.clip_grad_norm_(self.actor.parameters(), cfg.max_grad_norm)
                    self.actor_opt.step()
                else:
                    actor_grad = actor_loss.detach().new_zeros(())
                value = self._sequence(self.critic, batch, ids, batch.initial_critic_hidden).squeeze(-1)[mask]
                old = old_values[:, ids][mask]
                clipped = old + (value - old).clamp(-cfg.clip, cfg.clip)
                raw_loss = F.huber_loss(value, targets[:, ids][mask], delta=cfg.huber_delta, reduction="none")
                clipped_loss = F.huber_loss(clipped, targets[:, ids][mask], delta=cfg.huber_delta, reduction="none")
                critic_loss = torch.maximum(raw_loss, clipped_loss).mean()
                self.critic_opt.zero_grad(set_to_none=True)
                critic_loss.backward()
                critic_grad = nn.utils.clip_grad_norm_(self.critic.parameters(), cfg.max_grad_norm)
                self.critic_opt.step()
                metrics.append(torch.stack((actor_loss.detach(), critic_loss.detach(), actor_grad, critic_grad,
                                            (ratio-1-log_ratio).detach().mean())))
        self.tensor_updates += 1
        result = torch.stack(metrics).mean(0)
        if not torch.isfinite(result).all():
            raise FloatingPointError("Nonfinite recurrent PPO tensor update")
        return result

    @torch.no_grad()
    def refresh_cursor(self, cursor):
        cursor.validate()
        if cursor.history.device != self.device:
            raise ValueError("Cursor device differs from learner; use cursor.to(device)")
        if not cursor.control_index:
            return
        start = torch.zeros(cursor.history.shape[:2], dtype=torch.bool, device=self.device)
        start[0] = True
        valid = torch.ones_like(start)
        h = cursor.history.new_zeros((1, HIDDEN))
        _, cursor.actor_hidden = self.actor(cursor.history, h, start, valid)
        _, cursor.critic_hidden = self.critic(cursor.history, h, start, valid)

    def snapshot(self, cursor):
        cursor.validate()
        if cursor.history.device != self.device:
            raise ValueError("Cursor device differs from learner")
        result = dict(version=VERSION, observation_version=OBSERVATION_VERSION,
            settings=asdict(self.settings), actor=self.actor.state_dict(), critic=self.critic.state_dict(),
            value_normalizer=self.normalizer.state_dict(), actor_optimizer=self.actor_opt.state_dict(),
            critic_optimizer=self.critic_opt.state_dict(), tensor_updates=self.tensor_updates,
            cursor=asdict(cursor), torch_rng=torch.get_rng_state(), physical_branch="NOT_INCLUDED")
        if self.device.type == "cuda":
            result.update(version=CUDA_CHECKPOINT_VERSION, execution_device=str(self.device),
                          cuda_rng=torch.cuda.get_rng_state(self.device))
        return copy.deepcopy(result)

    def restore(self, state, *, allow_device_transfer=False):
        """Restore exact same-device continuation, or explicitly transfer for evaluation.

        Original CPU checkpoints retain their schema. CUDA snapshots additionally
        bind the CUDA generator and device. Cross-device transfer cannot promise
        the same subsequent samples or floating-point updates and is opt-in.
        """
        required = {"version", "observation_version", "settings", "actor", "critic", "value_normalizer",
                    "actor_optimizer", "critic_optimizer", "tensor_updates", "cursor", "torch_rng", "physical_branch"}
        cuda_checkpoint = state.get("version") == CUDA_CHECKPOINT_VERSION
        if cuda_checkpoint:
            required |= {"execution_device", "cuda_rng"}
        if (set(state) != required or state["version"] not in {VERSION, CUDA_CHECKPOINT_VERSION}
                or state["observation_version"] != OBSERVATION_VERSION
                or state["settings"] != asdict(self.settings) or state["physical_branch"] != "NOT_INCLUDED"):
            raise ValueError("Incompatible or legacy checkpoint; no implicit MLP/Adam migration")
        source_device = torch.device(state["execution_device"] if cuda_checkpoint else "cpu")
        if cuda_checkpoint and (source_device.type != "cuda" or source_device.index is None):
            raise ValueError("Invalid CUDA checkpoint device identity")
        if source_device != self.device and not allow_device_transfer:
            raise ValueError("Cross-device restore requires explicit allow_device_transfer=True")
        candidate = copy.deepcopy(state)
        if type(candidate["tensor_updates"]) is not int or candidate["tensor_updates"] < 0:
            raise ValueError("Invalid tensor update counter")
        def check_finite(tree):
            if isinstance(tree, torch.Tensor) and tree.is_floating_point() and not torch.isfinite(tree).all():
                raise ValueError("Nonfinite learner checkpoint")
            if isinstance(tree, dict):
                for value in tree.values():
                    check_finite(value)
            elif isinstance(tree, (list, tuple)):
                for value in tree:
                    check_finite(value)
        check_finite(candidate)
        cursor = RecurrentCursor(**candidate["cursor"]).to(self.device)
        cursor.validate()
        # Prevalidate the learner on an isolated copy before touching live state.
        probe = copy.deepcopy(self)
        for name, key in (("actor", "actor"), ("critic", "critic"), ("normalizer", "value_normalizer"),
                          ("actor_opt", "actor_optimizer"), ("critic_opt", "critic_optimizer")):
            getattr(probe, name).load_state_dict(candidate[key])
        rng_probe = torch.Generator(device="cpu")
        rng_probe.set_state(candidate["torch_rng"].cpu())
        if cuda_checkpoint:
            cuda_rng = candidate["cuda_rng"]
            if (not isinstance(cuda_rng, torch.Tensor) or cuda_rng.dtype != torch.uint8
                    or cuda_rng.ndim != 1):
                raise ValueError("Invalid CUDA RNG state")
            if self.device.type == "cuda":
                cuda_probe = torch.Generator(device=self.device)
                cuda_probe.set_state(cuda_rng.cpu())
        for name, key in (("actor", "actor"), ("critic", "critic"), ("normalizer", "value_normalizer"),
                          ("actor_opt", "actor_optimizer"), ("critic_opt", "critic_optimizer")):
            getattr(self, name).load_state_dict(candidate[key])
        self.tensor_updates = candidate["tensor_updates"]
        torch.set_rng_state(candidate["torch_rng"].cpu())
        if cuda_checkpoint and self.device.type == "cuda":
            torch.cuda.set_rng_state(candidate["cuda_rng"].cpu(), self.device)
        return cursor

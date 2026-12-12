"""Reusable free-flight contact environment with a separate airframe instance.

The task layer owns the PPO-facing contract.  :class:`AirframeModel` owns the
mass, inertia, actuator layout and collision source for one vehicle identity.
The ASM2 factory is one registered instance of that model layer.  A different
airframe can reuse the task code by supplying its own profile, MJCF and
collision-group registry, followed by its own conformance evidence.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from typing import Mapping, Sequence

import mujoco
import numpy as np

from .asset import ROOT, digest, read_json
from .contacts import contact_record
from .flight import FlightProfile, allocate_ctbr, load_profile
from .flight_suite import rotation_matrix
from .native import records


def _text(values: np.ndarray | Sequence[float]) -> str:
    return " ".join(format(float(value), ".17g") for value in np.asarray(values).ravel())


def _quat_from_matrix(matrix: np.ndarray) -> np.ndarray:
    result = np.empty(4, dtype=np.float64)
    mujoco.mju_mat2Quat(result, np.asarray(matrix, dtype=np.float64).reshape(9))
    return result


def _euler_xyz(angles_deg: Sequence[float]) -> np.ndarray:
    roll, pitch, yaw = np.deg2rad(np.asarray(angles_deg, dtype=np.float64))
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


@dataclass(frozen=True)
class PlatformSpec:
    """A finite, rigid, non-adhesive platform in world coordinates."""

    asset_id: str
    surface_center_m: np.ndarray
    half_size_m: np.ndarray
    thickness_m: float
    rotation_wxyz: np.ndarray = field(default_factory=lambda: np.array([1., 0., 0., 0.]))
    adhesion: bool = False
    edge_margin_m: float = .03

    def __post_init__(self) -> None:
        center = np.asarray(self.surface_center_m, dtype=np.float64)
        half_size = np.asarray(self.half_size_m, dtype=np.float64)
        rotation = np.asarray(self.rotation_wxyz, dtype=np.float64)
        if center.shape != (3,) or half_size.shape != (2,) or rotation.shape != (4,):
            raise ValueError("Platform dimensions must be 3D center, 2D half-size and wxyz rotation")
        if not np.isfinite(np.r_[center, half_size, rotation, self.thickness_m, self.edge_margin_m]).all():
            raise ValueError("Platform parameters must be finite")
        if (np.any(half_size <= 0) or self.thickness_m <= 0 or self.edge_margin_m < 0
                or not np.isclose(np.linalg.norm(rotation), 1.)):
            raise ValueError("Platform size, thickness and rotation are invalid")
        if self.adhesion:
            raise ValueError("The contact benchmark requires a non-adhesive platform")
        center.setflags(write=False)
        half_size.setflags(write=False)
        rotation.setflags(write=False)
        object.__setattr__(self, "surface_center_m", center)
        object.__setattr__(self, "half_size_m", half_size)
        object.__setattr__(self, "rotation_wxyz", rotation)

    @property
    def rotation(self) -> np.ndarray:
        return rotation_matrix(self.rotation_wxyz)

    @property
    def normal_world(self) -> np.ndarray:
        return self.rotation[:, 2]

    @classmethod
    def m2_default(cls) -> "PlatformSpec":
        return cls("rm27_m2_flat_docking_surface_v1", np.zeros(3), np.array([.18, .14]), .02)

    @classmethod
    def m2_inclined_27p5(cls) -> "PlatformSpec":
        """The fixed 27.5 degree research contact surface.

        The local +x axis points downhill and the local +z axis is the
        outward surface normal.  The 0.03 m edge margin is recorded as
        geometry metadata for recipe/scorer diagnostics.
        """
        angle = math.radians(27.5)
        return cls("rm27_m2_inclined_27p5_contact_surface_v1", np.zeros(3),
                   np.array([.18, .14]), .02,
                   rotation_wxyz=np.array([math.cos(angle / 2), 0., math.sin(angle / 2), 0.]),
                   edge_margin_m=.03)


@dataclass(frozen=True)
class ContactTaskSpec:
    """Versioned task-side timing and qualification parameters."""

    task_id: str
    physics_dt_s: float
    control_dt_s: float
    horizon_s: float
    load_delay_s: float
    normal_speed_min_m_s: float
    normal_speed_max_m_s: float
    tangent_speed_max_m_s: float
    alignment_max_deg: float
    body_rate_max_rad_s: float
    plane_error_max_m: float
    penetration_max_m: float
    normal_impulse_min_N_s: float

    def __post_init__(self) -> None:
        values = (self.physics_dt_s, self.control_dt_s, self.horizon_s, self.load_delay_s, self.normal_speed_min_m_s,
                  self.normal_speed_max_m_s, self.tangent_speed_max_m_s,
                  self.alignment_max_deg, self.body_rate_max_rad_s,
                  self.plane_error_max_m, self.penetration_max_m,
                  self.normal_impulse_min_N_s)
        if not all(math.isfinite(value) for value in values) or self.physics_dt_s <= 0 or self.control_dt_s <= 0 \
                or self.horizon_s <= 0 or self.load_delay_s <= 0:
            raise ValueError("Task timing and thresholds must be finite and positive")
        if self.normal_speed_min_m_s < 0 or self.normal_speed_max_m_s < self.normal_speed_min_m_s:
            raise ValueError("Task normal-speed bounds are invalid")

    @classmethod
    def m2_default(cls) -> "ContactTaskSpec":
        config = read_json(ROOT / "configs/rm27_m2_method_benchmark_v1.json")
        limits = config["contact_evaluator"]["qualified_contact"]
        physics = config["physics_and_interface"]
        return cls("rm27_m2_docking_contact_contract_v1", physics["physics_dt_s"], physics["control_dt_s"],
                   physics["episode_horizon_s"],
                   limits["load_delay_max_s"], limits["normal_approach_speed_m_s"][0],
                   limits["normal_approach_speed_m_s"][1], limits["tangential_speed_max_m_s"],
                   limits["body_surface_alignment_max_deg"], limits["body_rate_max_rad_s"],
                   limits["target_plane_error_max_m"], limits["penetration_max_m"],
                   limits["normal_impulse_min_N_s"])


@dataclass(frozen=True)
class CTBRActionConfig:
    """Policy-side CTBR bounds, kept separate from the frozen scorer."""

    rate_limit_rad_s: float = 2.0
    thrust_factor_min: float = 0.5
    thrust_factor_max: float = 1.5

    def __post_init__(self) -> None:
        values = (self.rate_limit_rad_s, self.thrust_factor_min, self.thrust_factor_max)
        if not all(math.isfinite(value) for value in values) or self.rate_limit_rad_s <= 0:
            raise ValueError("CTBR action bounds must be finite")
        if not 0 <= self.thrust_factor_min <= 1 <= self.thrust_factor_max:
            raise ValueError("CTBR thrust bounds are invalid")

    @classmethod
    def baseline(cls) -> "CTBRActionConfig":
        return cls(2.0, 0.5, 1.5)

    @classmethod
    def s4_wide(cls) -> "CTBRActionConfig":
        return cls(6.0, 0.2, 2.5)


@dataclass(frozen=True)
class AirframeModel:
    """One immutable airframe identity consumed by the generic task layer."""

    model_id: str
    profile: FlightProfile
    source_mjcf: Path
    geom_groups: Mapping[str, str]
    contact_reference_body_m: np.ndarray
    source_pins: Mapping[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        source = Path(self.source_mjcf)
        reference = np.asarray(self.contact_reference_body_m, dtype=np.float64)
        if not source.is_file() or reference.shape != (3,) or not np.isfinite(reference).all():
            raise ValueError("Airframe source and contact reference are invalid")
        if len(self.geom_groups) == 0 or any(not name or not group for name, group in self.geom_groups.items()):
            raise ValueError("Airframe collision groups cannot be empty")
        for path, expected in self.source_pins.items():
            if digest(ROOT / path) != expected:
                raise ValueError(f"Airframe source pin changed: {path}")
        reference.setflags(write=False)
        object.__setattr__(self, "source_mjcf", source)
        object.__setattr__(self, "contact_reference_body_m", reference)
        object.__setattr__(self, "geom_groups", dict(self.geom_groups))

    @property
    def identity_sha256(self) -> str:
        payload = {
            "model_id": self.model_id,
            "profile_sha256": self.profile.profile_sha256,
            "source_mjcf_sha256": hashlib.sha256(self.source_mjcf.read_bytes()).hexdigest(),
            "geom_groups": sorted(self.geom_groups.items()),
            "contact_reference_body_m": self.contact_reference_body_m.tolist(),
            "source_pins": dict(sorted(self.source_pins.items())),
        }
        return hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()

    @classmethod
    def asm2(cls) -> "AirframeModel":
        geometry_path = ROOT / "assets/asm2/source/metadata/collision_geometry.json"
        geometry = read_json(geometry_path)
        groups = {row["name"]: row["group"] for row in geometry["entries"]}
        source = ROOT / "assets/asm2/source/mujoco/model.xml"
        return cls(
            model_id="rm27_asm2_142g_detailed_v1",
            profile=load_profile(),
            source_mjcf=source,
            geom_groups=groups,
            contact_reference_body_m=np.array([0., 0., -.01986282]),
            source_pins={
                "assets/asm2/source/mujoco/model.xml": digest(source),
                "assets/asm2/source/metadata/collision_geometry.json": digest(geometry_path),
            },
        )

    def build_xml(self, platform: PlatformSpec, physics_dt_s: float) -> str:
        root = ET.parse(self.source_mjcf).getroot()
        asset = root.find("asset")
        if asset is None:
            raise ValueError("Airframe MJCF must contain an asset section")
        for mesh in asset.findall("mesh"):
            mesh.set("file", str(self.source_mjcf.parent / mesh.get("file")))
        option = root.find("option")
        if option is None:
            option = ET.SubElement(root, "option")
        option.set("timestep", str(physics_dt_s))
        option.set("gravity", f"0 0 {-self.profile.gravity_m_s2}")
        option.set("integrator", "implicitfast")
        world = root.find("worldbody")
        body = root.find("worldbody/body[@name='drone']")
        if world is None or body is None:
            raise ValueError("Airframe MJCF must contain worldbody/drone")
        if body.find("freejoint") is None:
            ET.SubElement(body, "freejoint", name="airframe_free")
        inertial = body.find("inertial")
        if inertial is None:
            inertial = ET.SubElement(body, "inertial")
        moments, axes = np.linalg.eigh(self.profile.inertia_kg_m2)
        if np.linalg.det(axes) < 0:
            axes[:, 0] *= -1
        inertial.attrib.pop("fullinertia", None)
        inertial.set("mass", str(self.profile.mass_kg))
        inertial.set("pos", "0 0 0")
        inertial.set("diaginertia", _text(moments))
        inertial.set("quat", _text(_quat_from_matrix(axes)))
        actuators = root.find("actuator")
        if actuators is None:
            actuators = ET.SubElement(root, "actuator")
        if len(actuators):
            raise ValueError("Airframe source already contains actuators; supply a normalized source")
        for index, (hub, axis, yaw) in enumerate(zip(self.profile.hubs_m, self.profile.axes,
                                                      self.profile.yaw_torque_per_thrust_m)):
            site = f"environment_rotor_{index}"
            ET.SubElement(body, "site", name=site, pos=_text(hub), size=".001")
            gear = _text(np.r_[axis, yaw * axis])
            ET.SubElement(actuators, "general", name=f"environment_motor_{index}", site=site,
                          gear=gear, ctrllimited="true",
                          ctrlrange=f"0 {self.profile.max_rotor_thrust_N}",
                          dyntype="filterexact", dynprm=str(self.profile.motor_time_constant_s),
                          actearly="false")
        platform_rotation = platform.rotation
        platform_position = platform.surface_center_m - platform_rotation[:, 2] * platform.thickness_m / 2
        ET.SubElement(world, "geom", name="m2_platform", type="box",
                      pos=_text(platform_position), quat=_text(platform.rotation_wxyz),
                      size=_text(np.r_[platform.half_size_m, platform.thickness_m / 2]),
                      friction=".6 .005 .0001", contype="1", conaffinity="1", margin="0", gap="0")
        return ET.tostring(root, encoding="unicode")


@dataclass(frozen=True)
class EpisodeRecipe:
    """A complete registered free-flight initial condition."""

    recipe_id: str
    standoff_m: float = .50
    tangent_offset_m: np.ndarray = field(default_factory=lambda: np.zeros(2))
    inward_speed_m_s: float = .60
    attitude_error_deg: np.ndarray = field(default_factory=lambda: np.zeros(3))
    tangent_velocity_m_s: np.ndarray = field(default_factory=lambda: np.zeros(2))
    body_rate_rad_s: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def __post_init__(self) -> None:
        for name, shape in (("tangent_offset_m", (2,)), ("attitude_error_deg", (3,)),
                            ("tangent_velocity_m_s", (2,)), ("body_rate_rad_s", (3,))):
            value = np.asarray(getattr(self, name), dtype=np.float64)
            if value.shape != shape or not np.isfinite(value).all():
                raise ValueError(f"{name} has an invalid shape or value")
            value.setflags(write=False)
            object.__setattr__(self, name, value)
        if not math.isfinite(self.standoff_m) or self.standoff_m <= 0 or not math.isfinite(self.inward_speed_m_s):
            raise ValueError("Recipe distance and speed must be finite")


class DockingContactEvaluator:
    """Evaluate the registered M2 contact contract from raw collider records."""

    def __init__(self, airframe: AirframeModel, platform: PlatformSpec, dt: float,
                 task: ContactTaskSpec | None = None):
        self.airframe, self.platform, self.dt = airframe, platform, dt
        self.task = ContactTaskSpec.m2_default() if task is None else task
        self.reset()

    def reset(self) -> None:
        self.first_any_tick = None
        self.first_any = None
        self.first_designated_tick = None
        self.first_designated = None
        self.result = None

    def _point_metrics(self, row: dict, state: np.ndarray) -> dict:
        normal = np.asarray(row["normal_other_to_drone_world"])
        velocity = np.asarray(row["relative_velocity_world_m_s"])
        platform_frame = self.platform.rotation.T
        position = np.asarray(row["position_world_m"])
        local = platform_frame @ (position - self.platform.surface_center_m)
        body_axis = rotation_matrix(state[3:7])[:, 2]
        normal_speed = -float(normal @ velocity)
        tangent_speed = float(np.linalg.norm(velocity + normal_speed * normal))
        return dict(row, platform_position_m=local.tolist(),
                    normal_approach_speed_m_s=normal_speed,
                    tangential_speed_m_s=tangent_speed,
                    alignment_deg=float(np.rad2deg(np.arccos(np.clip(body_axis @ self.platform.normal_world, -1, 1)))),
                    surface_normal_error_deg=float(np.rad2deg(np.arccos(np.clip(normal @ self.platform.normal_world, -1, 1)))),
                    normal_impulse_N_s=float(normal @ np.asarray(row["impulse_on_drone_world_Ns"])))

    @staticmethod
    def _event_summary(points: Sequence[dict], tick: int, dt: float) -> dict:
        return {
            "tick": tick,
            "interval_end_s": tick * dt,
            "groups": sorted({point["group"] for point in points}),
            "points": len(points),
            "min_distance_m": min(point["distance_m"] for point in points),
            "max_normal_impulse_N_s": max(point["normal_impulse_N_s"] for point in points),
        }

    def observe(self, rows: Sequence[dict], pre_state: np.ndarray, tick: int) -> dict | None:
        if self.result is not None:
            return self.result
        touching = [self._point_metrics(row, pre_state) for row in rows if row["distance_m"] <= 0]
        if touching and self.first_any_tick is None:
            self.first_any_tick = tick
            self.first_any = self._event_summary(touching, tick, self.dt)
        if tick == 0 and touching:
            self.result = {"qualified": False, "reason": "INITIAL_OVERLAP", "first_touch": self.first_any}
            return self.result
        designated = [point for point in touching if point["group"] in {"contact_front", "contact_rear"}
                      and point["other_geom"] == "m2_platform"]
        if self.first_designated_tick is not None and (tick - self.first_designated_tick) * self.dt > self.task.load_delay_s:
            self.result = {"qualified": False, "reason": "UNLOADED_FIRST_TOUCH",
                           "first_touch": self.first_any, "first_designated": self.first_designated}
            return self.result
        if not designated:
            return None
        if self.first_designated_tick is None:
            self.first_designated_tick = tick
            self.first_designated = self._event_summary(designated, tick, self.dt)
        groups = {point["group"] for point in designated if point["normal_impulse_N_s"] >= 1e-7}
        valid = all(self.task.normal_speed_min_m_s <= point["normal_approach_speed_m_s"] <= self.task.normal_speed_max_m_s
                    and point["tangential_speed_m_s"] <= self.task.tangent_speed_max_m_s
                    and point["alignment_deg"] <= self.task.alignment_max_deg
                    and point["surface_normal_error_deg"] <= self.task.alignment_max_deg
                    and abs(point["platform_position_m"][0]) <= self.platform.half_size_m[0]
                    and abs(point["platform_position_m"][1]) <= self.platform.half_size_m[1]
                    and abs(point["platform_position_m"][2]) <= self.task.plane_error_max_m
                    and -point["distance_m"] <= self.task.penetration_max_m for point in designated)
        body_rate = float(np.linalg.norm(pre_state[10:13]))
        if groups == {"contact_front", "contact_rear"} and valid and body_rate <= self.task.body_rate_max_rad_s:
            self.result = {"qualified": True, "reason": "QUALIFIED", "first_touch": self.first_any,
                           "first_designated": self.first_designated,
                           "qualified_tick": tick,
                           "qualified_contact": self._event_summary(designated, tick, self.dt)}
        return self.result

    def finish(self) -> dict:
        if self.result is None:
            self.result = {"qualified": False,
                           "reason": "NO_SIGNED_TOUCH" if self.first_any is None else "UNLOADED_FIRST_TOUCH",
                           "first_touch": self.first_any, "first_designated": self.first_designated}
        return self.result


class NativeContactBackend:
    """One native free-flight world for one :class:`AirframeModel` instance."""

    def __init__(self, airframe: AirframeModel, platform: PlatformSpec, task: ContactTaskSpec,
                 action_config: CTBRActionConfig | None = None):
        if mujoco.__version__ != "3.12.0":
            raise RuntimeError("Use the pinned native-env MuJoCo 3.12.0 runtime")
        self.airframe, self.platform = airframe, platform
        self.profile = airframe.profile
        self.action_config = CTBRActionConfig.baseline() if action_config is None else action_config
        self.physics_dt_s = task.physics_dt_s
        self.control_dt_s = task.control_dt_s
        self.substeps = round(self.control_dt_s / self.physics_dt_s)
        if self.substeps < 1 or not math.isclose(self.substeps * self.physics_dt_s, self.control_dt_s):
            raise ValueError("Policy period must be an integer number of physics steps")
        if not math.isclose(self.control_dt_s, self.profile.policy_dt_s):
            raise ValueError("Task control period must match the airframe policy period")
        xml = airframe.build_xml(platform, self.physics_dt_s)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.entries = {name: {"group": group} for name, group in airframe.geom_groups.items()}
        if self.model.nu != 4 or self.model.nq != 7 or self.model.nv != 6:
            raise RuntimeError("Airframe instance must compile as one free body with four actuators")
        if self.model.geom("m2_platform").id < 0 or any(self.model.geom(name).id < 0 for name in self.entries):
            raise RuntimeError("Registered airframe or platform geometry is absent")
        self.xml_sha256 = hashlib.sha256(xml.encode()).hexdigest()
        self.tick = 0
        self.pre_state = np.zeros(13)
        self.reset(np.r_[platform.surface_center_m + platform.normal_world * .5, [1., 0., 0., 0.], np.zeros(6)])

    def state(self) -> np.ndarray:
        return np.r_[self.data.qpos, self.data.qvel].copy()

    def reset(self, state: np.ndarray) -> list[dict]:
        state = np.asarray(state, dtype=np.float64)
        if state.shape != (13,) or not np.isfinite(state).all() or not np.isclose(np.linalg.norm(state[3:7]), 1.):
            raise ValueError("Expected a finite 13D state with a unit quaternion")
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:] = state[:7]
        self.data.qvel[:] = state[7:]
        self.data.act[:] = self.data.ctrl[:] = self.profile.hover_motor_thrust_N
        mujoco.mj_forward(self.model, self.data)
        self.tick = 0
        self.pre_state = self.state()
        return records(self.model, self.data, self.entries, 0,
                       (self.pre_state[:3], self.pre_state[7:10],
                        rotation_matrix(self.pre_state[3:7]) @ self.pre_state[10:13]))

    def set_action(self, action: np.ndarray) -> tuple[np.ndarray, bool]:
        action = np.asarray(action, dtype=np.float64)
        if action.shape != (4,) or not np.isfinite(action).all():
            raise ValueError("Expected a finite normalized 4D action")
        normalized = np.tanh(action)
        config = self.action_config
        # Collective zero is the physical hover command.  Keep the signed
        # policy output centred at hover while preserving the configured
        # asymmetric authority around it.
        if normalized[3] >= 0.:
            thrust_factor = 1. + normalized[3] * (config.thrust_factor_max - 1.)
        else:
            thrust_factor = 1. + normalized[3] * (1. - config.thrust_factor_min)
        command = np.r_[self.profile.hover_thrust_N * thrust_factor,
                        config.rate_limit_rad_s * normalized[:3]]
        saturated = self.set_ctbr(command, rate_limit_override_rad_s=config.rate_limit_rad_s)
        return normalized, saturated

    def set_ctbr(self, command: np.ndarray, *, rate_limit_override_rad_s: float | None = None) -> bool:
        """Apply a physical ``[total thrust, body rates]`` command.

        This diagnostic entry point still uses the pinned FlightProfile rotor
        thrust cap.  An optional rate limit allows S3 reachability comparisons
        to distinguish a command-rate bound from the rotor hardware limit.
        """
        command = np.asarray(command, dtype=np.float64)
        if command.shape != (4,) or not np.isfinite(command).all():
            raise ValueError("Expected a finite physical CTBR command")
        target, saturated = allocate_ctbr(
            self.profile, command[None, :], self.data.qvel[None, 3:6],
            rate_limit_override_rad_s=rate_limit_override_rad_s)
        self.data.ctrl[:] = target[0]
        return bool(saturated[0])

    def step_control(self) -> list[tuple[int, np.ndarray, list[dict]]]:
        observations = []
        for _ in range(self.substeps):
            self.pre_state = self.state()
            self.tick += 1
            mujoco.mj_step(self.model, self.data)
            state = self.state()
            if (any(w.number for w in self.data.warning) or not np.isfinite(np.r_[state, self.data.act]).all()
                    or not math.isclose(self.data.time, self.tick * self.physics_dt_s,
                                        rel_tol=1e-10, abs_tol=1e-12)):
                raise RuntimeError(f"Native contact environment failed at physics tick {self.tick}")
            rows = records(self.model, self.data, self.entries, self.tick,
                           (self.pre_state[:3], self.pre_state[7:10],
                            rotation_matrix(self.pre_state[3:7]) @ self.pre_state[10:13]))
            observations.append((self.tick, self.pre_state.copy(), rows))
        return observations


class ContactEnvironment:
    """Generic PPO-facing environment around a registered airframe instance."""

    observation_dim = 22
    action_dim = 4

    def __init__(self, airframe: AirframeModel, platform: PlatformSpec | None = None,
                 recipes: Sequence[EpisodeRecipe] | None = None, *, task: ContactTaskSpec | None = None,
                 device: str = "cpu", action_config: CTBRActionConfig | None = None,
                 observation_variant: str = "baseline"):
        self.airframe = airframe
        self.airframe_identity = airframe.identity_sha256
        self.platform = PlatformSpec.m2_default() if platform is None else platform
        self.recipes = tuple(recipes or (EpisodeRecipe("baseline"),))
        self.device = device
        if observation_variant not in {"baseline", "diagnostic"}:
            raise ValueError("Unknown contact observation variant")
        self.observation_variant = observation_variant
        self.action_config = CTBRActionConfig.baseline() if action_config is None else action_config
        self.recipe_index = 0
        self.previous_action = np.zeros(4)
        self.episode_steps = 0
        self.episode_result: dict | None = None
        self.episode_trace: list[dict] = []
        self.last_episode_trace: list[dict] = []
        self.step_error_m = 0.0
        self.task = ContactTaskSpec.m2_default() if task is None else task
        self.backend = NativeContactBackend(airframe, self.platform, self.task, self.action_config)
        if not math.isclose(self.task.horizon_s / self.task.control_dt_s,
                            round(self.task.horizon_s / self.task.control_dt_s), abs_tol=1e-12):
            raise ValueError("Task horizon must contain an integer number of policy steps")
        from .contact_scorer_v2 import ContactScorerV2
        from .contact_reward import RewardConfig
        self._scorer = ContactScorerV2(self.platform)
        self._scorer.reset_incremental()
        self.reward_config = RewardConfig()
        self.reset()

    @classmethod
    def asm2(cls, recipes: Sequence[EpisodeRecipe] | None = None, *, task: ContactTaskSpec | None = None,
             device: str = "cpu", action_config: CTBRActionConfig | None = None,
             observation_variant: str = "baseline") -> "ContactEnvironment":
        return cls(AirframeModel.asm2(), PlatformSpec.m2_default(), recipes, task=task, device=device,
                   action_config=action_config, observation_variant=observation_variant)

    def _state_for_recipe(self, recipe: EpisodeRecipe) -> np.ndarray:
        platform_rotation = self.platform.rotation
        body_rotation = platform_rotation @ rotation_matrix(_euler_xyz(recipe.attitude_error_deg))
        quat = _quat_from_matrix(body_rotation)
        surface_point = self.platform.surface_center_m + platform_rotation[:, :2] @ recipe.tangent_offset_m
        contact_point = body_rotation @ self.airframe.contact_reference_body_m
        position = surface_point + platform_rotation[:, 2] * recipe.standoff_m - contact_point
        velocity = (-platform_rotation[:, 2] * recipe.inward_speed_m_s
                    + platform_rotation[:, :2] @ recipe.tangent_velocity_m_s)
        return np.r_[position, quat, velocity, recipe.body_rate_rad_s]

    def reset(self, recipe: EpisodeRecipe | None = None):
        if recipe is None:
            recipe = self.recipes[self.recipe_index % len(self.recipes)]
            self.recipe_index += 1
        state = self._state_for_recipe(recipe)
        initial_rows = self.backend.reset(state)
        self._scorer.reset()
        self._scorer.reset_incremental()
        self.previous_action[:] = 0
        self.episode_steps = 0
        self.episode_result = None
        self.episode_trace = []
        self._recipe = recipe
        return self.observation()

    def _observation_array(self) -> np.ndarray:
        state = self.backend.state()
        platform_frame = self.platform.rotation.T
        body_relative = platform_frame @ rotation_matrix(state[3:7])
        relative_quat = _quat_from_matrix(body_relative)
        position = platform_frame @ (state[:3] - self.platform.surface_center_m)
        velocity = platform_frame @ state[7:10]
        observation = np.r_[position, velocity, relative_quat, state[10:13], self.previous_action,
                            self.platform.normal_world, self.platform.half_size_m]
        if self.observation_variant == "diagnostic":
            rotation = rotation_matrix(state[3:7])
            gravity_body = rotation.T @ np.array([0., 0., -1.])
            contact_velocity = state[7:10] + np.cross(
                rotation @ state[10:13], rotation @ self.airframe.contact_reference_body_m)
            local_velocity = platform_frame @ contact_velocity
            normal_speed = max(-float(self.platform.normal_world @ contact_velocity), .02)
            tau = max(float(position[2]), 0.) / normal_speed
            gravity_local = platform_frame @ np.array([0., 0., -self.airframe.profile.gravity_m_s2])
            predicted_tangent_velocity = local_velocity[:2] + gravity_local[:2] * tau
            observation = np.r_[observation, gravity_body, predicted_tangent_velocity]
        expected_dim = self.observation_dim + (5 if self.observation_variant == "diagnostic" else 0)
        if observation.shape != (expected_dim,) or not np.isfinite(observation).all():
            raise RuntimeError("Contact observation is non-finite or has the wrong dimension")
        return observation.astype(np.float32)

    def observation(self) -> dict:
        try:
            import torch
        except ImportError:
            value = self._observation_array()[None, :]
            return {"policy": value, "critic": value.copy()}
        value = torch.from_numpy(self._observation_array()).to(self.device).unsqueeze(0)
        return {"policy": value, "critic": value.clone()}

    def step(self, action):
        action = np.asarray(action.detach().cpu().numpy() if hasattr(action, "detach") else action, dtype=np.float64)
        action = action.reshape(-1, 4)
        if action.shape != (1, 4):
            raise ValueError("The initial environment supports one registered world")
        from .contact_reward import reward_step
        from .contact_scorer_v2 import ContactScorerV2
        normalized_action, saturated = self.backend.set_action(action[0])
        previous_state = self.backend.state()
        # The M2 observation names the accepted command in physical CTBR
        # order [collective, p, q, r], while the policy action is [p, q, r,
        # collective].  Keep that conversion explicit at the boundary.
        self.previous_action = np.r_[normalized_action[3], normalized_action[:3]]
        self.episode_steps += 1
        new_samples = []
        for tick, pre_state, rows in self.backend.step_control():
            sample = dict(tick=tick, pre_state=pre_state.tolist(), records=rows)
            self.episode_trace.append(sample)
            new_samples.append(sample)
        terminated = False
        truncated = False
        # Evaluate only the newly appended physics ticks.  At a terminal point
        # independently rescore the saved trace to preserve the evaluator
        # contract and catch any streaming implementation regression.
        if self.episode_result is None:
            candidate = self._scorer.update_incremental(new_samples)
            terminal_reasons = {"EXPLICIT_CRASH_FLAG", "BODY_PENETRATION",
                                "QUALIFIED", "FIRST_TOUCH_UNLOADED", "KINEMATIC_GATE"}
            if candidate is not None and (candidate.get("outcome") == "CRASH"
                                          or candidate.get("reason") in terminal_reasons):
                independent = ContactScorerV2(self.platform).evaluate(self.episode_trace)
                if independent != candidate:
                    raise RuntimeError(f"Incremental scorer disagrees with independent evaluation: candidate={candidate!r} independent={independent!r}")
                self.episode_result = independent
                terminated = True
            elif self.episode_steps >= round(self.task.horizon_s / self.task.control_dt_s):
                candidate = self._scorer.finalize_incremental()
                independent = ContactScorerV2(self.platform).evaluate(self.episode_trace)
                if independent != candidate:
                    raise RuntimeError(f"Incremental horizon result disagrees with independent evaluation: candidate={candidate!r} independent={independent!r}")
                self.episode_result = independent
                truncated = True
        state = self.backend.state()
        reward_result = self.episode_result
        if reward_result is not None and reward_result["reason"] == "FIRST_TOUCH_UNLOADED":
            # No confirmed event exists. Use actual pre-touch state and contact
            # point for shaping only, leaving the independent result untouched.
            tick = reward_result["first_designated"]["tick"]
            sample = self.episode_trace[tick - 1]
            row = next(row for row in sample["records"] if row["group"] in {"contact_front", "contact_rear"}
                       and row["other_geom"] == "m2_platform" and row["distance_m"] <= 0.)
            metrics = self._scorer._metrics(np.asarray(sample["pre_state"]), np.asarray(row["position_world_m"]), row)
            reward_result = {**reward_result, "metrics": metrics}
        reward_value = reward_step(self._reward_state(previous_state), self._reward_state(state),
                                   done=terminated or truncated,
                                   scorer_result=reward_result if terminated or truncated else None,
                                   platform=self.platform, config=self.reward_config,
                                   airframe_reference_body_m=self.airframe.contact_reference_body_m)
        self.step_error_m = float(np.linalg.norm(state[:3] - self.platform.surface_center_m))
        info = {"saturated": saturated, "episode_result": self.episode_result,
                "recipe_id": self._recipe.recipe_id, "airframe_identity": self.airframe_identity}
        try:
            import torch
        except ImportError:
            reward = np.array([reward_value], dtype=np.float32)
            done = np.array([terminated], dtype=bool)
            timeout = np.array([truncated], dtype=bool)
        else:
            reward = torch.tensor([reward_value], dtype=torch.float32, device=self.device)
            done = torch.tensor([terminated], dtype=torch.bool, device=self.device)
            timeout = torch.tensor([truncated], dtype=torch.bool, device=self.device)
        if terminated or truncated:
            info["final_result"] = self.episode_result
            self.last_episode_trace = self.episode_trace
            info["trace_physics_ticks"] = len(self.last_episode_trace)
            info["terminal_observation"] = self.observation()
            observation = self.reset()
        else:
            observation = self.observation()
        return observation, reward, done, timeout, info

    @staticmethod
    def _reward_state(state: np.ndarray) -> dict:
        rotation = rotation_matrix(state[3:7])
        return {"position": state[:3].copy(), "velocity": state[7:10].copy(),
                "rotation": rotation, "body_rate": state[10:13].copy()}


__all__ = ["AirframeModel", "CTBRActionConfig", "ContactEnvironment", "ContactTaskSpec", "DockingContactEvaluator",
           "EpisodeRecipe", "NativeContactBackend", "PlatformSpec"]

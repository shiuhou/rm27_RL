"""World-frame contact recipes and frozen family splits for S2."""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import json
import math
from typing import Iterable

import numpy as np

from .contact_environment import EpisodeRecipe, PlatformSpec, _euler_xyz


def _rotation_xyz_degrees(angles_deg: np.ndarray) -> np.ndarray:
    return _matrix_from_quaternion(_euler_xyz(angles_deg))


def _matrix_from_quaternion(quaternion: np.ndarray) -> np.ndarray:
    from .flight_suite import rotation_matrix
    return rotation_matrix(np.asarray(quaternion, dtype=float))


def _matrix_to_xyz_degrees(matrix: np.ndarray) -> np.ndarray:
    matrix = np.asarray(matrix, dtype=float)
    pitch = math.asin(float(np.clip(-matrix[2, 0], -1., 1.)))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(float(matrix[2, 1]), float(matrix[2, 2]))
        yaw = math.atan2(float(matrix[1, 0]), float(matrix[0, 0]))
    else:
        roll = 0.
        yaw = math.atan2(float(-matrix[0, 1]), float(matrix[1, 1]))
    return np.rad2deg([roll, pitch, yaw])


@dataclass(frozen=True)
class WorldFrameRecipe:
    """A recipe expressed in world coordinates and a platform-relative azimuth."""

    recipe_id: str
    family: str
    split: str
    approach_azimuth_deg: float
    world_horizontal_speed_m_s: float
    normal_speed_m_s: float
    normal_distance_m: float
    world_tangent_offset_m: np.ndarray = field(default_factory=lambda: np.zeros(3))
    world_attitude_error_deg: np.ndarray = field(default_factory=lambda: np.zeros(3))
    world_body_rate_rad_s: np.ndarray = field(default_factory=lambda: np.zeros(3))
    exploration_only: bool = False

    def __post_init__(self) -> None:
        if self.split not in {"train", "dev", "test", "exploration"}:
            raise ValueError("Unknown recipe split")
        if not all(math.isfinite(float(value)) for value in
                    (self.approach_azimuth_deg, self.world_horizontal_speed_m_s,
                     self.normal_speed_m_s, self.normal_distance_m)):
            raise ValueError("World recipe scalar is non-finite")
        if self.world_horizontal_speed_m_s < 0 or self.normal_speed_m_s < 0 or self.normal_distance_m <= 0:
            raise ValueError("World recipe speed or distance is invalid")
        for name in ("world_tangent_offset_m", "world_attitude_error_deg", "world_body_rate_rad_s"):
            value = np.asarray(getattr(self, name), dtype=float)
            if value.shape != (3,) or not np.isfinite(value).all():
                raise ValueError(f"{name} must be finite 3D data")
            value.setflags(write=False)
            object.__setattr__(self, name, value)
        if self.exploration_only and self.split != "exploration":
            raise ValueError("Exploration recipes must use the exploration split")

    def to_episode_recipe(self, platform: PlatformSpec) -> EpisodeRecipe:
        """Convert a horizontal-world entry state to task fields.

        Zero ``world_attitude_error_deg`` means a world-horizontal body.  The
        local attitude error therefore cancels the platform tilt at reset.
        The tangent position is placed upstream by the expected normal travel
        time, with ``world_tangent_offset_m`` retained as an additional offset.
        """
        platform_rotation = platform.rotation
        azimuth = math.radians(self.approach_azimuth_deg)
        downhill = platform_rotation[:, 0]
        across = platform_rotation[:, 1]
        normal = platform_rotation[:, 2]
        approach_direction = -math.cos(azimuth) * downhill + math.sin(azimuth) * across
        tangent_velocity_world = self.world_horizontal_speed_m_s * approach_direction
        tangent_velocity_local = platform_rotation.T @ tangent_velocity_world
        expected_approach_time_s = self.normal_distance_m / max(self.normal_speed_m_s, 1e-9)
        upstream_offset_world = -tangent_velocity_world * expected_approach_time_s
        local_offset = platform_rotation.T @ (upstream_offset_world + self.world_tangent_offset_m)

        desired_world_rotation = _rotation_xyz_degrees(self.world_attitude_error_deg)
        local_error = platform_rotation.T @ desired_world_rotation
        attitude_error_local = _matrix_to_xyz_degrees(local_error)
        body_rotation = platform_rotation @ _rotation_xyz_degrees(attitude_error_local)
        body_rate_body = body_rotation.T @ self.world_body_rate_rad_s
        return EpisodeRecipe(
            recipe_id=self.recipe_id,
            standoff_m=self.normal_distance_m,
            tangent_offset_m=local_offset[:2],
            inward_speed_m_s=self.normal_speed_m_s,
            attitude_error_deg=attitude_error_local,
            tangent_velocity_m_s=tangent_velocity_local[:2],
            body_rate_rad_s=body_rate_body,
        )

    def as_dict(self) -> dict:
        data = {
            "recipe_id": self.recipe_id,
            "family": self.family,
            "split": self.split,
            "approach_azimuth_deg": self.approach_azimuth_deg,
            "world_horizontal_speed_m_s": self.world_horizontal_speed_m_s,
            "normal_speed_m_s": self.normal_speed_m_s,
            "normal_distance_m": self.normal_distance_m,
            "world_tangent_offset_m": self.world_tangent_offset_m.tolist(),
            "world_attitude_error_deg": self.world_attitude_error_deg.tolist(),
            "world_body_rate_rad_s": self.world_body_rate_rad_s.tolist(),
            "exploration_only": self.exploration_only,
        }
        return data


def manifest_sha256(recipes: Iterable[WorldFrameRecipe]) -> str:
    payload = [recipe.as_dict() for recipe in recipes]
    return hashlib.sha256(json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


__all__ = ["WorldFrameRecipe", "manifest_sha256"]

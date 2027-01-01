"""Actuator/joint configuration schema and safety validator."""

from __future__ import annotations

from dataclasses import asdict, dataclass


@dataclass(frozen=True)
class JointSpec:
    name: str
    can_id: int
    bus: str
    gear_ratio: float
    pos_min_rad: float
    pos_max_rad: float
    max_torque_nm: float
    kp: float
    kd: float
    home_rad: float = 0.0

    def to_dict(self) -> dict[str, object]:
        return asdict(self)


def default_humanoid_config() -> list[JointSpec]:
    """Generic 12-DOF bipedal lower-body configuration (6 joints per leg)."""
    specs: list[JointSpec] = []
    cid = 1
    for side in ("left", "right"):
        for joint, lo, hi, tau, kp, kd in (
            ("hip_yaw", -0.6, 0.6, 18.0, 45.0, 1.8),
            ("hip_roll", -0.5, 0.5, 22.0, 55.0, 2.0),
            ("hip_pitch", -1.4, 1.1, 28.0, 65.0, 2.4),
            ("knee_pitch", 0.0, 2.1, 32.0, 70.0, 2.6),
            ("ankle_pitch", -0.8, 0.8, 16.0, 40.0, 1.4),
            ("ankle_roll", -0.4, 0.4, 14.0, 35.0, 1.2),
        ):
            bus = "can0" if side == "left" else "can1"
            specs.append(JointSpec(f"{side}_{joint}", cid, bus, 9.0, lo, hi, tau, kp, kd, 0.0))
            cid += 1
    return specs


def validate_config(joints: list[JointSpec]) -> list[str]:
    """Return a list of safety/consistency error strings (empty means valid)."""
    errors: list[str] = []
    seen_names: set[str] = set()
    seen_bus_ids: set[tuple[str, int]] = set()

    for j in joints:
        if j.name in seen_names:
            errors.append(f"Duplicate joint name: {j.name}")
        seen_names.add(j.name)

        key = (j.bus, j.can_id)
        if key in seen_bus_ids:
            errors.append(f"CAN ID collision on {j.bus}: id={j.can_id} ({j.name})")
        seen_bus_ids.add(key)

        if not (1 <= j.can_id <= 0x7FF):
            errors.append(f"Invalid 11-bit CAN ID for {j.name}: {j.can_id}")
        if j.gear_ratio <= 0:
            errors.append(f"Non-positive gear ratio for {j.name}: {j.gear_ratio}")
        if j.pos_min_rad >= j.pos_max_rad:
            errors.append(f"Invalid position range for {j.name}: [{j.pos_min_rad}, {j.pos_max_rad}]")
        if not (j.pos_min_rad <= j.home_rad <= j.pos_max_rad):
            errors.append(f"Home position outside limits for {j.name}: {j.home_rad}")
        if j.max_torque_nm <= 0 or j.kp < 0 or j.kd < 0:
            errors.append(f"Invalid torque/PD gains for {j.name}")
    return errors

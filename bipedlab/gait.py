"""Cycloid swing / flat stance gait trajectory generator."""

from __future__ import annotations

import math

from .kinematics import leg_ik_2d


def generate_walk_cycle(
    steps: int = 40,
    stride_m: float = 0.14,
    clearance_m: float = 0.05,
    nom_height_m: float = 0.40,
    thigh_len: float = 0.24,
    shin_len: float = 0.24,
) -> list[dict[str, float]]:
    """Generate a single-period left/right foot and joint-angle gait trajectory."""
    frames: list[dict[str, float]] = []
    for i in range(steps):
        phase = i / steps
        def _leg(phi: float) -> tuple[float, float, float, float]:
            if phi < 0.5:  # stance: sweep backward at constant height
                u = phi / 0.5
                x = stride_m * (0.5 - u)
                z = -nom_height_m
            else:          # swing: cycloid lift forward
                u = (phi - 0.5) / 0.5
                x = stride_m * (-0.5 + u)
                z = -nom_height_m + clearance_m * math.sin(math.pi * u)
            hip, knee = leg_ik_2d(x, z, thigh_len, shin_len)
            return x, z, hip, knee

        lx, lz, lhip, lknee = _leg(phase)
        rx, rz, rhip, rknee = _leg((phase + 0.5) % 1.0)
        frames.append({
            "phase": round(phase, 4),
            "left_x": round(lx, 4), "left_z": round(lz, 4),
            "left_hip_rad": round(lhip, 4), "left_knee_rad": round(lknee, 4),
            "right_x": round(rx, 4), "right_z": round(rz, 4),
            "right_hip_rad": round(rhip, 4), "right_knee_rad": round(rknee, 4),
        })
    return frames

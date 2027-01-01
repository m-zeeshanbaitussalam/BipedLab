"""Analytical 2-link sagittal-plane humanoid leg FK and IK solvers."""

from __future__ import annotations

import math


def leg_fk_2d(
    hip_pitch: float,
    knee_pitch: float,
    thigh_len: float = 0.24,
    shin_len: float = 0.24,
) -> tuple[float, float]:
    """Return foot (x, z) relative to hip (z points downward when negative)."""
    knee_x = thigh_len * math.sin(hip_pitch)
    knee_z = -thigh_len * math.cos(hip_pitch)
    foot_x = knee_x + shin_len * math.sin(hip_pitch - knee_pitch)
    foot_z = knee_z - shin_len * math.cos(hip_pitch - knee_pitch)
    return foot_x, foot_z


def leg_ik_2d(
    target_x: float,
    target_z: float,
    thigh_len: float = 0.24,
    shin_len: float = 0.24,
) -> tuple[float, float]:
    """Analytical knee-forward IK returning (hip_pitch, knee_pitch) in radians."""
    dist_sq = target_x * target_x + target_z * target_z
    max_r = thigh_len + shin_len
    min_r = abs(thigh_len - shin_len)
    if dist_sq > (max_r - 1e-9) ** 2 or dist_sq < (min_r + 1e-9) ** 2:
        raise ValueError(f"Target ({target_x:.3f}, {target_z:.3f}) outside reachable workspace [{min_r:.3f}, {max_r:.3f}]")

    cos_knee = (dist_sq - thigh_len * thigh_len - shin_len * shin_len) / (2.0 * thigh_len * shin_len)
    cos_knee = max(-1.0, min(1.0, cos_knee))
    knee_pitch = math.acos(cos_knee)

    alpha = math.atan2(target_x, -target_z)
    beta = math.atan2(shin_len * math.sin(knee_pitch), thigh_len + shin_len * math.cos(knee_pitch))
    hip_pitch = alpha + beta
    return hip_pitch, knee_pitch

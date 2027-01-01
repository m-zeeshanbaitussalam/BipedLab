"""Single-joint PD actuator torque-limit & thermal rise simulator."""

from __future__ import annotations

from .config import JointSpec


def pd_step_sim(
    joint: JointSpec,
    target_rad: float,
    duration_s: float = 0.6,
    dt_s: float = 0.002,
    inertia: float = 0.045,
    damping: float = 0.15,
    torque_constant_r: float = 0.012,
) -> dict[str, object]:
    """Simulate a PD-controlled joint tracking target_rad with torque clamping & Joule heating."""
    q = joint.home_rad
    dq = 0.0
    temp_c = 25.0
    peak_tau = 0.0
    saturated = False
    trace: list[dict[str, float]] = []

    steps = max(1, int(duration_s / dt_s))
    for i in range(steps):
        raw_tau = joint.kp * (target_rad - q) + joint.kd * (0.0 - dq)
        if abs(raw_tau) > joint.max_torque_nm:
            saturated = True
            tau = joint.max_torque_nm if raw_tau > 0 else -joint.max_torque_nm
        else:
            tau = raw_tau
        peak_tau = max(peak_tau, abs(tau))

        ddq = (tau - damping * dq) / inertia
        dq += ddq * dt_s
        q += dq * dt_s
        q = max(joint.pos_min_rad, min(joint.pos_max_rad, q))
        temp_c += (tau * tau * torque_constant_r - 0.02 * (temp_c - 25.0)) * dt_s

        if i % 25 == 0 or i == steps - 1:
            trace.append({"t": round(i * dt_s, 4), "q": round(q, 4), "tau": round(tau, 3), "temp_c": round(temp_c, 3)})

    return {
        "joint": joint.name,
        "target_rad": target_rad,
        "final_q_rad": round(q, 4),
        "steady_error_rad": round(abs(target_rad - q), 5),
        "peak_torque_nm": round(peak_tau, 3),
        "saturated": saturated,
        "final_temp_c": round(temp_c, 3),
        "trace": trace,
    }

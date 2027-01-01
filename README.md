# BipedLab

**Zero-dependency humanoid robotics toolkit: analytical leg FK/IK, CAN/actuator config validator, PD torque-limit & thermal simulator, and cycloid gait generator.**

Built 100% clean-room under the MIT License by **[m-zeeshanbaitussalam](https://github.com/m-zeeshanbaitussalam)**.

---

## Features

- **Zero runtime dependencies** — pure Python 3.10+ stdlib (Windows, Linux, macOS).
- **Actuator & CAN Safety Validator** — checks duplicate joint names, CAN bus ID collisions, valid 11-bit IDs, gear ratios, limits, home angles, and PD gains.
- **Analytical 2-Link Leg FK / IK** — exact sagittal-plane forward & inverse kinematics with workspace reachability checks.
- **Cycloid Walking Gait Generator** — produces phase-synchronized left/right foot trajectories and joint angles.
- **PD Torque & Thermal Step Simulator** — models torque clamping/saturation, inertia/damping dynamics, and Joule heating rise.

## Quick Start

```bash
pip install -e .
bipedlab validate
bipedlab gait --steps 20
bipedlab sim --joint left_knee_pitch --target 0.8
```

## Run Tests

```bash
python -m unittest discover -s tests -v
```

## License

MIT — © 2027 Muhammad Zeeshan (`m-zeeshanbaitussalam`).

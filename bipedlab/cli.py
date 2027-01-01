"""Command-line interface for BipedLab."""

from __future__ import annotations

import argparse
import json

from . import __version__
from .config import default_humanoid_config, validate_config
from .gait import generate_walk_cycle
from .sim import pd_step_sim


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="bipedlab", description="Humanoid robotics kinematics, validator & PD simulator.")
    p.add_argument("--version", action="version", version=f"bipedlab {__version__}")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("validate", help="Validate the default 12-DOF lower-body humanoid config")
    gp = sub.add_parser("gait", help="Generate a walking gait cycle trajectory")
    gp.add_argument("--steps", type=int, default=20)
    sp = sub.add_parser("sim", help="Simulate PD step response on a joint")
    sp.add_argument("--joint", default="left_knee_pitch")
    sp.add_argument("--target", type=float, default=0.8)

    args = p.parse_args(argv)
    joints = default_humanoid_config()

    if args.cmd == "validate":
        errs = validate_config(joints)
        print(json.dumps({"joint_count": len(joints), "valid": not errs, "errors": errs}, indent=2))
        return 0 if not errs else 1

    if args.cmd == "gait":
        frames = generate_walk_cycle(steps=args.steps)
        print(json.dumps({"steps": len(frames), "sample": frames[:4]}, indent=2))
        return 0

    if args.cmd == "sim":
        match = next((j for j in joints if j.name == args.joint), None)
        if match is None:
            print(f"Unknown joint: {args.joint}")
            return 1
        print(json.dumps(pd_step_sim(match, args.target), indent=2))
        return 0

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

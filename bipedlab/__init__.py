"""BipedLab — Zero-dependency Humanoid Robotics Kinematics, Validator & Sim Toolkit."""

__version__ = "1.0.0"

from .config import JointSpec, default_humanoid_config, validate_config
from .gait import generate_walk_cycle
from .kinematics import leg_fk_2d, leg_ik_2d
from .sim import pd_step_sim

__all__ = [
    "JointSpec",
    "default_humanoid_config",
    "validate_config",
    "leg_fk_2d",
    "leg_ik_2d",
    "generate_walk_cycle",
    "pd_step_sim",
    "__version__",
]

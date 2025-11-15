"""Configuration and data structures for steering control system."""

from dataclasses import dataclass, field
from enum import IntEnum
from typing import Dict
import numpy as np


class WheelIndex(IntEnum):
    """Enum for wheel indices."""
    FL = 0  # Front Left
    FR = 1  # Front Right
    RL = 2  # Rear Left
    RR = 3  # Rear Right


@dataclass
class Config:
    """Configuration parameters for the 4-wheel steering control system.

    All parameters are based on the steering-control-spec.md document.
    """

    # Geometry parameters
    L: float = 2.0          # Wheelbase (m)
    W: float = 1.5          # Track width (m)

    # Steering parameters
    k_max: float = 1.0      # Maximum curvature (1/m)
    sigma: float = 0.0      # Rear-steer ratio [-1..1]
    eps: float = 0.001      # Small-angle guard (rad)
    huge_number: float = 1e9  # Approximation for infinite radius

    # Control parameters
    Kp: float = 5.0         # Proportional gain for steering control
    Kd: float = 0.5         # Derivative gain for steering control
    allowed_error_difference: float = 0.1  # Max deviation between wheels on same axle (rad)

    # Coordination parameters (for handling stuck/slipping wheels)
    coordination_threshold: float = 0.10  # Error difference threshold to trigger coordination (rad)
    coordination_factor: float = 0.0      # Duty reduction for ahead wheel (0.0 = full wait, 1.0 = no coordination)

    # Drive parameters
    omega_max: float = 10.0  # Maximum wheel angular speed (rad/s)
    tau_max: float = 50.0    # Maximum wheel torque (Nm)
    b_max: float = 0.3       # Maximum relative torque bias

    # Calibration parameters (per wheel)
    # theta_meas[i] = a[i] * n[i] + b[i]
    rad_per_turn: Dict[WheelIndex, float] = field(default_factory=lambda: {
        WheelIndex.FL: 0.1,
        WheelIndex.FR: 0.1,
        WheelIndex.RL: 0.1,
        WheelIndex.RR: 0.1,
    })

    steering_offset: Dict[WheelIndex, float] = field(default_factory=lambda: {
        WheelIndex.FL: 0.0,
        WheelIndex.FR: 0.0,
        WheelIndex.RL: 0.0,
        WheelIndex.RR: 0.0,
    })

    def __post_init__(self):
        """Validate configuration parameters."""
        if self.L <= 0:
            raise ValueError("Wheelbase L must be positive")
        if self.W <= 0:
            raise ValueError("Track width W must be positive")
        if self.k_max <= 0:
            raise ValueError("Maximum curvature k_max must be positive")
        if not -1.0 <= self.sigma <= 1.0:
            raise ValueError("Rear-steer ratio sigma must be in [-1, 1]")
        if self.Kp < 0 or self.Kd < 0:
            raise ValueError("Control gains Kp and Kd must be non-negative")

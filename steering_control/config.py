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

    # Nonlinear calibration parameters (per wheel)
    # Converts tachometer readings to steering angles using nonlinear function
    # theta_meas[i] = tacho_to_steering_deg(n[i] - t_center[i], ...)

    # Tachometer value at center position (steering angle = 0)
    t_center: Dict[WheelIndex, float] = field(default_factory=lambda: {
        WheelIndex.FL: 0.0,
        WheelIndex.FR: 0.0,
        WheelIndex.RL: 0.0,
        WheelIndex.RR: 0.0,
    })

    # Tachometer value at max-in position (relative to center)
    t_max_in: Dict[WheelIndex, float] = field(default_factory=lambda: {
        WheelIndex.FL: 922.0,   # Wheel C
        WheelIndex.FR: 701.0,   # Wheel A
        WheelIndex.RL: 757.0,   # Wheel D
        WheelIndex.RR: 945.0,   # Wheel B
    })

    # Tachometer value at max-out position (relative to center)
    t_max_out: Dict[WheelIndex, float] = field(default_factory=lambda: {
        WheelIndex.FL: -2276.0,  # Wheel C
        WheelIndex.FR: -2382.0,  # Wheel A
        WheelIndex.RL: -2394.0,  # Wheel D
        WheelIndex.RR: -2354.0,  # Wheel B
    })

    # Steering angle at max-in position (degrees)
    deg_max_in: Dict[WheelIndex, float] = field(default_factory=lambda: {
        WheelIndex.FL: 24.0,  # Wheel C
        WheelIndex.FR: 28.0,  # Wheel A
        WheelIndex.RL: 21.0,  # Wheel D
        WheelIndex.RR: 24.0,  # Wheel B
    })

    # Steering angle at max-out position (degrees)
    deg_max_out: Dict[WheelIndex, float] = field(default_factory=lambda: {
        WheelIndex.FL: -57.0,  # Wheel C
        WheelIndex.FR: -61.0,  # Wheel A
        WheelIndex.RL: -57.0,  # Wheel D
        WheelIndex.RR: -58.0,  # Wheel B
    })

    # Nonlinearity shape parameter (0 = linear, >0 = more curve)
    k_nonlinear: float = 0.5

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

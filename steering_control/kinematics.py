"""Steering kinematics calculations for 4-wheel-steer vehicle."""

import numpy as np
from typing import Tuple, Dict
from .config import WheelIndex


def compute_curvature(s: float, k_max: float) -> float:
    """Compute curvature from steering input.

    Args:
        s: Steering input [-1..1]
        k_max: Maximum curvature (1/m)

    Returns:
        k: Curvature command (1/m)
    """
    return k_max * s


def compute_axle_angles(k: float, L: float, sigma: float) -> Tuple[float, float]:
    """Compute front and rear axle steering angles.

    Args:
        k: Curvature (1/m)
        L: Wheelbase (m)
        sigma: Rear-steer ratio [-1..1]

    Returns:
        (delta_f, delta_r): Front and rear axle angles (rad)
    """
    if sigma == 1.0:
        # Avoid division by zero for pure crab steer
        delta_f = 0.0
        delta_r = 0.0
    else:
        delta_f = (k * L) / (1 - sigma)
        delta_r = sigma * delta_f

    return delta_f, delta_r


def compute_ackermann_angles(
    k: float,
    L: float,
    W: float,
    sigma: float,
    delta_f: float,
    delta_r: float,
    eps: float = 0.001,
    huge_number: float = 1e9
) -> Dict[WheelIndex, float]:
    """Compute individual wheel steering angles using Ackermann geometry.

    Args:
        k: Curvature (1/m)
        L: Wheelbase (m)
        W: Track width (m)
        sigma: Rear-steer ratio
        delta_f: Front axle angle (rad)
        delta_r: Rear axle angle (rad)
        eps: Small-angle guard (rad)
        huge_number: Approximation for infinite radius

    Returns:
        Dictionary mapping WheelIndex to commanded steering angle (rad)
    """
    theta_cmd = {wheel: 0.0 for wheel in WheelIndex}

    # Straight line case
    if k == 0:
        return theta_cmd

    # Compute turning radius
    R = 1.0 / abs(k) if k != 0 else huge_number

    # Front wheels - Ackermann geometry
    if k > 0:  # Left turn - FL is inside, FR is outside
        theta_cmd[WheelIndex.FL] = np.arctan(L / (R - W/2))
        theta_cmd[WheelIndex.FR] = np.arctan(L / (R + W/2))
    else:  # Right turn - FR is inside, FL is outside
        theta_cmd[WheelIndex.FL] = -np.arctan(L / (R + W/2))
        theta_cmd[WheelIndex.FR] = -np.arctan(L / (R - W/2))

    # Rear wheels - scaled from front wheels
    if abs(delta_f) > eps:
        g = delta_r / delta_f
    else:
        g = sigma

    theta_cmd[WheelIndex.RL] = g * theta_cmd[WheelIndex.FL]
    theta_cmd[WheelIndex.RR] = g * theta_cmd[WheelIndex.FR]

    return theta_cmd


def compute_turning_factors(k: float, W: float) -> Dict[WheelIndex, float]:
    """Compute speed factors for each wheel during turning.

    Args:
        k: Curvature (1/m)
        W: Track width (m)

    Returns:
        Dictionary mapping WheelIndex to speed factor
    """
    if k == 0:
        # Straight line - all wheels same speed
        return {wheel: 1.0 for wheel in WheelIndex}

    # Turning - inner wheels slower, outer wheels faster
    R = 1.0 / abs(k)
    f = {
        WheelIndex.FL: (R - W/2) / R,
        WheelIndex.FR: (R + W/2) / R,
        WheelIndex.RL: (R - W/2) / R,
        WheelIndex.RR: (R + W/2) / R,
    }

    return f


def compute_torque_bias(k: float, W: float, b_max: float) -> Dict[WheelIndex, float]:
    """Compute torque bias factors for differential drive during turning.

    Args:
        k: Curvature (1/m)
        W: Track width (m)
        b_max: Maximum relative torque bias

    Returns:
        Dictionary mapping WheelIndex to torque bias multiplier
    """
    if k == 0:
        # Straight line - no bias
        return {wheel: 1.0 for wheel in WheelIndex}

    # Compute bias magnitude
    b = min(abs(k) * (W/2), b_max)

    # Apply bias based on turn direction
    if k > 0:  # Left turn - reduce torque on left wheels, increase on right
        return {
            WheelIndex.FL: 1.0 - b,
            WheelIndex.FR: 1.0 + b,
            WheelIndex.RL: 1.0 - b,
            WheelIndex.RR: 1.0 + b,
        }
    else:  # Right turn - reduce torque on right wheels, increase on left
        return {
            WheelIndex.FL: 1.0 + b,
            WheelIndex.FR: 1.0 - b,
            WheelIndex.RL: 1.0 + b,
            WheelIndex.RR: 1.0 - b,
        }

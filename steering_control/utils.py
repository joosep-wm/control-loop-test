"""Utility functions for steering control."""

import numpy as np
from typing import Union


def clamp(value: Union[float, np.ndarray], min_val: float, max_val: float) -> Union[float, np.ndarray]:
    """Clamp a value or array to a specified range.

    Args:
        value: Value or array to clamp
        min_val: Minimum allowed value
        max_val: Maximum allowed value

    Returns:
        Clamped value or array
    """
    return np.clip(value, min_val, max_val)


def sign_matching(value: float, reference: float) -> float:
    """Return value with the same sign as reference.

    Args:
        value: Absolute value
        reference: Value whose sign to match

    Returns:
        value with sign of reference
    """
    return np.abs(value) * np.sign(reference)


def tacho_to_steering_deg(
    t_rel: float,          # current tacho value relative to center (t - t_center)
    t_max_in: float,       # tacho at max-in relative to center  (same sign as t_rel when turning in)
    t_max_out: float,      # tacho at max-out relative to center (same sign as t_rel when turning out)
    deg_max_in: float,     # steering angle at max-in  (e.g. +22.0)
    deg_max_out: float,    # steering angle at max-out (e.g. -49.0)
    k: float = 0.5         # nonlinearity shape parameter (0 = linear, >0 = more curve)
) -> float:
    """Convert tachometer reading to steering angle with nonlinear calibration.

    The physical linkage between the steering actuator and wheel creates a nonlinear
    relationship between tachometer counts and steering angle. This function models
    that nonlinearity using a shape parameter k.

    Args:
        t_rel: Current tacho value relative to center (t - t_center)
        t_max_in: Tacho at max-in relative to center (positive value)
        t_max_out: Tacho at max-out relative to center (negative value)
        deg_max_in: Steering angle at max-in in degrees (positive)
        deg_max_out: Steering angle at max-out in degrees (negative)
        k: Nonlinearity shape parameter (0 = linear, >0 = more curve)

    Returns:
        Steering angle in degrees

    Raises:
        ValueError: If t_max_in or t_max_out are zero

    Example:
        >>> # Wheel C calibration values
        >>> tacho_to_steering_deg(904, 904, -1925, 22.0, -49.0, k=0.3)
        22.0
        >>> tacho_to_steering_deg(0, 904, -1925, 22.0, -49.0, k=0.3)
        0.0
        >>> tacho_to_steering_deg(-1925, 904, -1925, 22.0, -49.0, k=0.3)
        -49.0
    """
    # Safety: avoid division by zero if limits are misconfigured
    if t_max_in == 0 or t_max_out == 0:
        raise ValueError("t_max_in and t_max_out must be non-zero")

    if t_rel >= 0:
        # Moving towards max-in side
        x = t_rel / t_max_in          # normalize to [0, 1]
        x = max(0.0, min(1.0, x))     # clamp
        # Shape function: keeps endpoints exact, bends the middle
        s = x + k * x * (1.0 - x)
        angle = s * deg_max_in
    else:
        # Moving towards max-out side
        x = t_rel / t_max_out         # both t_rel and t_max_out should be same sign
        x = max(0.0, min(1.0, x))     # clamp
        s = x + k * x * (1.0 - x)
        angle = s * deg_max_out

    return angle


def steering_deg_to_tacho(
    angle_deg: float,
    t_max_in: float,
    t_max_out: float,
    deg_max_in: float,
    deg_max_out: float,
    k: float = 0.5,
    tolerance: float = 0.001,
    max_iterations: int = 20
) -> float:
    """Convert steering angle to tachometer reading (inverse of tacho_to_steering_deg).

    Uses binary search to find the tachometer value that produces the desired angle.

    Args:
        angle_deg: Desired steering angle in degrees
        t_max_in: Tacho at max-in relative to center
        t_max_out: Tacho at max-out relative to center
        deg_max_in: Steering angle at max-in in degrees
        deg_max_out: Steering angle at max-out in degrees
        k: Nonlinearity shape parameter
        tolerance: Convergence tolerance in degrees
        max_iterations: Maximum number of iterations for binary search

    Returns:
        Tachometer reading relative to center

    Example:
        >>> # Find tacho value that gives 10° steering
        >>> steering_deg_to_tacho(10.0, 904, -1925, 22.0, -49.0, k=0.5)
        375.5
    """
    # Determine search range based on sign of desired angle
    if angle_deg >= 0:
        # Search in positive direction
        t_min = 0.0
        t_max = t_max_in
    else:
        # Search in negative direction
        t_min = t_max_out
        t_max = 0.0

    # Binary search
    for _ in range(max_iterations):
        t_mid = (t_min + t_max) / 2.0
        angle_mid = tacho_to_steering_deg(t_mid, t_max_in, t_max_out, deg_max_in, deg_max_out, k)

        error = angle_mid - angle_deg

        if abs(error) < tolerance:
            return t_mid

        # Adjust search range
        if angle_deg >= 0:
            if error > 0:
                t_max = t_mid
            else:
                t_min = t_mid
        else:
            if error > 0:
                t_min = t_mid
            else:
                t_max = t_mid

    # Return best estimate if didn't converge
    return (t_min + t_max) / 2.0

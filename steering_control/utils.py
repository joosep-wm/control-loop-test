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

#!/usr/bin/env python3
"""Test script for nonlinear tacho-to-steering conversion.

Demonstrates the tacho_to_steering_deg function with Wheel C calibration values.
"""

from steering_control.utils import tacho_to_steering_deg


def main():
    """Test tacho_to_steering_deg with 10 sample points."""
    # Wheel C calibration values
    t_max_in = 904
    t_max_out = -1925
    deg_max_in = 22.0
    deg_max_out = -49.0
    k = 0.5

    print("=" * 80)
    print("Nonlinear Tacho-to-Steering Conversion Test")
    print("=" * 80)
    print(f"\nWheel C Calibration:")
    print(f"  Tacho max IN (relative):  {t_max_in:6d}")
    print(f"  Tacho center:             {0:6d}")
    print(f"  Tacho max OUT (relative): {t_max_out:6d}")
    print(f"  Max IN angle:             {deg_max_in:6.1f}°")
    print(f"  Max OUT angle:            {deg_max_out:6.1f}°")
    print(f"  Nonlinearity (k):         {k:6.2f}")
    print("\n" + "=" * 80)

    # Create 10 test points spanning from max-out to max-in
    test_points = [
        t_max_out,
        -1900,
        -1600,
        -1400,
        -1200,
        -1000,
        -800,
        -600,
        -400,
        -200,
        0,
        685,
        t_max_in,
        t_max_in * 1.2,               # Beyond max (should clamp)
    ]

    print(f"\n{'Test':<6} {'Tacho':<10} {'Position':<15} {'Steering Angle':<15} {'Tachos/Degree':<15}")
    print("-" * 100)

    for i, t_rel in enumerate(test_points, 1):
        angle = tacho_to_steering_deg(
            t_rel,
            t_max_in,
            t_max_out,
            deg_max_in,
            deg_max_out,
            k
        )

        # Calculate local sensitivity (tachos per degree)
        delta = 1.0  # Small step for numerical derivative
        angle_plus = tacho_to_steering_deg(
            t_rel + delta,
            t_max_in,
            t_max_out,
            deg_max_in,
            deg_max_out,
            k
        )
        deg_per_tacho = (angle_plus - angle) / delta

        if abs(deg_per_tacho) > 1e-6:
            tachos_per_deg = 1.0 / deg_per_tacho
            sensitivity = f"{tachos_per_deg:>7.1f}"
        else:
            sensitivity = "N/A"

        # Determine position description
        if t_rel == 0:
            position = "Center"
        elif t_rel > 0:
            pct = (t_rel / t_max_in) * 100
            position = f"{pct:.0f}% IN"
        else:
            pct = (t_rel / t_max_out) * 100
            position = f"{pct:.0f}% OUT"

        print(f"{i:<6} {t_rel:>9.0f} {position:<15} {angle:>+7.2f}° {sensitivity:>14}")


if __name__ == "__main__":
    main()

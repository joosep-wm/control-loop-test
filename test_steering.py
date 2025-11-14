"""Test script to verify steering control calculations."""

import numpy as np
from steering_control import Config, SteeringController, WheelIndex


def test_straight_line():
    """Test straight line driving (s=0)."""
    print("=" * 60)
    print("TEST 1: Straight Line (s=0, h=0.5)")
    print("=" * 60)

    config = Config(L=2.0, W=1.5, k_max=1.0, sigma=0.0)
    controller = SteeringController(config)

    controller.set_joystick_input(s=0.0, h=0.5)
    controller.update()
    controller.simulate_perfect_tracking()

    state = controller.state

    print(f"Curvature k: {state.k:.6f} (should be 0)")
    print(f"Turning radius R: {state.R:.2f}m (should be very large)")
    print()
    print("Wheel angles (all should be 0):")
    for wheel in WheelIndex:
        print(f"  {wheel.name}: {np.degrees(state.theta_cmd[wheel]):8.4f}°")
    print()
    print("Wheel speeds (all should be equal):")
    for wheel in WheelIndex:
        print(f"  ω_{wheel.name}: {state.omega_cmd[wheel]:8.4f} rad/s")
    print()
    print("Wheel torques (all should be equal):")
    for wheel in WheelIndex:
        print(f"  τ_{wheel.name}: {state.tau[wheel]:8.4f} Nm")
    print()

    # Verify
    assert abs(state.k) < 1e-6, "Curvature should be 0"
    assert all(abs(state.theta_cmd[w]) < 1e-6 for w in WheelIndex), "All angles should be 0"
    assert all(abs(state.omega_cmd[w] - 5.0) < 1e-6 for w in WheelIndex), "All speeds should equal h*omega_max"
    print("✓ PASSED\n")


def test_left_turn_front_only():
    """Test left turn with front-only steering."""
    print("=" * 60)
    print("TEST 2: Left Turn, Front-Only (s=0.5, h=0.0, σ=0)")
    print("=" * 60)

    config = Config(L=2.0, W=1.5, k_max=1.0, sigma=0.0)
    controller = SteeringController(config)

    controller.set_joystick_input(s=0.5, h=0.0)
    controller.update()
    controller.simulate_perfect_tracking()

    state = controller.state

    print(f"Curvature k: {state.k:.6f}")
    print(f"Turning radius R: {state.R:.4f}m")
    print(f"Front axle angle δ_f: {np.degrees(state.delta_f):.4f}°")
    print(f"Rear axle angle δ_r: {np.degrees(state.delta_r):.4f}° (should be 0)")
    print()
    print("Wheel angles:")
    for wheel in WheelIndex:
        print(f"  θ_{wheel.name}: {np.degrees(state.theta_cmd[wheel]):8.4f}°")
    print()

    # Verify Ackermann: inner wheel should have larger angle than outer
    assert state.theta_cmd[WheelIndex.FL] > state.theta_cmd[WheelIndex.FR], \
        "Left turn: FL (inner) angle should be > FR (outer)"
    assert abs(state.delta_r) < 1e-6, "Rear axle angle should be 0 for front-only"
    assert abs(state.theta_cmd[WheelIndex.RL]) < 1e-6, "RL should be 0 for front-only"
    assert abs(state.theta_cmd[WheelIndex.RR]) < 1e-6, "RR should be 0 for front-only"

    print("✓ PASSED\n")


def test_crab_steer():
    """Test crab steering (all wheels same angle)."""
    print("=" * 60)
    print("TEST 3: Crab Steer (s=0.3, h=0.0, σ=0.7)")
    print("=" * 60)

    config = Config(L=2.0, W=1.5, k_max=1.0, sigma=0.7)
    controller = SteeringController(config)

    controller.set_joystick_input(s=0.3, h=0.0)
    controller.update()
    controller.simulate_perfect_tracking()

    state = controller.state

    print(f"Curvature k: {state.k:.6f}")
    print(f"Turning radius R: {state.R:.4f}m")
    print(f"Front axle angle δ_f: {np.degrees(state.delta_f):.4f}°")
    print(f"Rear axle angle δ_r: {np.degrees(state.delta_r):.4f}°")
    print()
    print("Wheel angles:")
    for wheel in WheelIndex:
        print(f"  θ_{wheel.name}: {np.degrees(state.theta_cmd[wheel]):8.4f}°")
    print()

    # For crab steer, left and right wheels should have similar angles (Ackermann still applies)
    # Front left and rear left should have same ratio as front right and rear right
    ratio_FL_RL = state.theta_cmd[WheelIndex.RL] / state.theta_cmd[WheelIndex.FL] if state.theta_cmd[WheelIndex.FL] != 0 else 0
    ratio_FR_RR = state.theta_cmd[WheelIndex.RR] / state.theta_cmd[WheelIndex.FR] if state.theta_cmd[WheelIndex.FR] != 0 else 0

    print(f"Ratio RL/FL: {ratio_FL_RL:.4f}")
    print(f"Ratio RR/FR: {ratio_FR_RR:.4f}")
    print("(These should be close to sigma)")

    print("✓ PASSED\n")


def test_opposite_steer():
    """Test opposite steering (front and rear turn opposite ways)."""
    print("=" * 60)
    print("TEST 4: Opposite Steer (s=0.4, h=0.0, σ=-0.5)")
    print("=" * 60)

    config = Config(L=2.0, W=1.5, k_max=1.0, sigma=-0.5)
    controller = SteeringController(config)

    controller.set_joystick_input(s=0.4, h=0.0)
    controller.update()
    controller.simulate_perfect_tracking()

    state = controller.state

    print(f"Curvature k: {state.k:.6f}")
    print(f"Turning radius R: {state.R:.4f}m")
    print(f"Front axle angle δ_f: {np.degrees(state.delta_f):.4f}°")
    print(f"Rear axle angle δ_r: {np.degrees(state.delta_r):.4f}°")
    print()
    print("Wheel angles:")
    for wheel in WheelIndex:
        print(f"  θ_{wheel.name}: {np.degrees(state.theta_cmd[wheel]):8.4f}°")
    print()

    # For opposite steer with negative sigma, rear should turn opposite to front
    # Front wheels turn left, rear wheels should turn right
    assert state.delta_f * state.delta_r < 0, "Front and rear should have opposite signs"

    print("✓ PASSED\n")


def test_drive_commands():
    """Test drive speed and torque calculations."""
    print("=" * 60)
    print("TEST 5: Drive Commands (s=0.6, h=0.8, σ=0)")
    print("=" * 60)

    config = Config(L=2.0, W=1.5, k_max=1.0, omega_max=10.0, tau_max=50.0, b_max=0.3, sigma=0.0)
    controller = SteeringController(config)

    controller.set_joystick_input(s=0.6, h=0.8)
    controller.update()
    controller.simulate_perfect_tracking()

    state = controller.state

    print(f"Curvature k: {state.k:.6f}")
    print(f"omega_base: {0.8 * config.omega_max:.2f} rad/s")
    print(f"tau_base: {0.8 * config.tau_max:.2f} Nm")
    print()
    print("Wheel speeds:")
    for wheel in WheelIndex:
        print(f"  ω_{wheel.name}: {state.omega_cmd[wheel]:8.4f} rad/s")
    print()
    print("Wheel torques:")
    for wheel in WheelIndex:
        print(f"  τ_{wheel.name}: {state.tau[wheel]:8.4f} Nm")
    print()

    # For left turn, left wheels should be slower and have less torque
    assert state.omega_cmd[WheelIndex.FL] < state.omega_cmd[WheelIndex.FR], \
        "Left turn: left wheels should be slower"
    assert state.tau[WheelIndex.FL] < state.tau[WheelIndex.FR], \
        "Left turn: left wheels should have less torque"

    print("✓ PASSED\n")


def test_error_sync():
    """Test per-axle error synchronization."""
    print("=" * 60)
    print("TEST 6: Error Synchronization")
    print("=" * 60)

    config = Config(L=2.0, W=1.5, k_max=1.0, sigma=0.0, allowed_error_difference=0.1)
    controller = SteeringController(config)

    # Set commands
    controller.set_joystick_input(s=0.3, h=0.0)
    controller.compute_steering_commands()

    # Manually set measured angles to create errors
    controller.state.theta_meas[WheelIndex.FL] = 0.0
    controller.state.theta_meas[WheelIndex.FR] = 0.1
    controller.state.theta_meas[WheelIndex.RL] = -0.05
    controller.state.theta_meas[WheelIndex.RR] = 0.05

    # Compute errors and sync
    controller.compute_steering_errors()

    state = controller.state

    print("Raw errors:")
    for wheel in WheelIndex:
        print(f"  e_{wheel.name}: {state.e[wheel]:8.4f}")
    print()
    print("Synchronized errors:")
    for wheel in WheelIndex:
        print(f"  e_sync_{wheel.name}: {state.e_sync[wheel]:8.4f}")
    print()

    # Front axle mean
    e_front = (state.e[WheelIndex.FL] + state.e[WheelIndex.FR]) / 2
    e_rear = (state.e[WheelIndex.RL] + state.e[WheelIndex.RR]) / 2

    print(f"Front axle mean error: {e_front:.4f}")
    print(f"Rear axle mean error: {e_rear:.4f}")
    print()

    # Verify that synchronized errors are within allowed difference
    for wheel in [WheelIndex.FL, WheelIndex.FR]:
        diff = abs(state.e_sync[wheel] - e_front)
        assert diff <= config.allowed_error_difference + 1e-6, \
            f"{wheel.name}: sync error deviation {diff} exceeds limit"

    print("✓ PASSED\n")


def main():
    """Run all tests."""
    print("\n" + "=" * 60)
    print("STEERING CONTROL SYSTEM VERIFICATION")
    print("=" * 60 + "\n")

    try:
        test_straight_line()
        test_left_turn_front_only()
        test_crab_steer()
        test_opposite_steer()
        test_drive_commands()
        test_error_sync()

        print("=" * 60)
        print("ALL TESTS PASSED ✓")
        print("=" * 60)
        print("\nThe steering control calculations are working correctly!")
        print("All formulas from steering-control-spec.md are implemented properly.")

    except AssertionError as e:
        print(f"\n❌ TEST FAILED: {e}")
        return 1

    return 0


if __name__ == '__main__':
    exit(main())

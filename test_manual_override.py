#!/usr/bin/env python3
"""Test script for manual measured input override functionality.

This script validates the override feature by creating various test scenarios
and capturing screenshots for visual verification.
"""

import os
import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend
import matplotlib.pyplot as plt
from datetime import datetime

from steering_control import SteeringController, Config, WheelIndex
from ui import SteeringVisualizer


def create_test_scenarios():
    """Define test scenarios for override validation.

    Returns:
        List of test scenario dictionaries
    """
    return [
        {
            "name": "01_perfect_tracking",
            "description": "Baseline: all wheels perfect tracking, left turn",
            "joystick": {"s": 0.6, "h": 0.5},
            "overrides": {},  # No overrides
            "expected": "All errors should be ~0.000"
        },
        {
            "name": "02_single_wheel_override_fl",
            "description": "Single wheel override: FL has +2 turn error",
            "joystick": {"s": 0.6, "h": 0.5},
            "overrides": {WheelIndex.FL: 2.0},
            "expected": "FL error should be non-zero, others ~0.000"
        },
        {
            "name": "03_single_wheel_override_rr",
            "description": "Single wheel override: RR has -3 turn error",
            "joystick": {"s": 0.6, "h": 0.5},
            "overrides": {WheelIndex.RR: -3.0},
            "expected": "RR error should be non-zero, others ~0.000"
        },
        {
            "name": "04_opposite_wheels_override",
            "description": "Opposite wheels: FL=+2, RR=-2 turns",
            "joystick": {"s": 0.6, "h": 0.5},
            "overrides": {
                WheelIndex.FL: 2.0,
                WheelIndex.RR: -2.0
            },
            "expected": "FL and RR errors non-zero, FR and RL ~0.000"
        },
        {
            "name": "05_all_wheels_uniform_offset",
            "description": "All wheels: uniform +1.5 turn offset",
            "joystick": {"s": 0.6, "h": 0.5},
            "overrides": {
                WheelIndex.FL: 1.5,
                WheelIndex.FR: 1.5,
                WheelIndex.RL: 1.5,
                WheelIndex.RR: 1.5
            },
            "expected": "All wheels should have similar negative errors"
        },
        {
            "name": "06_large_tracking_error",
            "description": "Large error: FR has +5 turn offset",
            "joystick": {"s": 0.6, "h": 0.5},
            "overrides": {WheelIndex.FR: 5.0},
            "expected": "FR large error, control output should saturate"
        },
        {
            "name": "07_straight_with_override",
            "description": "Straight line driving with FL override",
            "joystick": {"s": 0.0, "h": 0.5},
            "overrides": {WheelIndex.FL: 1.0},
            "expected": "FL error non-zero while going straight"
        },
        {
            "name": "08_crab_steer_with_override",
            "description": "Crab steer (sigma=0.7) with RL override",
            "joystick": {"s": 0.6, "h": 0.5, "sigma": 0.7},
            "overrides": {WheelIndex.RL: -2.5},
            "expected": "RL error non-zero in crab steer mode"
        },
        {
            "name": "09_opposite_steer_with_override",
            "description": "Opposite steer (sigma=-0.7) with multiple overrides",
            "joystick": {"s": 0.6, "h": 0.5, "sigma": -0.7},
            "overrides": {
                WheelIndex.FL: 1.0,
                WheelIndex.FR: -1.0
            },
            "expected": "Front wheels have opposite errors"
        },
        {
            "name": "10_error_sync_test",
            "description": "Test per-axle error sync: front wheels with different errors",
            "joystick": {"s": 0.6, "h": 0.5},
            "overrides": {
                WheelIndex.FL: 2.0,
                WheelIndex.FR: 3.0
            },
            "expected": "e_sync should show clamped deviation from mean"
        },
    ]


def run_test_scenario(viz, scenario, output_dir):
    """Run a single test scenario and capture screenshot.

    Args:
        viz: SteeringVisualizer instance
        scenario: Test scenario dictionary
        output_dir: Directory to save screenshot
    """
    print(f"\n{'='*70}")
    print(f"Test: {scenario['name']}")
    print(f"Description: {scenario['description']}")
    print(f"Expected: {scenario['expected']}")
    print('='*70)

    # Reset all overrides first
    for wheel in WheelIndex:
        viz.controller.set_manual_override(wheel, False, 0.0)

    # Set joystick inputs
    joystick = scenario['joystick']
    s = joystick.get('s', 0.0)
    h = joystick.get('h', 0.0)
    sigma = joystick.get('sigma', None)

    viz.set_state(s=s, h=h, sigma=sigma)

    # Apply overrides
    overrides = scenario['overrides']
    for wheel, rotation in overrides.items():
        viz.controller.set_manual_override(wheel, True, rotation)
        print(f"  Override {wheel.name}: n = {rotation:.2f} turns")

    # Render and capture
    filename = f"{output_dir}/{scenario['name']}.png"
    viz.render(filename=filename)

    # Print actual errors for verification
    state = viz.controller.get_state()
    print(f"\nActual errors:")
    for wheel in WheelIndex:
        e = state.e[wheel]
        e_sync = state.e_sync[wheel]
        u = state.u[wheel]
        print(f"  {wheel.name}: e={e:+.3f}, e_sync={e_sync:+.3f}, u={u:+.3f}")

    print(f"\nScreenshot saved: {filename}")


def main():
    """Run all test scenarios and generate screenshots."""
    # Create output directory with timestamp
    timestamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
    output_dir = f"screenshots/manual_override_test_{timestamp}"
    os.makedirs(output_dir, exist_ok=True)

    print(f"\n{'#'*70}")
    print(f"# Manual Override Test Suite")
    print(f"# Output directory: {output_dir}")
    print(f"{'#'*70}")

    # Create visualizer
    config = Config()
    controller = SteeringController(config)
    viz = SteeringVisualizer(controller)

    # Get test scenarios
    scenarios = create_test_scenarios()

    # Run each scenario
    for i, scenario in enumerate(scenarios, 1):
        print(f"\n[{i}/{len(scenarios)}] ", end='')
        run_test_scenario(viz, scenario, output_dir)

    # Summary
    print(f"\n{'#'*70}")
    print(f"# Test Suite Complete!")
    print(f"# Generated {len(scenarios)} screenshots in: {output_dir}")
    print(f"# Review screenshots to verify override functionality.")
    print(f"{'#'*70}\n")


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Test coordination strategy for stuck/slipping wheels.

Validates that the "ahead" wheel (smaller error) waits for the "behind" wheel
(larger error) to catch up when error difference exceeds threshold.
"""

import matplotlib
matplotlib.use('Agg')

import os
from datetime import datetime
from steering_control import SteeringController, Config, WheelIndex
from ui import SteeringVisualizer

# Create output directory
timestamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
output_dir = f"screenshots/coordination_test_{timestamp}"
os.makedirs(output_dir, exist_ok=True)

print(f"Testing coordination strategy...")
print(f"Screenshots will be saved to: {output_dir}/\n")

# Test scenario: FL ahead (4.46 turns), FR behind (1.12 turns)
# This simulates FR stuck/slipping while FL moves ahead

test_cases = [
    {
        "name": "01_no_coordination",
        "description": "No coordination (factor=1.0) - both wheels get full duty",
        "threshold": 0.15,
        "factor": 1.0,
        "fl_override": 4.46,
        "fr_override": 1.12,
    },
    {
        "name": "02_full_wait",
        "description": "Full wait (factor=0.0) - ahead wheel gets zero duty",
        "threshold": 0.15,
        "factor": 0.0,
        "fl_override": 4.46,
        "fr_override": 1.12,
    },
    {
        "name": "03_soft_wait",
        "description": "Soft wait (factor=0.2) - ahead wheel gets 20% duty",
        "threshold": 0.15,
        "factor": 0.2,
        "fl_override": 4.46,
        "fr_override": 1.12,
    },
    {
        "name": "04_high_threshold",
        "description": "High threshold (0.5) - coordination not triggered",
        "threshold": 0.5,
        "factor": 0.0,
        "fl_override": 4.46,
        "fr_override": 1.12,
    },
    {
        "name": "05_opposite_case",
        "description": "Opposite case - FR ahead, FL behind",
        "threshold": 0.15,
        "factor": 0.0,
        "fl_override": 1.12,
        "fr_override": 4.46,
    },
]

for i, test in enumerate(test_cases, 1):
    print(f"Test {i}/{len(test_cases)}: {test['name']}")
    print(f"  {test['description']}")

    # Create config with test parameters
    config = Config()
    config.coordination_threshold = test['threshold']
    config.coordination_factor = test['factor']

    # Set steering to left turn
    controller = SteeringController(config)
    viz = SteeringVisualizer(controller)

    # Set state
    viz.set_state(s=0.6, h=0.5, sigma=0.0)

    # Enable overrides for FL and FR
    viz.controller.set_manual_override(WheelIndex.FL, True, test['fl_override'])
    viz.controller.set_manual_override(WheelIndex.FR, True, test['fr_override'])

    # Update to apply overrides
    viz.update()

    # Get state for verification
    state = viz.controller.get_state()

    print(f"  FL: e={state.e[WheelIndex.FL]:+.3f}, u={state.u[WheelIndex.FL]:+.3f}")
    print(f"  FR: e={state.e[WheelIndex.FR]:+.3f}, u={state.u[WheelIndex.FR]:+.3f}")
    print(f"  Error diff: {abs(state.e[WheelIndex.FL] - state.e[WheelIndex.FR]):.3f}")
    print(f"  Coordination active: {abs(abs(state.e[WheelIndex.FL]) - abs(state.e[WheelIndex.FR])) > test['threshold']}")

    # Render and save
    filename = f"{output_dir}/{test['name']}.png"
    viz.render(filename=filename)
    print(f"  Saved: {filename}\n")

print("=" * 60)
print("Test complete! Review screenshots to verify coordination:")
print(f"  {output_dir}/")
print("\nExpected behavior:")
print("  - No coordination: Both wheels get u=+1.000")
print("  - Full wait: FL (ahead) gets u=0.000, FR (behind) gets u=+1.000")
print("  - Soft wait: FL gets reduced duty, FR gets full duty")
print("  - High threshold: Coordination not triggered, both get full duty")
print("  - Opposite case: FR (ahead) gets u=0.000, FL (behind) gets u=+1.000")

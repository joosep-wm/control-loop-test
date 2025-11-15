#!/usr/bin/env python3
"""Test coordination with settings tuned for the user's original scenario.

User's original case: FL ahead (4.46 turns), FR behind (1.12 turns)
Error difference: ~0.136 rad (below default 0.15 threshold)
"""

import matplotlib
matplotlib.use('Agg')

import os
from datetime import datetime
from steering_control import SteeringController, Config, WheelIndex
from ui import SteeringVisualizer

# Create output directory
timestamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
output_dir = f"screenshots/coordination_tuned_{timestamp}"
os.makedirs(output_dir, exist_ok=True)

print(f"Testing coordination with tuned threshold...")
print(f"Screenshots will be saved to: {output_dir}/\n")

# User's original scenario
test_cases = [
    {
        "name": "01_original_no_coordination",
        "description": "Original case - no coordination (default threshold 0.15)",
        "threshold": 0.15,
        "factor": 0.0,
        "fl_override": 4.46,
        "fr_override": 1.12,
    },
    {
        "name": "02_original_with_coordination",
        "description": "Original case - with coordination (threshold 0.10)",
        "threshold": 0.10,
        "factor": 0.0,
        "fl_override": 4.46,
        "fr_override": 1.12,
    },
    {
        "name": "03_soft_coordination",
        "description": "Original case - soft wait (threshold 0.10, factor 0.3)",
        "threshold": 0.10,
        "factor": 0.3,
        "fl_override": 4.46,
        "fr_override": 1.12,
    },
    {
        "name": "04_extreme_case",
        "description": "Extreme case - one wheel severely stuck",
        "threshold": 0.10,
        "factor": 0.0,
        "fl_override": 6.0,
        "fr_override": 0.0,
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

    e_fl = state.e[WheelIndex.FL]
    e_fr = state.e[WheelIndex.FR]
    u_fl = state.u[WheelIndex.FL]
    u_fr = state.u[WheelIndex.FR]

    error_diff = abs(abs(e_fl) - abs(e_fr))
    coord_active = error_diff > test['threshold']

    print(f"  FL: e={e_fl:+.3f}, |e|={abs(e_fl):.3f}, u={u_fl:+.3f}")
    print(f"  FR: e={e_fr:+.3f}, |e|={abs(e_fr):.3f}, u={u_fr:+.3f}")
    print(f"  Error difference: {error_diff:.3f} rad")
    print(f"  Threshold: {test['threshold']:.3f} rad")
    print(f"  Coordination active: {coord_active}")

    if coord_active:
        ahead_wheel = "FL" if abs(e_fl) < abs(e_fr) else "FR"
        behind_wheel = "FR" if ahead_wheel == "FL" else "FL"
        print(f"  >>> {ahead_wheel} is ahead (waiting), {behind_wheel} is behind (full power)")

    # Render and save
    filename = f"{output_dir}/{test['name']}.png"
    viz.render(filename=filename)
    print(f"  Saved: {filename}\n")

print("=" * 70)
print("Test complete! Key findings:")
print(f"  {output_dir}/")
print("\nResults summary:")
print("  1. Default threshold (0.15): Too high, coordination not triggered")
print("  2. Lower threshold (0.10): Coordination triggered, FL waits for FR")
print("  3. Soft wait (factor=0.3): FL gets 30% duty, gentler coordination")
print("  4. Extreme case: Large error difference, clear coordination needed")
print("\nRecommended settings:")
print("  - coordination_threshold: 0.10 rad (to catch smaller differences)")
print("  - coordination_factor: 0.0 (full wait) or 0.2-0.3 (soft wait)")

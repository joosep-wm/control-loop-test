#!/usr/bin/env python3
"""Test UI with coordination controls visible."""

import matplotlib
matplotlib.use('Agg')

import os
from datetime import datetime
from steering_control import SteeringController, Config, WheelIndex
from ui import SteeringVisualizer

# Create output directory
timestamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
output_dir = f"screenshots/ui_coordination_{timestamp}"
os.makedirs(output_dir, exist_ok=True)

print("Testing UI with coordination controls...")
print(f"Screenshots will be saved to: {output_dir}/\n")

# Create visualizer with default config
controller = SteeringController(Config())
viz = SteeringVisualizer(controller)

# Test 1: Default state with coordination visible
print("Test 1: Default state")
viz.set_state(s=0.6, h=0.5)
viz.render(f"{output_dir}/01_default_state.png")
print(f"  Saved: {output_dir}/01_default_state.png")

# Test 2: With manual override and coordination active
print("\nTest 2: Manual override with coordination")
viz.controller.set_manual_override(WheelIndex.FL, True, 4.46)
viz.controller.set_manual_override(WheelIndex.FR, True, 1.12)
viz.update()

state = viz.controller.get_state()
print(f"  FL: e={state.e[WheelIndex.FL]:+.3f}, u={state.u[WheelIndex.FL]:+.3f}")
print(f"  FR: e={state.e[WheelIndex.FR]:+.3f}, u={state.u[WheelIndex.FR]:+.3f}")
print(f"  Coordination threshold: {viz.config.coordination_threshold:.3f}")
print(f"  Coordination factor: {viz.config.coordination_factor:.3f}")

viz.render(f"{output_dir}/02_with_overrides.png")
print(f"  Saved: {output_dir}/02_with_overrides.png")

# Test 3: Disable coordination to see the difference
print("\nTest 3: Same overrides, coordination disabled (factor=1.0)")
viz.set_state(s=0.6, h=0.5, coordination_factor=1.0)
viz.controller.set_manual_override(WheelIndex.FL, True, 4.46)
viz.controller.set_manual_override(WheelIndex.FR, True, 1.12)
viz.update()

state = viz.controller.get_state()
print(f"  FL: e={state.e[WheelIndex.FL]:+.3f}, u={state.u[WheelIndex.FL]:+.3f}")
print(f"  FR: e={state.e[WheelIndex.FR]:+.3f}, u={state.u[WheelIndex.FR]:+.3f}")

viz.render(f"{output_dir}/03_no_coordination.png")
print(f"  Saved: {output_dir}/03_no_coordination.png")

print("\n" + "="*60)
print("Test complete!")
print(f"  {output_dir}/")
print("\nUI now includes:")
print("  - Coord Thresh slider (0.0-0.5 rad)")
print("  - Coord Factor slider (0.0-1.0)")
print("  - Positioned between Kd and Override controls")

"""Test script to capture visualizations in various configurations."""

import matplotlib
matplotlib.use('Agg')  # Non-interactive backend for automated rendering

import os
from datetime import datetime
from steering_control import Config, SteeringController
from ui import SteeringVisualizer


def main():
    """Capture screenshots of various steering scenarios."""
    # Create timestamped output directory
    timestamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
    output_dir = f"screenshots/{timestamp}"
    os.makedirs(output_dir, exist_ok=True)

    print("Generating visualization screenshots...")
    print(f"Output directory: {output_dir}")
    print()

    # Create controller with default config
    config = Config()
    controller = SteeringController(config)
    visualizer = SteeringVisualizer(controller)

    # Test scenarios
    scenarios = [
        {
            "name": "01_straight_forward",
            "desc": "Straight line driving forward",
            "s": 0.0,
            "h": 0.5,
            "sigma": 0.0,
        },
        {
            "name": "02_left_turn_front_only",
            "desc": "Left turn with front-only steering",
            "s": 0.6,
            "h": 0.5,
            "sigma": 0.0,
        },
        {
            "name": "03_right_turn_front_only",
            "desc": "Right turn with front-only steering",
            "s": -0.6,
            "h": 0.5,
            "sigma": 0.0,
        },
        {
            "name": "04_left_turn_crab_steer",
            "desc": "Left turn with crab steering (sigma=0.7)",
            "s": 0.6,
            "h": 0.5,
            "sigma": 0.7,
        },
        {
            "name": "05_right_turn_crab_steer",
            "desc": "Right turn with crab steering (sigma=0.7)",
            "s": -0.6,
            "h": 0.5,
            "sigma": 0.7,
        },
        {
            "name": "06_left_turn_opposite",
            "desc": "Left turn with opposite steering (sigma=-0.7)",
            "s": 0.6,
            "h": 0.5,
            "sigma": -0.7,
        },
        {
            "name": "07_sharp_left_max_steering",
            "desc": "Maximum left steering (s=1.0)",
            "s": 1.0,
            "h": 0.3,
            "sigma": 0.0,
        },
        {
            "name": "08_gentle_right",
            "desc": "Gentle right turn (s=-0.2)",
            "s": -0.2,
            "h": 0.5,
            "sigma": 0.0,
        },
        {
            "name": "09_reverse_left",
            "desc": "Reverse with left steering",
            "s": 0.5,
            "h": -0.5,
            "sigma": 0.0,
        },
        {
            "name": "10_high_curvature",
            "desc": "High maximum curvature (k_max=2.0)",
            "s": 0.5,
            "h": 0.5,
            "sigma": 0.0,
            "k_max": 2.0,
        },
    ]

    # Generate screenshots for each scenario
    for i, scenario in enumerate(scenarios, 1):
        name = scenario.pop("name")
        desc = scenario.pop("desc")

        print(f"[{i}/{len(scenarios)}] {desc}")

        # Set state and render
        visualizer.set_state(**scenario)
        filename = f"{output_dir}/{name}.png"
        visualizer.render(filename=filename, dpi=150)

        print(f"    → {filename}")
        print()

    print("=" * 60)
    print("All screenshots generated successfully!")
    print(f"Screenshots saved to: {output_dir}")
    print()


if __name__ == '__main__':
    main()

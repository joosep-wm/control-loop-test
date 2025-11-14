"""Main entry point for 4-wheel steering control visualization."""

from steering_control import Config, SteeringController
from ui import SteeringVisualizer


def main():
    """Launch the interactive steering control visualization."""
    # Create configuration with default parameters
    config = Config()

    # Create controller
    controller = SteeringController(config)

    # Create and show visualizer
    print("Launching 4-Wheel Steering Control Visualization...")
    print("Use the sliders on the left to adjust parameters.")
    print("The vehicle view on the right updates in real-time.")
    print()
    print("Close the window to exit.")

    visualizer = SteeringVisualizer(controller)
    visualizer.show()


if __name__ == '__main__':
    main()

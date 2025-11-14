"""Interactive matplotlib-based visualizer for steering control system."""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch
from matplotlib.widgets import Slider, RadioButtons, TextBox
from typing import Optional
from steering_control import SteeringController, Config, WheelIndex


class SteeringVisualizer:
    """Interactive visualization of 4-wheel steering control system."""

    def __init__(self, controller: Optional[SteeringController] = None):
        """Initialize visualizer.

        Args:
            controller: SteeringController instance (creates default if None)
        """
        if controller is None:
            config = Config()
            controller = SteeringController(config)

        self.controller = controller
        self.config = controller.config

        # Create figure with two main areas: controls (left) and visualization (right)
        self.fig = plt.figure(figsize=(16, 10))
        self.fig.suptitle('4-Wheel Steering Control Visualization', fontsize=16, fontweight='bold')

        # Main visualization axes (right side, larger)
        self.ax_main = plt.axes([0.45, 0.15, 0.50, 0.75])
        self.ax_main.set_aspect('equal')
        self.ax_main.grid(True, alpha=0.3)
        self.ax_main.set_title('Vehicle Top View')

        # Create control widgets (left side)
        self._create_widgets()

        # Initialize visualization elements
        self._init_visualization()

        # Initial update
        self.update()

    def _create_widgets(self):
        """Create all interactive control widgets."""
        # Joystick inputs
        ax_steering = plt.axes([0.08, 0.85, 0.25, 0.03])
        ax_throttle = plt.axes([0.08, 0.80, 0.25, 0.03])

        self.slider_s = Slider(ax_steering, 'Steering (s)', -1.0, 1.0, valinit=0.0)
        self.slider_h = Slider(ax_throttle, 'Throttle (h)', -1.0, 1.0, valinit=0.0)

        # Geometry parameters
        ax_L = plt.axes([0.08, 0.72, 0.25, 0.03])
        ax_W = plt.axes([0.08, 0.67, 0.25, 0.03])

        self.slider_L = Slider(ax_L, 'Wheelbase (L)', 0.5, 3.0, valinit=self.config.L)
        self.slider_W = Slider(ax_W, 'Track Width (W)', 0.5, 2.0, valinit=self.config.W)

        # Steering parameters
        ax_kmax = plt.axes([0.08, 0.59, 0.25, 0.03])
        ax_sigma = plt.axes([0.08, 0.54, 0.25, 0.03])

        self.slider_kmax = Slider(ax_kmax, 'k_max', 0.1, 5.0, valinit=self.config.k_max)
        self.slider_sigma = Slider(ax_sigma, 'sigma', -1.0, 1.0, valinit=self.config.sigma)

        # Control gains
        ax_kp = plt.axes([0.08, 0.46, 0.25, 0.03])
        ax_kd = plt.axes([0.08, 0.41, 0.25, 0.03])

        self.slider_kp = Slider(ax_kp, 'Kp', 0.0, 10.0, valinit=self.config.Kp)
        self.slider_kd = Slider(ax_kd, 'Kd', 0.0, 10.0, valinit=self.config.Kd)

        # Steering mode presets
        ax_mode = plt.axes([0.08, 0.25, 0.25, 0.12])
        self.radio_mode = RadioButtons(
            ax_mode,
            ('Front Only (σ=0)', 'Crab Steer (σ=0.7)', 'Opposite (σ=-0.7)', 'Custom'),
            active=0
        )

        # Connect callbacks
        self.slider_s.on_changed(self._on_slider_change)
        self.slider_h.on_changed(self._on_slider_change)
        self.slider_L.on_changed(self._on_slider_change)
        self.slider_W.on_changed(self._on_slider_change)
        self.slider_kmax.on_changed(self._on_slider_change)
        self.slider_sigma.on_changed(self._on_slider_change)
        self.slider_kp.on_changed(self._on_slider_change)
        self.slider_kd.on_changed(self._on_slider_change)
        self.radio_mode.on_clicked(self._on_mode_change)

        # Info text area
        self.ax_info = plt.axes([0.08, 0.05, 0.25, 0.15])
        self.ax_info.axis('off')

    def _init_visualization(self):
        """Initialize visualization elements."""
        # Vehicle chassis
        self.chassis_patch = None

        # Wheels (will be updated)
        self.wheel_patches = {}
        self.wheel_cmd_lines = {}  # Commanded angle indicators
        self.wheel_meas_lines = {}  # Measured angle indicators

        # Turning radius visualization
        self.radius_circle = None
        self.center_marker = None

        # Error text annotations
        self.error_texts = {}

    def _on_slider_change(self, val):
        """Handle slider value changes."""
        # Update config
        self.config.L = self.slider_L.val
        self.config.W = self.slider_W.val
        self.config.k_max = self.slider_kmax.val
        self.config.sigma = self.slider_sigma.val
        self.config.Kp = self.slider_kp.val
        self.config.Kd = self.slider_kd.val

        # Update joystick inputs
        self.controller.set_joystick_input(self.slider_s.val, self.slider_h.val)

        # Update visualization
        self.update()

    def _on_mode_change(self, label):
        """Handle steering mode radio button changes."""
        if 'Front Only' in label:
            self.slider_sigma.set_val(0.0)
        elif 'Crab' in label:
            self.slider_sigma.set_val(0.7)
        elif 'Opposite' in label:
            self.slider_sigma.set_val(-0.7)
        # 'Custom' does nothing - user controls sigma directly

    def update(self):
        """Update controller and redraw visualization."""
        # Run control cycle
        self.controller.update()
        self.controller.simulate_perfect_tracking()  # For static visualization

        # Clear and redraw
        self.ax_main.clear()
        self.ax_main.set_aspect('equal')
        self.ax_main.grid(True, alpha=0.3)
        self.ax_main.set_title('Vehicle Top View')

        # Draw vehicle
        self._draw_vehicle()

        # Draw turning radius
        self._draw_turning_radius()

        # Draw info
        self._draw_info()

        # Adjust view limits
        margin = max(self.config.L, self.config.W) * 1.5
        self.ax_main.set_xlim(-margin, margin)
        self.ax_main.set_ylim(-margin, margin)
        self.ax_main.set_xlabel('Left ← → Right (m)', fontsize=10)
        self.ax_main.set_ylabel('Rear ← → Front (m)', fontsize=10)

        plt.draw()

    def _draw_vehicle(self):
        """Draw vehicle chassis and wheels."""
        L = self.config.L
        W = self.config.W
        state = self.controller.state

        # Draw chassis as rectangle centered at origin
        # x-axis: left/right, y-axis: rear/front
        chassis = Rectangle(
            (-W/2, -L/2), W, L,
            fill=False, edgecolor='black', linewidth=2
        )
        self.ax_main.add_patch(chassis)

        # Wheel positions (x: left/right, y: rear/front)
        wheel_positions = {
            WheelIndex.FL: (-W/2, L/2),   # Left (negative x), Front (positive y)
            WheelIndex.FR: (W/2, L/2),    # Right (positive x), Front (positive y)
            WheelIndex.RL: (-W/2, -L/2),  # Left (negative x), Rear (negative y)
            WheelIndex.RR: (W/2, -L/2),   # Right (positive x), Rear (negative y)
        }

        # Wheel size for visualization
        wheel_length = 0.15
        wheel_width = 0.08

        # Draw each wheel
        for wheel, (x, y) in wheel_positions.items():
            theta_cmd = state.theta_cmd[wheel]
            theta_meas = state.theta_meas[wheel]

            # Draw wheel rectangle at commanded angle (blue)
            # In our coordinate system: theta=0 means pointing forward (+y)
            # Wheel rectangle: length along steering direction, width perpendicular

            # Wheel corners in local frame (length along y-axis initially)
            corners = np.array([
                [-wheel_width/2, -wheel_length/2],
                [wheel_width/2, -wheel_length/2],
                [wheel_width/2, wheel_length/2],
                [-wheel_width/2, wheel_length/2],
            ])

            # Rotation matrix for our coordinate system
            # Direction vector: (-sin(θ), cos(θ))
            # Perpendicular: (-cos(θ), -sin(θ))
            rot_matrix = np.array([
                [-np.sin(theta_cmd), -np.cos(theta_cmd)],
                [np.cos(theta_cmd), -np.sin(theta_cmd)]
            ])
            corners_rotated = corners @ rot_matrix.T + np.array([x, y])

            wheel_poly = plt.Polygon(
                corners_rotated,
                fill=True, facecolor='lightblue', edgecolor='blue', linewidth=1.5
            )
            self.ax_main.add_patch(wheel_poly)

            # Draw commanded angle line (blue arrow)
            # In our coordinate system: x is left/right, y is rear/front
            # theta = 0 points forward (+y), positive theta is left turn (toward -x)
            arrow_length = 0.25
            dx_cmd = -arrow_length * np.sin(theta_cmd)  # Negative because left is -x
            dy_cmd = arrow_length * np.cos(theta_cmd)
            self.ax_main.arrow(
                x, y, dx_cmd, dy_cmd,
                head_width=0.05, head_length=0.05,
                fc='blue', ec='blue', linewidth=1.5, alpha=0.7
            )

            # Wheel label
            wheel_name = wheel.name
            self.ax_main.text(
                x, y - 0.35, wheel_name,
                ha='center', va='top', fontsize=9, fontweight='bold'
            )

            # Error display
            error = state.e[wheel]
            error_sync = state.e_sync[wheel]
            self.ax_main.text(
                x, y - 0.50,
                f'e={error:.3f}\ne_s={error_sync:.3f}',
                ha='center', va='top', fontsize=7,
                bbox=dict(boxstyle='round,pad=0.3', facecolor='yellow', alpha=0.5)
            )

        # Draw front indicator
        self.ax_main.text(0, L/2 + 0.4, '▲ FRONT', ha='center', fontsize=12, fontweight='bold')

    def _draw_turning_radius(self):
        """Draw turning radius circle and center of rotation."""
        state = self.controller.state

        if abs(state.k) < 1e-6:
            # Straight line - no turning circle
            return

        R = state.R
        k = state.k

        # Center of rotation is perpendicular to vehicle center
        # With x: left/right, y: front/rear
        # For left turn (k > 0), center is to the left (negative x)
        # For right turn (k < 0), center is to the right (positive x)
        cx = -R if k > 0 else R
        cy = 0

        # Draw circle
        circle = Circle(
            (cx, cy), R,
            fill=False, edgecolor='red', linestyle='--', linewidth=1.5, alpha=0.5
        )
        self.ax_main.add_patch(circle)

        # Mark center of rotation
        self.ax_main.plot(cx, cy, 'rx', markersize=10, markeredgewidth=2)
        self.ax_main.text(
            cx + 0.2, cy + 0.2,
            f'R={R:.2f}m',
            fontsize=9, color='red'
        )

    def _draw_info(self):
        """Draw information panel with control outputs."""
        state = self.controller.state

        # Clear info area
        self.ax_info.clear()
        self.ax_info.axis('off')

        # Build info text
        info_lines = [
            '═══ CONTROL STATE ═══',
            f'Curvature k: {state.k:.4f} (1/m)',
            f'Turn Radius R: {state.R:.2f} m',
            f'δ_front: {np.degrees(state.delta_f):.2f}°',
            f'δ_rear: {np.degrees(state.delta_r):.2f}°',
            '',
            '═══ WHEEL ANGLES (deg) ═══',
            f'FL cmd: {np.degrees(state.theta_cmd[WheelIndex.FL]):6.2f}°',
            f'FR cmd: {np.degrees(state.theta_cmd[WheelIndex.FR]):6.2f}°',
            f'RL cmd: {np.degrees(state.theta_cmd[WheelIndex.RL]):6.2f}°',
            f'RR cmd: {np.degrees(state.theta_cmd[WheelIndex.RR]):6.2f}°',
            '',
            '═══ DRIVE COMMANDS ═══',
            f'ω_FL: {state.omega_cmd[WheelIndex.FL]:6.2f} rad/s',
            f'ω_FR: {state.omega_cmd[WheelIndex.FR]:6.2f} rad/s',
            f'τ_FL: {state.tau[WheelIndex.FL]:6.2f} Nm',
            f'τ_FR: {state.tau[WheelIndex.FR]:6.2f} Nm',
        ]

        info_text = '\n'.join(info_lines)
        self.ax_info.text(
            0.05, 0.95, info_text,
            transform=self.ax_info.transAxes,
            fontfamily='monospace',
            fontsize=8,
            verticalalignment='top',
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8)
        )

    def save_screenshot(self, filename: str = "visualization.png", dpi: int = 150):
        """Save current visualization to a file.

        Args:
            filename: Output filename (supports .png, .jpg, .pdf, etc.)
            dpi: Resolution in dots per inch
        """
        self.fig.savefig(filename, dpi=dpi, bbox_inches='tight')
        print(f"Screenshot saved to: {filename}")

    def set_state(self, s: float = 0.0, h: float = 0.0,
                  sigma: Optional[float] = None,
                  L: Optional[float] = None,
                  W: Optional[float] = None,
                  k_max: Optional[float] = None,
                  Kp: Optional[float] = None,
                  Kd: Optional[float] = None):
        """Set controller state programmatically without GUI interaction.

        Args:
            s: Steering input [-1..1]
            h: Throttle input [-1..1]
            sigma: Rear-steer ratio (None = keep current)
            L: Wheelbase (None = keep current)
            W: Track width (None = keep current)
            k_max: Maximum curvature (None = keep current)
            Kp: Proportional gain (None = keep current)
            Kd: Derivative gain (None = keep current)
        """
        # Update config parameters if provided
        if sigma is not None:
            self.config.sigma = sigma
            if hasattr(self, 'slider_sigma'):
                self.slider_sigma.set_val(sigma)
        if L is not None:
            self.config.L = L
            if hasattr(self, 'slider_L'):
                self.slider_L.set_val(L)
        if W is not None:
            self.config.W = W
            if hasattr(self, 'slider_W'):
                self.slider_W.set_val(W)
        if k_max is not None:
            self.config.k_max = k_max
            if hasattr(self, 'slider_kmax'):
                self.slider_kmax.set_val(k_max)
        if Kp is not None:
            self.config.Kp = Kp
            if hasattr(self, 'slider_kp'):
                self.slider_kp.set_val(Kp)
        if Kd is not None:
            self.config.Kd = Kd
            if hasattr(self, 'slider_kd'):
                self.slider_kd.set_val(Kd)

        # Update joystick inputs
        self.controller.set_joystick_input(s, h)
        if hasattr(self, 'slider_s'):
            self.slider_s.set_val(s)
        if hasattr(self, 'slider_h'):
            self.slider_h.set_val(h)

        # Update visualization
        self.update()

    def render(self, filename: Optional[str] = None, dpi: int = 150):
        """Render current state and optionally save to file.

        This is useful for non-interactive rendering where you want to
        set state programmatically and capture screenshots without showing the GUI.

        Args:
            filename: If provided, save screenshot to this file
            dpi: Resolution for saved image
        """
        self.update()
        if filename:
            self.save_screenshot(filename, dpi)

    def show(self):
        """Display the interactive visualization."""
        plt.show()


def main():
    """Entry point for running visualizer standalone."""
    config = Config()
    controller = SteeringController(config)
    visualizer = SteeringVisualizer(controller)
    visualizer.show()


if __name__ == '__main__':
    main()

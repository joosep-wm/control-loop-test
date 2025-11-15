"""Main steering controller for 4-wheel-steer vehicle."""

import numpy as np
from typing import Dict, Tuple
from dataclasses import dataclass
from .config import Config, WheelIndex
from .kinematics import (
    compute_curvature,
    compute_axle_angles,
    compute_ackermann_angles,
    compute_turning_factors,
    compute_torque_bias,
)
from .utils import clamp, tacho_to_steering_deg, steering_deg_to_tacho


@dataclass
class ControlState:
    """Complete state snapshot for visualization."""
    # Joystick inputs
    s: float = 0.0  # Steering [-1..1]
    h: float = 0.0  # Throttle [-1..1]

    # Curvature and axle angles
    k: float = 0.0  # Curvature (1/m)
    delta_f: float = 0.0  # Front axle angle (rad)
    delta_r: float = 0.0  # Rear axle angle (rad)

    # Per-wheel commanded angles
    theta_cmd: Dict[WheelIndex, float] = None

    # Per-wheel measured angles and velocities
    theta_meas: Dict[WheelIndex, float] = None
    theta_dot_meas: Dict[WheelIndex, float] = None
    n: Dict[WheelIndex, float] = None  # Measured rotations (turns)

    # Per-wheel errors
    e: Dict[WheelIndex, float] = None  # Raw errors
    e_sync: Dict[WheelIndex, float] = None  # Synchronized errors
    delta_e: Dict[WheelIndex, float] = None  # Error deviation from axle mean

    # Control outputs
    u: Dict[WheelIndex, float] = None  # Duty cycles [-1..1]

    # Drive commands
    omega_cmd: Dict[WheelIndex, float] = None  # Wheel speeds (rad/s)
    tau: Dict[WheelIndex, float] = None  # Wheel torques (Nm)

    # Turning radius (for visualization)
    R: float = 1e9  # Turning radius (m)

    def __post_init__(self):
        """Initialize dictionaries if None."""
        if self.theta_cmd is None:
            self.theta_cmd = {w: 0.0 for w in WheelIndex}
        if self.theta_meas is None:
            self.theta_meas = {w: 0.0 for w in WheelIndex}
        if self.theta_dot_meas is None:
            self.theta_dot_meas = {w: 0.0 for w in WheelIndex}
        if self.n is None:
            self.n = {w: 0.0 for w in WheelIndex}
        if self.e is None:
            self.e = {w: 0.0 for w in WheelIndex}
        if self.e_sync is None:
            self.e_sync = {w: 0.0 for w in WheelIndex}
        if self.delta_e is None:
            self.delta_e = {w: 0.0 for w in WheelIndex}
        if self.u is None:
            self.u = {w: 0.0 for w in WheelIndex}
        if self.omega_cmd is None:
            self.omega_cmd = {w: 0.0 for w in WheelIndex}
        if self.tau is None:
            self.tau = {w: 0.0 for w in WheelIndex}


class SteeringController:
    """Main steering controller for 4-wheel-steer UGV.

    Implements the complete control loop as specified in steering-control-spec.md.
    """

    def __init__(self, config: Config):
        """Initialize controller with configuration.

        Args:
            config: System configuration parameters
        """
        self.config = config
        self.state = ControlState()

        # Measured steering rod rotations (simulated for visualization)
        self.n = {wheel: 0.0 for wheel in WheelIndex}

        # Manual override state for visualization/testing
        self.manual_override_enabled = {wheel: False for wheel in WheelIndex}
        self.manual_override_rotations = {wheel: 0.0 for wheel in WheelIndex}

    def set_joystick_input(self, s: float, h: float):
        """Set joystick inputs.

        Args:
            s: Steering input [-1..1]
            h: Throttle input [-1..1]
        """
        self.state.s = clamp(s, -1.0, 1.0)
        self.state.h = clamp(h, -1.0, 1.0)

    def set_measured_rotations(self, n: Dict[WheelIndex, float]):
        """Update measured steering rod rotations.

        Args:
            n: Dictionary of rod rotations for each wheel
        """
        self.n = n.copy()

    def compute_steering_commands(self):
        """Compute commanded steering angles for all wheels.

        Implements Section 4 of the spec: Steering Angle Computation.
        """
        # Step 1: Curvature
        self.state.k = compute_curvature(self.state.s, self.config.k_max)

        # Step 2: Axle angles
        self.state.delta_f, self.state.delta_r = compute_axle_angles(
            self.state.k, self.config.L, self.config.sigma
        )

        # Step 3: Individual wheel angles (Ackermann)
        self.state.theta_cmd = compute_ackermann_angles(
            self.state.k,
            self.config.L,
            self.config.W,
            self.config.sigma,
            self.state.delta_f,
            self.state.delta_r,
            self.config.eps,
            self.config.huge_number,
        )

        # Compute turning radius for visualization
        if self.state.k != 0:
            self.state.R = 1.0 / abs(self.state.k)
        else:
            self.state.R = self.config.huge_number

    def update_measured_angles(self):
        """Update measured steering angles from rod rotations.

        Implements Section 5 of the spec: Steering Feedback.
        Uses nonlinear calibration to convert tachometer readings to angles.
        """
        for wheel in WheelIndex:
            # Convert tachometer reading to steering angle using nonlinear calibration
            t_rel = self.n[wheel] - self.config.t_center[wheel]
            angle_deg = tacho_to_steering_deg(
                t_rel,
                self.config.t_max_in[wheel],
                self.config.t_max_out[wheel],
                self.config.deg_max_in[wheel],
                self.config.deg_max_out[wheel],
                self.config.k_nonlinear
            )
            # Convert degrees to radians
            self.state.theta_meas[wheel] = np.deg2rad(angle_deg)
            self.state.n[wheel] = self.n[wheel]  # Copy to state for visualization

    def compute_steering_errors(self):
        """Compute steering errors and apply per-axle synchronization.

        Implements Section 6 of the spec: Per-Axle Error Sync.
        """
        # Step 1: Raw errors
        for wheel in WheelIndex:
            self.state.e[wheel] = self.state.theta_cmd[wheel] - self.state.theta_meas[wheel]

        # Step 2: Per-axle mean errors
        e_front = (self.state.e[WheelIndex.FL] + self.state.e[WheelIndex.FR]) / 2
        e_rear = (self.state.e[WheelIndex.RL] + self.state.e[WheelIndex.RR]) / 2

        # Step 3: Clamped deviations and synchronized errors
        d_wheel = self.config.allowed_error_difference

        # Front axle
        for wheel in [WheelIndex.FL, WheelIndex.FR]:
            delta_e = self.state.e[wheel] - e_front
            delta_e_lim = clamp(delta_e, -d_wheel, d_wheel)
            self.state.delta_e[wheel] = delta_e  # Store unclamped deviation
            self.state.e_sync[wheel] = e_front + delta_e_lim

        # Rear axle
        for wheel in [WheelIndex.RL, WheelIndex.RR]:
            delta_e = self.state.e[wheel] - e_rear
            delta_e_lim = clamp(delta_e, -d_wheel, d_wheel)
            self.state.delta_e[wheel] = delta_e  # Store unclamped deviation
            self.state.e_sync[wheel] = e_rear + delta_e_lim

    def compute_control_outputs(self):
        """Compute steering control outputs (duty cycles).

        Implements Section 7 of the spec: Steering Control Law with coordination.

        Coordination logic: When wheels on the same axle have significantly different
        errors (one stuck/slipping), the "ahead" wheel (smaller error) waits for the
        "behind" wheel (larger error) to catch up.
        """
        # Step 1: Compute base PD control for all wheels
        for wheel in WheelIndex:
            # PD control: u = Kp * e_sync - Kd * theta_dot_meas
            self.state.u[wheel] = (
                self.config.Kp * self.state.e_sync[wheel]
                - self.config.Kd * self.state.theta_dot_meas[wheel]
            )

        # Step 2: Apply per-axle coordination
        threshold = self.config.coordination_threshold
        coord_factor = self.config.coordination_factor

        # Front axle coordination
        e_fl = abs(self.state.e[WheelIndex.FL])
        e_fr = abs(self.state.e[WheelIndex.FR])
        if abs(e_fl - e_fr) > threshold:
            if e_fl < e_fr:  # FL is ahead, FR is behind
                self.state.u[WheelIndex.FL] *= coord_factor
            else:  # FR is ahead, FL is behind
                self.state.u[WheelIndex.FR] *= coord_factor

        # Rear axle coordination
        e_rl = abs(self.state.e[WheelIndex.RL])
        e_rr = abs(self.state.e[WheelIndex.RR])
        if abs(e_rl - e_rr) > threshold:
            if e_rl < e_rr:  # RL is ahead, RR is behind
                self.state.u[WheelIndex.RL] *= coord_factor
            else:  # RR is ahead, RL is behind
                self.state.u[WheelIndex.RR] *= coord_factor

        # Step 3: Clamp all duties to valid range
        for wheel in WheelIndex:
            self.state.u[wheel] = clamp(self.state.u[wheel], -1.0, 1.0)

    def compute_drive_commands(self):
        """Compute drive speed and torque commands.

        Implements Section 8 of the spec: Drive Speed and Torque.
        """
        # Base values from throttle
        omega_base = self.state.h * self.config.omega_max
        tau_base = self.state.h * self.config.tau_max

        # Turning factors for speed
        f = compute_turning_factors(self.state.k, self.config.W)

        # Torque bias factors
        tau_factors = compute_torque_bias(self.state.k, self.config.W, self.config.b_max)

        # Apply to each wheel
        for wheel in WheelIndex:
            self.state.omega_cmd[wheel] = omega_base * f[wheel]
            self.state.tau[wheel] = tau_base * tau_factors[wheel]

    def update(self):
        """Execute complete control cycle.

        Implements Section 10 of the spec: Control Cycle Summary.
        """
        # Steps 1-5: Compute steering commands
        self.compute_steering_commands()

        # Step 6: Update measured angles from rod rotations
        self.update_measured_angles()

        # Steps 7-8: Compute errors and synchronization
        self.compute_steering_errors()

        # Step 9: Compute control outputs
        self.compute_control_outputs()

        # Steps 10-12: Compute drive commands
        self.compute_drive_commands()

    def get_state(self) -> ControlState:
        """Get complete state snapshot for visualization.

        Returns:
            Current control state
        """
        return self.state

    def set_manual_override(self, wheel: WheelIndex, enabled: bool, rotation: float = 0.0):
        """Set manual override for a wheel's measured rotation.

        Used for visualization/testing to simulate tracking errors.

        Args:
            wheel: Which wheel to override
            enabled: Whether manual override is active for this wheel
            rotation: The manual rotation value to use (in tachometer turns)
        """
        self.manual_override_enabled[wheel] = enabled
        if enabled:
            self.manual_override_rotations[wheel] = rotation

    def apply_measurement_simulation(self):
        """Apply measurement simulation with optional per-wheel manual overrides.

        For each wheel:
        - If manual override is enabled: use the manual rotation value
        - Otherwise: simulate perfect tracking (measured = commanded)

        This is useful for visualization and testing tracking errors.
        """
        for wheel in WheelIndex:
            if self.manual_override_enabled[wheel]:
                # Use manual override value
                self.n[wheel] = self.manual_override_rotations[wheel]
            else:
                # Compute perfect tracking rotation using inverse nonlinear calibration
                angle_deg = np.rad2deg(self.state.theta_cmd[wheel])
                t_rel = steering_deg_to_tacho(
                    angle_deg,
                    self.config.t_max_in[wheel],
                    self.config.t_max_out[wheel],
                    self.config.deg_max_in[wheel],
                    self.config.deg_max_out[wheel],
                    self.config.k_nonlinear
                )
                self.n[wheel] = t_rel + self.config.t_center[wheel]

        # Update measured angles from all rotation values
        self.update_measured_angles()

        # Set velocities to zero (static visualization)
        for wheel in WheelIndex:
            self.state.theta_dot_meas[wheel] = 0.0

    def simulate_perfect_tracking(self):
        """For visualization: simulate perfect steering tracking.

        Sets measured angles equal to commanded angles (ideal case).
        This is useful for static visualization without real hardware.
        """
        for wheel in WheelIndex:
            # Compute what rod rotation would give us the commanded angle
            # using inverse nonlinear calibration
            angle_deg = np.rad2deg(self.state.theta_cmd[wheel])
            t_rel = steering_deg_to_tacho(
                angle_deg,
                self.config.t_max_in[wheel],
                self.config.t_max_out[wheel],
                self.config.deg_max_in[wheel],
                self.config.deg_max_out[wheel],
                self.config.k_nonlinear
            )
            self.n[wheel] = t_rel + self.config.t_center[wheel]

        # Update measured angles
        self.update_measured_angles()

        # Set velocities to zero (static visualization)
        for wheel in WheelIndex:
            self.state.theta_dot_meas[wheel] = 0.0

# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a 4-wheel-steer UGV (Unmanned Ground Vehicle) control system implementing independent steering and drive control for each wheel. The system is designed as a reusable Python module with an optional interactive visualization for testing and development.

## Development Commands

### Environment Setup
```bash
# Install dependencies (uses uv for fast dependency management)
uv sync

# Activate virtual environment (if needed)
source .venv/bin/activate
```

### Running
```bash
# Run interactive visualization
uv run python main.py

# Run tests
uv run python test_steering.py
```

### Testing
The test suite (`test_steering.py`) verifies all control calculations:
- Straight line driving
- Left/right turns with Ackermann geometry
- Crab steering (sigma > 0.3)
- Opposite steering (sigma < -0.3)
- Drive commands (speed and torque)
- Error synchronization

Always run tests after modifying control logic in `steering_control/` module.

### Visual Testing (for AI Agents)

The visualizer supports programmatic rendering for AI-driven development, allowing Claude Code to verify implementations visually.

**Quick Start:**
```python
# Use non-interactive backend
import matplotlib
matplotlib.use('Agg')

from steering_control import Config, SteeringController
from ui import SteeringVisualizer

# Create visualizer
controller = SteeringController(Config())
viz = SteeringVisualizer(controller)

# Set state and capture screenshot
viz.set_state(s=0.6, h=0.5, sigma=0.7)  # Crab steering left
viz.render(filename="screenshots/test_crab_left.png")
```

**Available Methods:**
- `set_state(s, h, sigma, L, W, k_max, Kp, Kd)`: Set controller parameters programmatically
- `render(filename)`: Update visualization and optionally save screenshot
- `save_screenshot(filename, dpi)`: Save current state to file

**Screenshot Management:**
- All screenshots saved to `screenshots/` directory (gitignored)
- Use timestamped subdirectories for test runs: `screenshots/2025-01-14_153045/`
- Or organize by feature: `screenshots/steering_modes/`, `screenshots/edge_cases/`
- Claude Code can read PNG files with the Read tool to verify visual output

**Example Test Script Pattern:**
```python
import matplotlib
matplotlib.use('Agg')
from datetime import datetime
from steering_control import SteeringController, Config
from ui import SteeringVisualizer

# Create output directory for this run
timestamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
output_dir = f"screenshots/{timestamp}"
os.makedirs(output_dir, exist_ok=True)

# Test scenarios
viz = SteeringVisualizer(SteeringController(Config()))

test_cases = [
    {"name": "straight", "s": 0.0, "h": 0.5, "sigma": 0.0},
    {"name": "left_turn", "s": 0.6, "h": 0.5, "sigma": 0.0},
    {"name": "crab_left", "s": 0.6, "h": 0.5, "sigma": 0.7},
]

for test in test_cases:
    name = test.pop("name")
    viz.set_state(**test)
    viz.render(f"{output_dir}/{name}.png")
```

**When to Use Visual Testing:**
- After implementing new steering modes or kinematics changes
- To verify Ackermann geometry is correct (check wheel angles match spec)
- To debug turning radius calculations (red circle should be accurate)
- To validate edge cases (max steering, zero steering, reverse, etc.)
- To demonstrate new features to users

**What to Check in Screenshots:**
- Wheel orientations (blue rectangles and arrows)
- Ackermann geometry: inside wheel steers more than outside wheel
- Error values (yellow boxes): should be ~0.000 for perfect tracking
- Turning radius circle (red) and center of rotation
- Parameter values in control state panel (left side)
- Drive commands: inner wheels should have lower omega and tau than outer wheels

See `test_visualization.py` for a complete example generating multiple test scenarios.

### Manual Measured Input Override (Testing)

The visualizer includes per-wheel manual override controls for simulating tracking errors and testing PD control behavior. This feature allows you to manually set measured tachometer rotations for each wheel independently, creating realistic sensor mismatches.

**UI Controls:**
- Located in the left panel under "Measured Input Override"
- **4 Checkboxes** (one per wheel: FL, FR, RL, RR): Enable/disable override for each wheel
- **4 Sliders** (one per wheel): Set manual rotation values in tachometer units
  - Range: ±2310 units (120% of max tachometer range from calibration)
  - Only active when corresponding checkbox is enabled (grayed out otherwise)

**How It Works:**
- **Checkbox unchecked**: Wheel uses perfect tracking simulation (measured = commanded)
- **Checkbox checked**: Wheel uses manual rotation value from slider
- Measured angles computed via nonlinear calibration: `theta_meas[i] = tacho_to_steering_deg(n[i] - t_center[i], ...)`
- Tracking errors: `e[i] = theta_cmd[i] - theta_meas[i]`
- Control outputs respond to errors via PD law: `u[i] = Kp * e_sync[i] - Kd * theta_dot_meas[i]`

**Programmatic Usage:**
```python
from steering_control import SteeringController, Config, WheelIndex
from ui import SteeringVisualizer

viz = SteeringVisualizer(SteeringController(Config()))

# Set joystick input for left turn
viz.set_state(s=0.6, h=0.5)

# Override FL wheel with +2 turn offset (creates tracking error)
viz.controller.set_manual_override(WheelIndex.FL, enabled=True, rotation=2.0)

# Update and render
viz.update()
viz.save_screenshot("screenshots/fl_override.png")
```

**Use Cases:**
- **Test PD control gains**: See how Kp and Kd respond to tracking errors
- **Test per-axle error synchronization**: Override multiple wheels on same axle with different errors
- **Simulate sensor failures**: Set extreme rotation values to test control saturation
- **Validate error displays**: Verify yellow error boxes show correct values
- **Test steering modes with errors**: Combine with crab/opposite steering modes

**Test Suite:**
Run `test_manual_override.py` to generate comprehensive test scenarios:
```bash
uv run python test_manual_override.py
```
This creates 10 test cases covering single-wheel, multi-wheel, and extreme error scenarios with screenshots for validation.

**Important Notes:**
- Overrides only affect visualization/testing - not for production ROS2 integration
- Angular velocities (`theta_dot_meas`) remain zero for static visualization
- Only the derivative term in PD control is active (proportional gain Kp)
- Per-axle synchronization still applies - synchronized errors `e_sync[i]` may differ from raw errors `e[i]`

## Architecture

### Core Module: `steering_control/`
The reusable control module designed for integration into ROS2 or other robotic systems:

- **`config.py`**: Configuration parameters and `WheelIndex` enum (FL, FR, RL, RR)
- **`controller.py`**: Main `SteeringController` class implementing the complete control loop
- **`kinematics.py`**: Pure functions for steering angle calculations (curvature, Ackermann geometry, turning factors)
- **`utils.py`**: Helper utilities (clamping, etc.)

### Visualization: `ui/`
Optional matplotlib-based interactive UI for parameter tuning and testing:

- **`visualizer.py`**: Interactive sliders and real-time vehicle visualization

### Entry Point
- **`main.py`**: Launches the interactive visualization

### Specification
- **`steering-control-spec.md`**: Complete mathematical specification that the code implements

## Control Flow

The `SteeringController` implements a full control cycle (from `steering-control-spec.md`):

1. **Joystick Input**: `set_joystick_input(s, h)` - steering [-1..1] and throttle [-1..1]
2. **Curvature**: `k = k_max * s`
3. **Steering Kinematics**: Compute front/rear axle angles and individual wheel angles using Ackermann geometry
4. **Feedback**: Convert tachometer rotations to measured steering angles using nonlinear calibration: `theta_meas[i] = deg2rad(tacho_to_steering_deg(n[i] - t_center[i], ...))`
5. **Per-Axle Error Sync**: Compute steering errors and synchronize wheels on same axle to prevent mechanical binding
6. **PD Control**: `u[i] = Kp * e_sync[i] - Kd * theta_dot_meas[i]` - compute duty cycles for steering actuators
7. **Drive Commands**: Compute wheel speeds and torques with differential drive (inner wheels slower/less torque, outer wheels faster/more torque)

### Key Design Pattern: Per-Axle Synchronization
The system uses **per-axle (2-wheel) error synchronization** to coordinate left/right wheels on the same axle. This prevents mechanical stress when wheels have slightly different measured positions. The synchronization:
- Computes mean error for each axle (front and rear separately)
- Limits individual wheel deviation from axle mean to `allowed_error_difference`
- Uses synchronized error `e_sync[i]` in the control law instead of raw error `e[i]`

**Important**: Front-rear (4-wheel) synchronization is **not implemented** - only same-axle synchronization exists. This is documented in the spec and tests.

## Steering Modes (sigma parameter)

The `sigma` parameter controls rear-steer behavior:

- **sigma = 0**: Front-only steering (traditional)
- **sigma = 0.7**: Crab steer - all wheels turn in same direction for lateral movement
- **sigma = -0.7**: Opposite steer - front and rear turn opposite ways for tighter turns
- **sigma in [-1..-0.3]**: Opposite steering range
- **sigma in [+0.3..+1]**: Crab steering range

## Code Conventions

### Coordinate System
```
    FL (+L/2, +W/2)  ----  FR (+L/2, -W/2)
           |                    |
           |        +y          |
           |         ^          |
           |         |          |
           |         +---> +x   |
           |                    |
    RL (-L/2, +W/2)  ----  RR (-L/2, -W/2)
```
- **L**: Wheelbase (front-to-rear distance)
- **W**: Track width (left-to-right distance)
- **+x**: Forward direction (front of vehicle)
- **+y**: Left direction

### Sign Conventions
- **Positive curvature (k > 0)**: Left turn
- **Negative curvature (k < 0)**: Right turn
- **Positive steering angle**: Left turn (counterclockwise from vehicle frame)
- **Left turn**: FL/RL are inside wheels (slower speed, less torque), FR/RR are outside wheels (faster speed, more torque)

### WheelIndex Usage
Always use the `WheelIndex` enum for wheel indexing:
```python
from steering_control import WheelIndex

# Correct
for wheel in WheelIndex:
    state.u[wheel] = ...

# Correct
state.theta_cmd[WheelIndex.FL] = ...

# Incorrect - don't use integer indices directly
state.u[0] = ...  # DON'T DO THIS
```

### State Access Pattern
The `SteeringController` exposes state via `get_state()` which returns a `ControlState` dataclass with all internal variables for visualization/debugging. Controllers in real systems should only use:
- Input: `set_joystick_input(s, h)`, `set_measured_rotations(n)`
- Control: `update()` to run one control cycle
- Output: `get_state()` to read `u`, `omega_cmd`, `tau` for actuator commands

## ROS2 Integration Pattern

When integrating into ROS2:
1. Create a `Config` with your vehicle's physical parameters (L, W, etc.)
2. Instantiate `SteeringController(config)`
3. Subscribe to joystick/gamepad inputs → call `set_joystick_input()`
4. Subscribe to wheel state sensors → call `set_measured_rotations()`
5. Create a timer (e.g., 100Hz) → call `update()` each cycle
6. Publish steering duty cycles (`state.u[wheel]`), motor torques (`state.tau[wheel]`), and motor speeds (`state.omega_cmd[wheel]`)

See README.md for complete ROS2 example code.

## Important Implementation Notes

1. **Nonlinear Calibration Required**: Each wheel needs calibration to convert tachometer rotations to steering angles. The physical linkage between steering actuator and wheel creates a nonlinear relationship that is modeled using these parameters in `Config` (per wheel):
   - `t_center`: Tachometer value at center position (steering angle = 0°)
   - `t_max_in`: Tachometer value at max-in position (relative to center, typically positive)
   - `t_max_out`: Tachometer value at max-out position (relative to center, typically negative)
   - `deg_max_in`: Steering angle at max-in position (degrees, typically positive)
   - `deg_max_out`: Steering angle at max-out position (degrees, typically negative)
   - `k_nonlinear`: Nonlinearity shape parameter (0 = linear, >0 = more curve, default 0.5)

   The conversion uses `tacho_to_steering_deg()` in `utils.py` which applies a nonlinear shape function while keeping endpoint values exact. Test your calibration using `test_nonlinear_tacho.py` to verify the tachos-per-degree sensitivity across the range.

2. **Control Mode**: The spec describes torque control mode (send `tau[i]` to motor controllers, use `omega_cmd[i]` as reference). For speed control mode, reverse this: send `omega_cmd[i]` for speed loop, use `tau[i]` as feedforward.

3. **Division by Zero Guards**:
   - Straight line (k=0) is handled specially
   - Small angle epsilon (`eps`) prevents division by zero when computing rear wheel scaling factor `g = delta_r / delta_f`
   - Pure crab steer (sigma=1.0) handled specially to avoid division by zero in axle angle computation

4. **Perfect Tracking for Visualization**: The controller includes `simulate_perfect_tracking()` method that sets measured angles equal to commanded angles using the inverse nonlinear calibration (`steering_deg_to_tacho()`). This is for static visualization only - in real systems, use actual sensor feedback via `set_measured_rotations()`.

## Mathematical Specification

All code in `steering_control/` directly implements equations from `steering-control-spec.md`. When modifying control logic:
1. Refer to the spec document for exact equations
2. Each function in `kinematics.py` and `controller.py` documents which spec section it implements
3. Tests in `test_steering.py` verify spec compliance
4. **Do not deviate from the spec** without updating both the spec document and tests

The spec is the source of truth for all control algorithms.

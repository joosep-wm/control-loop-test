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
4. **Feedback**: Convert tachometer rotations to measured steering angles: `theta_meas[i] = a[i] * n[i] + b[i]`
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

1. **Calibration Required**: Each wheel needs calibration to convert tachometer rotations to steering angles. Set `rad_per_turn` and `steering_offset` in `Config` per wheel after physical calibration.

2. **Control Mode**: The spec describes torque control mode (send `tau[i]` to motor controllers, use `omega_cmd[i]` as reference). For speed control mode, reverse this: send `omega_cmd[i]` for speed loop, use `tau[i]` as feedforward.

3. **Division by Zero Guards**:
   - Straight line (k=0) is handled specially
   - Small angle epsilon (`eps`) prevents division by zero when computing rear wheel scaling factor `g = delta_r / delta_f`
   - Pure crab steer (sigma=1.0) handled specially to avoid division by zero in axle angle computation

4. **Perfect Tracking for Visualization**: The controller includes `simulate_perfect_tracking()` method that sets measured angles equal to commanded angles. This is for static visualization only - in real systems, use actual sensor feedback via `set_measured_rotations()`.

## Mathematical Specification

All code in `steering_control/` directly implements equations from `steering-control-spec.md`. When modifying control logic:
1. Refer to the spec document for exact equations
2. Each function in `kinematics.py` and `controller.py` documents which spec section it implements
3. Tests in `test_steering.py` verify spec compliance
4. **Do not deviate from the spec** without updating both the spec document and tests

The spec is the source of truth for all control algorithms.

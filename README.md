# 4-Wheel-Steer UGV Control System

Interactive visualization and control system for a 4-wheel-steer unmanned ground vehicle (UGV) with independent steering and drive control for each wheel.

## Features

- **Complete steering kinematics** based on Ackermann geometry
- **Multiple steering modes**: Front-only, crab steer, opposite steer, rear-only
- **Per-axle error synchronization** for coordinated wheel control
- **PD steering control** with configurable gains
- **Differential drive** with torque bias during turns
- **Interactive visualization** with real-time parameter adjustment
- **Pure Python module** ready for ROS2 integration

## Installation

This project uses [uv](https://github.com/astral-sh/uv) for fast dependency management.

```bash
# Install dependencies
uv sync

# Run the visualization
uv run python main.py

# Run tests
uv run python test_steering.py
```

## Project Structure

```
control-loop-test/
├── steering_control/        # Core control module (reusable)
│   ├── config.py           # Configuration and parameters
│   ├── controller.py       # Main SteeringController class
│   ├── kinematics.py       # Steering angle calculations
│   └── utils.py            # Helper functions
├── ui/                     # Visualization (optional)
│   └── visualizer.py       # Matplotlib-based interactive UI
├── main.py                 # Entry point for visualization
├── test_steering.py        # Verification tests
├── steering-control-spec.md  # Complete mathematical specification
└── pyproject.toml          # Project configuration
```

## Usage

### Interactive Visualization

Run the interactive UI to experiment with parameters:

```bash
uv run python main.py
```

**Controls:**
- **Steering (s)**: Joystick steering input [-1..1]
- **Throttle (h)**: Joystick throttle input [-1..1]
- **Wheelbase (L)**: Distance between front and rear axles
- **Track Width (W)**: Distance between left and right wheels
- **k_max**: Maximum curvature (turning sharpness)
- **sigma**: Rear-steer ratio [-1..1]
- **Kp, Kd**: PD controller gains

**Steering Mode Presets:**
- **Front Only** (σ=0): Only front wheels steer
- **Crab Steer** (σ=0.7): All wheels turn in same direction
- **Opposite** (σ=-0.7): Front and rear turn opposite ways

### Using in Your Code

The `steering_control` module is designed to be reusable in ROS2 or other applications:

```python
from steering_control import Config, SteeringController, WheelIndex

# Create configuration
config = Config(
    L=2.0,              # Wheelbase (m)
    W=1.5,              # Track width (m)
    k_max=1.0,          # Max curvature
    sigma=0.0,          # Rear-steer ratio
    Kp=5.0,             # Proportional gain
    Kd=0.5,             # Derivative gain
)

# Create controller
controller = SteeringController(config)

# In your control loop:
controller.set_joystick_input(s=0.3, h=0.5)  # steering, throttle
controller.set_measured_rotations(measured_n)  # sensor feedback
controller.update()

# Get control outputs
state = controller.get_state()
for wheel in WheelIndex:
    # Send to actuators
    steering_duty[wheel] = state.u[wheel]
    motor_torque[wheel] = state.tau[wheel]
    motor_speed[wheel] = state.omega_cmd[wheel]
```

### ROS2 Integration Example

```python
from steering_control import Config, SteeringController, WheelIndex

class SteeringControlNode(Node):
    def __init__(self):
        super().__init__('steering_control')

        # Initialize controller
        config = Config()
        self.controller = SteeringController(config)

        # Create subscribers/publishers
        self.joy_sub = self.create_subscription(
            Joy, 'joy', self.joy_callback, 10)
        self.wheel_state_sub = self.create_subscription(
            WheelStates, 'wheel_states', self.wheel_state_callback, 10)
        self.cmd_pub = self.create_publisher(
            WheelCommands, 'wheel_commands', 10)

        # Create timer for control loop
        self.timer = self.create_timer(0.01, self.control_loop)

    def joy_callback(self, msg):
        self.controller.set_joystick_input(
            s=msg.axes[0],  # steering
            h=msg.axes[1]   # throttle
        )

    def wheel_state_callback(self, msg):
        # Update measured steering angles
        n = {
            WheelIndex.FL: msg.steering_rotations[0],
            WheelIndex.FR: msg.steering_rotations[1],
            WheelIndex.RL: msg.steering_rotations[2],
            WheelIndex.RR: msg.steering_rotations[3],
        }
        self.controller.set_measured_rotations(n)

    def control_loop(self):
        # Run control cycle
        self.controller.update()
        state = self.controller.get_state()

        # Publish commands
        cmd = WheelCommands()
        for i, wheel in enumerate(WheelIndex):
            cmd.steering_duty[i] = state.u[wheel]
            cmd.motor_torque[i] = state.tau[wheel]
            cmd.motor_speed[i] = state.omega_cmd[wheel]

        self.cmd_pub.publish(cmd)
```

## Mathematical Specification

The complete mathematical specification is in `steering-control-spec.md`, which includes:

1. **Geometry**: Wheelbase, track width, wheel positions
2. **Steering kinematics**: Curvature, Ackermann angles
3. **Feedback**: Tachometer-based angle measurement
4. **Control**: Per-axle error synchronization, PD control
5. **Drive**: Speed factors, torque bias for differential drive

## Testing

Run the test suite to verify all calculations:

```bash
uv run python test_steering.py
```

Tests cover:
- Straight line driving
- Left/right turns with Ackermann geometry
- Crab steering
- Opposite steering
- Drive commands (speed and torque)
- Error synchronization

## Configuration Parameters

### Geometry
- `L`: Wheelbase (m) - distance between front and rear axles
- `W`: Track width (m) - distance between left and right wheels

### Steering
- `k_max`: Maximum curvature (1/m) - limits turning sharpness
- `sigma`: Rear-steer ratio [-1..1]
  - `0`: Front-only steering
  - `[0.3..1]`: Crab steering (same direction)
  - `[-1..-0.3]`: Opposite steering
- `eps`: Small-angle guard (rad) - prevents division by zero

### Control
- `Kp`: Proportional gain for steering control
- `Kd`: Derivative gain for steering control
- `allowed_error_difference`: Max deviation between wheels on same axle (rad)

### Drive
- `omega_max`: Maximum wheel angular speed (rad/s)
- `tau_max`: Maximum wheel torque (Nm)
- `b_max`: Maximum relative torque bias for differential drive

### Calibration
- `rad_per_turn`: Steering rod rotation to angle conversion (per wheel)
- `steering_offset`: Steering angle offset (per wheel)

## License

This project implements the steering control specification from `steering-control-spec.md`.

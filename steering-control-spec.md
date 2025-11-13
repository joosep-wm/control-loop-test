# Steering and Drive Control for 4-Wheel-Steer UGV

## 1. System Overview

* Four wheels: FL, FR, RL, RR.
* Each wheel has its own drive motor (torque control) and steering actuator (duty-cycle control).
* Steering feedback via tachometer measuring steering rod rotations.
* Drive feedback: wheel angular velocity.
* No linear speed anywhere; operator drives entirely by joystick.

## 2. Geometry

* `L` = wheelbase
* `W` = track width

Wheel positions:

```
FL = (+L/2, +W/2)
FR = (+L/2, -W/2)
RL = (-L/2, +W/2)
RR = (-L/2, -W/2)
```

## 3. Signals and Variables

### Joystick

```
s = steering input [-1..1]
h = throttle input [-1..1]
```

### Steering Kinematics

```
k = curvature command
k_max = max curvature
sigma = rear-steer ratio
delta_f = front axle angle
delta_r = rear axle angle
```

### Steering Measurement

```
n[i] = steering rod rotations
a[i] = rad_per_turn
b[i] = steering offset
theta_meas[i] = a[i] * n[i] + b[i]
theta_dot_meas[i] = measured angular velocity
```

### Steering Actuator

```
u[i] = duty cycle [-1..1]
Kp, Kd = controller gains
```

### Drive Control

```
omega_cmd[i] = wheel angular speed
omega_max = max speed
tau[i] = wheel torque
tau_max = max torque
omega_base = h * omega_max
tau_base = h * tau_max
b_max = max_relative_torque_bias
```

## 4. Steering Angle Computation
### Curvature
```
k = k_max * s
```
### Axle Angles
```
delta_f = (k * L) / (1 - sigma)
delta_r = sigma * delta_f
```
### Ackermann Front Wheels
```

if k != 0:
R = 1 / abs(k)
else:
R = huge_number

if k > 0:  # left turn
# FL is inside, FR is outside
theta_cmd[FL] = atan(L / (R - W/2))
theta_cmd[FR] = atan(L / (R + W/2))
elif k < 0:  # right turn
# FR is inside, FL is outside
theta_cmd[FL] = -atan(L / (R + W/2))
theta_cmd[FR] = -atan(L / (R - W/2))
else:
theta_cmd[FL] = 0
theta_cmd[FR] = 0

```
### Rear Wheels (Scaled)
```

if abs(delta_f) > eps:
g = delta_r / delta_f
else:
g = sigma

theta_cmd[RL] = g * theta_cmd[FL]
theta_cmd[RR] = g * theta_cmd[FR]

```

## 5. Steering Feedback
```

theta_meas[i] = a[i] * n[i] + b[i]

```
Calibration:
```

a[i] = (theta2 - theta1) / (n2 - n1)
b[i] = theta_known_at_home - a[i] * n_at_home

```

## 6. Per-Axle Error Sync
### Errors
```

e[i] = theta_cmd[i] - theta_meas[i]

```
### Axle Means
```

eF = (e[FL] + e[FR]) / 2
eR = (e[RL] + e[RR]) / 2

```
### Clamped Deviations
```

d_wheel = allowed_error_difference

delta_e[i] = e[i] - e_axle  # eF or eR

delta_e_lim[i] = clamp(delta_e[i], -d_wheel, +d_wheel)

e_sync[i] = e_axle + delta_e_lim[i]

```

## 7. Steering Control Law
```

u[i] = Kp * e_sync[i] - Kd * theta_dot_meas[i]

```

## 8. Drive Speed and Torque
Base:
```

omega_base = h * omega_max
tau_base = h * tau_max

```
Turning Factors:
```

if k == 0:
f[i] = 1 for all wheels
else:
R = 1 / abs(k)
f[FL] = (R - W/2) / R
f[FR] = (R + W/2) / R
f[RL] = f[FL]
f[RR] = f[FR]

```
Wheel Speeds:
```

omega_cmd[i] = omega_base * f[i]

```
Torque Bias:
```

if k != 0:  # turning
b = min(abs(k) * (W/2), b_max)

if k > 0:   # left turn
    tau[FL] = tau_base * (1 - b)
    tau[FR] = tau_base * (1 + b)
    tau[RL] = tau_base * (1 - b)
    tau[RR] = tau_base * (1 + b)
else:       # k < 0, right turn
    tau[FL] = tau_base * (1 + b)
    tau[FR] = tau_base * (1 - b)
    tau[RL] = tau_base * (1 + b)
    tau[RR] = tau_base * (1 - b)

else:  # k == 0, straight

tau[i] = tau_base
```

## 9. Mode Logic for sigma

```
Front only:      sigma = 0
Opposite steer:  sigma in [-1 .. -0.3]
Crab steer:      sigma in [+0.3 .. +1]
Rear only:       theta_cmd[FL] = theta_cmd[FR] = 0
```

## NOTE: Sync Scope

Only per-axle (2-wheel) steering synchronization is implemented. Front–rear (4-wheel) synchronization is not included and will be added later using a progress-based method.

## Additional Details

* For k == 0, set all steering angles to 0 directly.
* eps (small-angle guard) should be a small value, e.g. 0.001 rad.
* Each wheel may have its own steering limits; clamp `theta_cmd[i]` accordingly.
* `huge_number` can be set to a large constant, e.g. 1e9, to approximate an infinite radius.
* `b_max` is the maximum relative torque bias between inner and outer wheels.
* Drive control implementation note: in torque-control mode you typically send `tau[i]` to motor controllers and use `omega_cmd[i]` as a reference/diagnostic; in speed-control mode a low-level speed loop consumes `omega_cmd[i]` and `tau[i]` may be used as feed-forward. Choose one scheme in implementation.

## 10. Control Cycle Summary

1. Read s, h
2. k = k_max * s
3. Choose sigma based on mode
4. Compute delta_f, delta_r
5. Compute theta_cmd[i]
6. theta_meas[i] = a[i] * n[i] + b[i]
7. Compute e[i]
8. Per-axle sync -> e_sync[i]
9. u[i] = Kp * e_sync[i] - Kd * theta_dot_meas[i]
10. Compute omega_base, tau_base
11. Compute f[i]
12. Set omega_cmd[i] and tau[i]

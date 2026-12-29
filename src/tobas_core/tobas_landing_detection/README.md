# tobas_landing_detection

The [landing detector](./nodes/landing_detector.cpp) estimates ground contact from vertical disturbance force and vehicle motion.
It publishes [LandedState](../tobas_msgs/msg/LandedState.msg) on the latched `landed` topic only when the state changes.
`UNKNOWN` is the initial internal state and is never published.

## State transitions

```mermaid
stateDiagram-v2
    [*] --> UNKNOWN
    UNKNOWN --> AIRBORNE : Airborne for 200 ms
    UNKNOWN --> LANDED : Settled for 1 s
    AIRBORNE --> LANDING_SUSPECT : Contact for 200 ms
    LANDING_SUSPECT --> AIRBORNE : Contact lost (immediate)
    LANDING_SUSPECT --> LANDED : Settled for 1 s
    LANDED --> AIRBORNE : Airborne for 200 ms
```

The detector evaluates the conditions on each `odom` message after receiving `kdl_tree`, `drone`, and `disturbance_force`.
It measures each hold time from the first qualifying odometry timestamp and resets the timer when the condition fails or the state changes.
At startup, the detector can confirm landing directly after 1 s of continuous settling.
During a landing from `AIRBORNE`, the 1 s settling period starts with the first settled sample after entering `LANDING_SUSPECT`.
If settling is interrupted while contact persists, the vehicle stays in `LANDING_SUSPECT` and only the settling timer resets.

## Detection criteria

All thresholds in a row must hold simultaneously.
A dash means the quantity is ignored.

| Condition | Normalized ground reaction | Vertical speed | Horizontal speed | Roll/pitch rate magnitude |
| --------- | -------------------------- | -------------- | ---------------- | ------------------------- |
| Airborne  | `< 0.3`                    | —              | —                | —                         |
| Contact   | `> 0.7`                    | `< 0.3 m/s`    | `< 0.5 m/s`      | —                         |
| Settled   | `> 0.9`                    | `< 0.2 m/s`    | `< 0.5 m/s`      | `< 10 °/s`                |

In `LANDING_SUSPECT`, failing any contact threshold returns the vehicle to `AIRBORNE` on that sample,
even if the airborne condition is false.

- **Normalized ground reaction** is `filtered vertical force / (weight - total minimum thrust)`.
  The denominator accounts for the thrust all rotors still produce at minimum speed.
- **Vertical and horizontal speeds** are the absolute vertical velocity and the magnitude of the horizontal velocity in the world frame.
- **Roll/pitch rate magnitude** is the magnitude of the body-frame angular velocity in the XY plane.
  The detector computes the magnitude before filtering so that opposite rates do not cancel out.

The detector uses separate 2 Hz low-pass filters for vertical force and roll/pitch rate magnitude.
It filters the Z component of each `disturbance_force` message.
On each `odom` message, it updates the rate filter and uses the latest filtered force.

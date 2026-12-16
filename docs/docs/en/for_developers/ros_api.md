# ROS API

This page describes the main ROS topics, services, and actions that Tobas provides.
The available interfaces depend on the aircraft configuration and the nodes running on the system.
Run `ros2 topic list`, `ros2 service list`, and `ros2 action list` to see which interfaces are available.
To communicate with the flight controller (FC) from an external device, use the interfaces in the `remote_interface` namespace.

## **Topics**

<!-- See tobas_constants/ros_interface.hpp and tobas_gazebo_common/constants.hpp. -->

To send position and orientation measurements to the state estimator, see [`external_pose`](#external_pose-tobas_kdl_msgsframewithcovariancestamped).
To command a target position or attitude, see [Command](#command).

---

### **Common**

These topics are available on real hardware and in simulation.

#### battery (tobas_msgs/Battery)

The `voltage` and `current` fields report battery terminal voltage [V] and current [A].
Multiply the two values from the same message to calculate instantaneous power [W].
Gazebo adds measurement noise to these readings.
Compare them with `gazebo/ground_truth/battery` to see the effect of the noise.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 voltage  # [V]
float64 current  # [A]
```

#### engine_state (tobas_msgs/EngineState)

The `speed` field reports engine speed [rad/s].
To convert it to revolutions per minute [rpm], multiply `speed` by 60 and divide by 2π.
The `fuel_quantity` and `oil_temperature` fields report the volume of fuel remaining [L] and the engine oil temperature [°C].
Gazebo's engine model sets both fields to `NaN`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 speed            # [rad/s]
float64 fuel_quantity    # [L]
float64 oil_temperature  # [degC]
```

#### cpu (tobas_msgs/Cpu)

This topic reports the FC's CPU frequency [Hz], temperature [°C], and load.
The `load` field gives the fraction of time the CPU spends processing tasks.
For example, `0.75` means 75% utilization.
On real hardware, the FC applies a low-pass filter to `temperature` and `load` before publishing them.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
uint64 frequency     # [Hz]
float64 temperature  # [degC]
float64 load         # [-]
```

#### sbus (tobas_msgs/Sbus)

This topic reports S.BUS channel values and reception status from the RC receiver.
The entries `periods[0]` through `periods[15]` correspond to CH1 through CH16, while `ch17` and `ch18` are on/off switches.
The `frame_lost` flag indicates a missing frame, and `failsafe` indicates whether the receiver is in failsafe mode.
See `rc_input` for the control inputs derived from these channel values.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
uint16[16] periods
bool ch17
bool ch18
bool frame_lost
bool failsafe
```

#### rc_input (tobas_msgs/RCInput)

This topic converts RC receiver data into control inputs and switch states.
When `ok` is `true`, the `roll`, `pitch`, `throttle`, and `yaw` values range from −1 to 1.
The `mode` and `sub_mode` fields identify the flight mode, and `enable` indicates whether manual control is enabled.
The `kill` and `gpsw` fields report the states of the kill switch and general-purpose switches.

A missing S.BUS frame sets `ok` to `false`.
Ignore the control and switch values whenever `ok` is `false`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
bool ok

float64 roll      # CH1: [-1, 1]
float64 pitch     # CH2: [-1, 1]
float64 throttle  # CH3: [-1, 1]
float64 yaw       # CH4: [-1, 1]
uint8 mode        # CH5: Flight Mode
bool sub_mode     # CH6: Sub Flight Mode
bool enable       # CH7: Enable Radio Control
bool kill         # CH8: Kill Switch
bool[8] gpsw      # CH9-16: General Purpose Switch
```

#### imu_raw (tobas_msgs/Imu)

This topic reports unfiltered IMU measurements in the body frame.
The `accel` and `gyro` fields contain acceleration [m/s²] and angular velocity [rad/s].
The time derivative of angular velocity gives the angular acceleration `dgyro` [rad/s²].
The state estimator uses `accel` and `gyro` to update the aircraft state.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Vector accel  # [m/s^2]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector gyro   # [rad/s]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector dgyro  # [rad/s^2]
	float64 x
	float64 y
	float64 z
```

#### imu_filtered (tobas_msgs/Imu)

This topic reports filtered acceleration, angular velocity, and angular acceleration in the same format as `imu_raw`.
To investigate rotor vibration, match samples from both topics by `header.stamp` and compare `accel` or `gyro` along the same axis.
The state estimator uses `dgyro` for the angular acceleration in `odom`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Vector accel  # [m/s^2]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector gyro   # [rad/s]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector dgyro  # [rad/s^2]
	float64 x
	float64 y
	float64 z
```

#### magnetic_field (tobas_msgs/MagneticField)

This topic reports the three-axis magnetic field measured by the magnetometer.
The dimensionless components `mag.x`, `mag.y`, and `mag.z` correspond to the axes of the body frame.
On real hardware, the FC applies the hard-iron and soft-iron corrections from calibration before publishing the measurements.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Vector mag  # [-]
	float64 x
	float64 y
	float64 z
```

#### air_pressure (tobas_msgs/FluidPressure)

The `pressure` field reports atmospheric pressure [Pa] measured by the barometer.
Divide `pressure` by 100 to convert it to hPa.
When the barometer is enabled, the state estimator uses the average pressure during initialization as the altitude reference.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 pressure  # [Pa]
```

#### gnss (tobas_msgs/Gnss)

This topic reports GNSS position, velocity, and fix status.
The `fix_type` field identifies the type of fix, and `num_satellites_used` gives the number of satellites used in the solution.
The state estimator uses GNSS measurements when `fix_type` is `FIX_3D`.

The `latitude` and `longitude` fields give the geographic coordinates in degrees.
The `height_wgs84` field gives the height above the WGS 84 ellipsoid [m], and `height_msl` gives the height above mean sea level [m].
The `ground_speed` vector gives ground velocity [m/s] in the east, north, up (ENU) frame, with `x` pointing east, `y` north, and `z` up.
The `position_covariance` and `velocity_covariance` matrices describe the errors in the position and velocity measurements.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id

# Fix Type: gpsFix (UBX-STATUS), fixType (UBX-PVT)
uint8 fix_type
uint8 NO_FIX = 0
uint8 DEAD_RECHONING_ONLY = 1
uint8 FIX_2D = 2
uint8 FIX_3D = 3
uint8 GPS_DEAD_RECHONING_COMBINED = 4
uint8 TIME_ONLY_FIX = 5

# Position
float64 latitude                               # Geodetic latitude [deg]
float64 longitude                              # Geodetic longitude [deg]
float64 height_wgs84                           # Height above the WGS 84 ellipsoid [m]
float64 height_msl                             # Height above mean sea level [m]
tobas_eigen_msgs/Matrix3d position_covariance  # Position covariance [m^2]
	float64[9] data

# Velocity
tobas_kdl_msgs/Vector ground_speed             # Ground velocity in ENU coordinates [m/s]
	float64 x
	float64 y
	float64 z
tobas_eigen_msgs/Matrix3d velocity_covariance  # Ground-velocity covariance [m^2/s^2]
	float64[9] data

# Status
uint8 num_satellites_used  # Satellites used in the navigation solution
```

#### rotor_states (tobas_msgs/RotorStateArray)

Each entry in `states` reports a rotor's speed [rad/s], thrust [N], and communication status.
Find the entry whose `link_name` matches the rotor link.
A `status` of `NO_ERROR` indicates normal communication, while `COMMUNICATION_FAILURE` indicates a communication error.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/RotorState[] states
	string link_name
	float64 speed   # [rad/s]
	float64 thrust  # [N]
	uint8 status
	uint8 NO_ERROR = 0
	uint8 COMMUNICATION_FAILURE = 1
```

#### joint_states_2 (tobas_msgs/JointStateArray)

The `states` array contains one entry per movable joint.
Use `name` to identify the joint and read `position`, `velocity`, and `effort` in the units shown below.

| Joint type | `position`       | `velocity`               | `effort`     |
| ---------- | ---------------- | ------------------------ | ------------ |
| Revolute   | Angle [rad]      | Angular velocity [rad/s] | Torque [N·m] |
| Prismatic  | Displacement [m] | Linear velocity [m/s]    | Force [N]    |

On real hardware, when you send a position command to a PWM-driven joint, `position` reports the commanded value and both `velocity` and `effort` are `NaN`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/JointState[] states
	string name
	float64 position
	float64 velocity
	float64 effort
```

#### odom (tobas_msgs/OdometryWithCovarianceStamped)

The state estimator publishes the aircraft's estimated pose, linear and angular velocities, and linear and angular accelerations.
The `odom.odom.frame.trans` vector gives the position of the body frame origin in the global frame [m].
The rotation matrix in `odom.odom.frame.rot.data` transforms vectors from the body frame to the global frame.
Both `odom.odom.twist` and `odom.odom.accel` use the body frame, with translational components in `linear` and rotational components in `angular`.

Position, orientation, linear velocity, and angular velocity each have a 3 × 3 covariance matrix for the estimation error.
In each matrix, `data[0]`, `data[4]`, and `data[8]` give the variances along the X, Y, and Z axes, respectively.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/OdometryWithCovariance odom
	tobas_msgs/Odometry odom
		tobas_kdl_msgs/Frame frame  # The transformation from the global frame to the body frame
			tobas_kdl_msgs/Vector trans
				float64 x
				float64 y
				float64 z
			tobas_kdl_msgs/Rotation rot
				float64[9] data
		tobas_kdl_msgs/Twist twist  # The 6D twist expressed in the body frame
			tobas_kdl_msgs/Vector linear
				float64 x
				float64 y
				float64 z
			tobas_kdl_msgs/Vector angular
				float64 x
				float64 y
				float64 z
		tobas_kdl_msgs/Accel accel  # The 6D accel expressed in the body frame
			tobas_kdl_msgs/Vector linear
				float64 x
				float64 y
				float64 z
			tobas_kdl_msgs/Vector angular
				float64 x
				float64 y
				float64 z
	tobas_eigen_msgs/Matrix3d position_covariance     # [m^2]
		float64[9] data
	tobas_eigen_msgs/Matrix3d orientation_covariance  # [rad^2]
		float64[9] data
	tobas_eigen_msgs/Matrix3d velocity_covariance     # [m^2/s^2]
		float64[9] data
	tobas_eigen_msgs/Matrix3d gyro_covariance         # [rad^2/s^2]
		float64[9] data
```

#### trajectory_setpoint (tobas_msgs/OdometryStamped)

This topic reports the pose, velocity, and acceleration setpoints the controller is tracking.
The pose in `odom.frame` uses the global frame, while `odom.twist` and `odom.accel` use the body frame.
To check position tracking error, compare `odom.frame.trans` on this topic with `odom.odom.frame.trans` on the `odom` topic at the same timestamp.

The controller sets each component it does not control to `NaN`.
For example, when you command attitude and throttle, the target position and linear velocity are `NaN`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/Odometry odom
	tobas_kdl_msgs/Frame frame  # The transformation from the global frame to the body frame
		tobas_kdl_msgs/Vector trans
			float64 x
			float64 y
			float64 z
		tobas_kdl_msgs/Rotation rot
			float64[9] data
	tobas_kdl_msgs/Twist twist  # The 6D twist expressed in the body frame
		tobas_kdl_msgs/Vector linear
			float64 x
			float64 y
			float64 z
		tobas_kdl_msgs/Vector angular
			float64 x
			float64 y
			float64 z
	tobas_kdl_msgs/Accel accel  # The 6D accel expressed in the body frame
		tobas_kdl_msgs/Vector linear
			float64 x
			float64 y
			float64 z
		tobas_kdl_msgs/Vector angular
			float64 x
			float64 y
			float64 z
```

#### external_pose (tobas_kdl_msgs/FrameWithCovarianceStamped)

Use this topic to send the state estimator measurements of the aircraft's position and orientation from an external system such as motion capture.
From an external device, publish to `remote_interface/external_pose`.

In Setup Assistant, open `State Estimator`, disable `Use GNSS`, and enable `Use External Pose`.
If the external system provides the heading reference, we recommend disabling `Use Magnetometer` as well.
With GNSS disabled, the state estimator assumes an initial yaw of zero when establishing the magnetic field reference.
If this heading reference differs from the external system's reference, the magnetometer and `external_pose` can produce conflicting yaw corrections.

Set `header.stamp` to the measurement time.
Set `frame.frame.trans` to the IMU position in the global frame [m].
Set `frame.frame.rot.data` to the rotation matrix that transforms vectors from the body frame to the global frame.
In `frame.covariance.data`, provide a 6 × 6 covariance matrix with the three position error components [m] first, followed by the three orientation error components [rad].
Store both matrices in row-major order.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/FrameWithCovariance frame
	tobas_kdl_msgs/Frame frame
		tobas_kdl_msgs/Vector trans
			float64 x
			float64 y
			float64 z
		tobas_kdl_msgs/Rotation rot
			float64[9] data
	tobas_eigen_msgs/Matrix6d covariance
		float64[36] data
```

#### arming (tobas_msgs/Arming)

The `data` field is `true` when the rotors are armed and `false` when they are disarmed.
Check this topic after requesting a change with `set_arm` or after automatic disarming.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
bool data
```

### **Command**

Publish setpoints to these topics from the FC to control the aircraft.
The aircraft type you select in Setup Assistant determines which topics the controller subscribes to.
The available commands also depend on the flight mode.
Use `ros2 topic info` to check subscriptions at runtime.

The table omits the `command/` prefix.
For example, use `command/pos_vel_acc_yaw` to command position and yaw on a planar multicopter.

| Aircraft type                                        | Control                  | Topics                                                                                                                                                                                                                                                                                                                                                                  |
| ---------------------------------------------------- | ------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Planar Multicopter                                   | Translation and rotation | [`rate_throttle`](#commandrate_throttle-tobas_command_msgsratethrottle), [`angle_throttle`](#commandangle_throttle-tobas_command_msgsanglethrottle), [`accel_yaw`](#commandaccel_yaw-tobas_command_msgsaccelyaw), [`pos_vel_acc_yaw`](#commandpos_vel_acc_yaw-tobas_command_msgsposvelaccyaw)                                                                           |
| Y Axis Tilt Multicopter                              | Translation and rotation | [`rate_throttle_vector`](#commandrate_throttle_vector-tobas_command_msgsratethrottlevector), [`angle_throttle_vector`](#commandangle_throttle_vector-tobas_command_msgsanglethrottlevector), [`accel_pitch_yaw`](#commandaccel_pitch_yaw-tobas_command_msgsaccelpitchyaw), [`pos_vel_acc_pitch_yaw`](#commandpos_vel_acc_pitch_yaw-tobas_command_msgsposvelaccpitchyaw) |
| Non-Planar Multicopter, Random Axis Tilt Multicopter | Translation              | [`accel`](#commandaccel-tobas_command_msgsaccel), [`pos_vel_acc`](#commandpos_vel_acc-tobas_command_msgsposvelacc)                                                                                                                                                                                                                                                      |
| Non-Planar Multicopter, Random Axis Tilt Multicopter | Rotation                 | [`rate`](#commandrate-tobas_command_msgsrate), [`angle`](#commandangle-tobas_command_msgsangle)                                                                                                                                                                                                                                                                         |
| Fixed Wing                                           | Speed and attitude       | [`speed_roll_delta_pitch`](#commandspeed_roll_delta_pitch-tobas_command_msgsspeedrolldeltapitch)                                                                                                                                                                                                                                                                        |

If the aircraft controls translation and rotation independently, choose one topic from each of the two corresponding rows.

For commands with a `priority` field, set `priority.data` to `NORMAL`, `DEFENSIVE`, or `MANUAL`, in order of increasing priority.
The controller accepts a command if its priority is at least as high as that of the last accepted command.
Once more than 500 ms have elapsed since the controller last accepted a command, it also accepts lower-priority commands.

#### command/rate (tobas_command_msgs/Rate)

Set the target angular velocities [rad/s] about the body X, Y, and Z axes in `rate.x`, `rate.y`, and `rate.z`, respectively.
When the controller accepts this command, it stops tracking attitude angles and starts tracking the requested angular velocities.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector rate  # Target angular velocity expressed in the local frame [rad/s]
	float64 x
	float64 y
	float64 z
```

#### command/rate_throttle (tobas_command_msgs/RateThrottle)

Command body angular velocity and throttle together.
Set `rate` to the angular velocities about the three body axes [rad/s] and `throttle` to the desired fraction of maximum thrust, from 0 to 1.
For example, setting all components of `rate` to `0` commands the aircraft to stop rotating about all three axes.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector rate  # Target angular velocity expressed in the local frame [rad/s]
	float64 x
	float64 y
	float64 z
float64 throttle            # Target throttle [0, 1]
```

#### command/rate_throttle_vector (tobas_command_msgs/RateThrottleVector)

On a Y-axis tilt multicopter, command angular velocity, thrust magnitude, and thrust direction together.
Set `rate` to the target angular velocity in the body frame [rad/s] and `throttle` to a value from 0 to 1.
The `thrust_angle` field specifies the angle of the thrust vector [rad] from the positive body Z axis.
Positive angles tilt the thrust vector toward the positive body X axis.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector rate  # Target angular velocity expressed in the local frame [rad/s]
	float64 x
	float64 y
	float64 z
float64 throttle            # Target throttle [0, 1]
float64 thrust_angle        # Target thrust angle [rad]
```

#### command/angle (tobas_command_msgs/Angle)

Specify the target attitude relative to the global frame using Euler angles [rad].
Set `angle.roll`, `angle.pitch`, and `angle.yaw` to the target roll, pitch, and yaw angles.
For example, combine this command with `command/pos_vel_acc` to maintain a constant attitude while following a trajectory.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Euler angle  # Target euler angles expressed in the global frame [rad]
	float64 roll   # [rad]
	float64 pitch  # [rad]
	float64 yaw    # [rad]
```

#### command/angle_throttle (tobas_command_msgs/AngleThrottle)

Command attitude relative to the global frame and throttle together.
Set `angle` to the target roll, pitch, and yaw angles [rad] and `throttle` to the desired fraction of maximum thrust, from 0 to 1.
The controller rejects the command if the absolute value of either roll or pitch exceeds π/2 rad.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Euler angle  # Target euler angles expressed in the global frame [rad]
	float64 roll   # [rad]
	float64 pitch  # [rad]
	float64 yaw    # [rad]
float64 throttle            # Target throttle [0, 1]
```

#### command/angle_throttle_vector (tobas_command_msgs/AngleThrottleVector)

On a Y-axis tilt multicopter, command attitude, thrust magnitude, and thrust direction together.
Set `angle` to the roll, pitch, and yaw angles relative to the global frame [rad] and `throttle` to a value from 0 to 1.
Set `thrust_angle` to the angle [rad] measured from the positive body Z axis toward the positive body X axis.
To change only the target thrust direction relative to the aircraft, vary `thrust_angle` while holding `angle` and `throttle` constant.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Euler angle  # Target euler angles expressed in the global frame [rad]
	float64 roll   # [rad]
	float64 pitch  # [rad]
	float64 yaw    # [rad]
float64 throttle            # Target throttle [0, 1]
float64 thrust_angle        # Target thrust angle [rad]
```

#### command/accel (tobas_command_msgs/Accel)

Set `accel.x`, `accel.y`, and `accel.z` to the target linear acceleration components in the global frame [m/s²].
When the controller accepts this command, it stops tracking position and velocity and uses the specified acceleration.
Command rotation separately with `command/angle` or `command/rate`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector accel  # Target linear acceleration expressed in the global frame [m/s^2]
	float64 x
	float64 y
	float64 z
```

#### command/accel_yaw (tobas_command_msgs/AccelYaw)

Set `accel` to the target linear acceleration in the global frame [m/s²] and `yaw` to the target yaw angle [rad].
The controller calculates the roll, pitch, and thrust needed to achieve that acceleration.
To change the direction of acceleration while maintaining heading, vary `accel` and hold `yaw` constant.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector accel  # Target linear acceleration expressed in the global frame [m/s^2]
	float64 x
	float64 y
	float64 z
float64 yaw                  # Target yaw angle [rad]
```

#### command/accel_pitch_yaw (tobas_command_msgs/AccelPitchYaw)

Command linear acceleration in the global frame [m/s²] together with pitch and yaw [rad].
Set `accel` to the acceleration components along each axis and `pitch` and `yaw` to the target angles.
The Y-axis tilt multicopter controller uses these values to calculate the target roll angle and thrust components along the body X and Z axes.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector accel  # Target linear acceleration expressed in the global frame [m/s^2]
	float64 x
	float64 y
	float64 z
float64 pitch                # Target pitch angle [rad]
float64 yaw                  # Target yaw angle [rad]
```

#### command/pos_vel_acc (tobas_command_msgs/PosVelAcc)

Command position [m], velocity [m/s], and acceleration [m/s²] together in the global frame.
To follow a trajectory, set `pos`, `vel`, and `acc` to the position, velocity, and acceleration at the same point in time.
The controller adjusts `acc` based on the position and velocity errors.
Command rotation separately with `command/angle` or `command/rate`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector pos  # Target position expressed in the global frame [m]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector vel  # Target linear velocity expressed in the global frame [m/s]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector acc  # Target linear acceleration expressed in the global frame [m/s^2]
	float64 x
	float64 y
	float64 z
```

#### command/pos_vel_acc_yaw (tobas_command_msgs/PosVelAccYaw)

Command position [m], velocity [m/s], and acceleration [m/s²] in the global frame together with yaw [rad].
Set `pos`, `vel`, and `acc` to the target values along the trajectory and `yaw` to the desired heading.
To turn in place, hold `pos` constant, set all components of `vel` and `acc` to `0`, and vary `yaw`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector pos  # Target position expressed in the global frame [m]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector vel  # Target linear velocity expressed in the global frame [m/s]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector acc  # Target linear acceleration expressed in the global frame [m/s^2]
	float64 x
	float64 y
	float64 z
float64 yaw                # Target yaw angle [rad]
```

#### command/pos_vel_acc_pitch_yaw (tobas_command_msgs/PosVelAccPitchYaw)

Command position [m], velocity [m/s], and acceleration [m/s²] in the global frame together with pitch and yaw [rad].
Set `pos`, `vel`, and `acc` to the target values along the trajectory and `pitch` and `yaw` to the target angles.
For example, to move a Y-axis tilt multicopter while keeping its pitch and heading constant, update the trajectory while holding `pitch` and `yaw` fixed.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

tobas_kdl_msgs/Vector pos  # Target position expressed in the global frame [m]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector vel  # Target linear velocity expressed in the global frame [m/s]
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector acc  # Target linear acceleration expressed in the global frame [m/s^2]
	float64 x
	float64 y
	float64 z
float64 pitch              # Target pitch angle [rad]
float64 yaw                # Target yaw angle [rad]
```

#### command/speed_roll_delta_pitch (tobas_command_msgs/SpeedRollDeltaPitch)

For a fixed-wing aircraft, set `speed` to the target speed [m/s] and `roll` to the target roll angle [rad].
The `delta_pitch` field specifies the pitch offset [rad] from the trim attitude.
Set it to `0` to command the trim pitch angle.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_command_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1
	uint8 MANUAL = 2

float64 speed        # [m/s]
float64 roll         # [rad]
float64 delta_pitch  # [rad]
```

#### command/joint_positions (tobas_msgs/JointCommandArray)

Choose `command/joint_positions`, `command/joint_velocities`, or `command/joint_efforts` according to the joint's control mode.
The standard joint driver on real hardware supports only position commands.

Use this topic to set target positions for position-controlled joints.
For each entry in `commands`, set `name` to the joint name and `data` to the angle [rad] for a revolute joint or displacement [m] for a prismatic joint.
To command multiple joints at once, add one entry per joint.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/JointCommand[] commands
	string name
	float64 data
```

#### command/joint_velocities (tobas_msgs/JointCommandArray)

Use this topic to set target velocities for velocity-controlled joints in Gazebo.
For each entry in `commands`, set `name` to the joint name and `data` to the angular velocity [rad/s] for a revolute joint or linear velocity [m/s] for a prismatic joint.
For example, set `data` to 2π rad/s to rotate a revolute joint in the positive direction at one revolution per second.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/JointCommand[] commands
	string name
	float64 data
```

#### command/joint_efforts (tobas_msgs/JointCommandArray)

Use this topic to apply torque or force to joints in Gazebo.
For each entry in `commands`, set `name` to the joint name and `data` to the torque [N·m] for a revolute joint or force [N] for a prismatic joint.
To see how the joint responds, check `position` and `velocity` in the entry with the same `name` on `joint_states_2`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/JointCommand[] commands
	string name
	float64 data
```

### **Gazebo**

These topics are available only in Gazebo simulations.

#### gazebo/ground_truth/battery (tobas_msgs/Battery)

This topic reports the ground-truth terminal voltage [V] and current [A] from Gazebo's battery model.
The `current` field gives the total current drawn by all rotors, and `voltage` accounts for the voltage drop across the battery's internal resistance.
Compare these values with `battery` to see how measurement noise affects the readings.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 voltage  # [V]
float64 current  # [A]
```

#### gazebo/ground_truth/odom (tobas_msgs/OdometryWithCovarianceStamped)

This topic reports the aircraft's ground-truth pose, linear and angular velocities, and linear and angular accelerations in Gazebo.
The pose uses the Gazebo world frame, while velocities and accelerations use the body frame.
All covariance matrix elements are `0`.
To evaluate estimation errors, align the timestamps and frame origins with those of `odom`, then compare the corresponding fields.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/OdometryWithCovariance odom
	tobas_msgs/Odometry odom
		tobas_kdl_msgs/Frame frame  # The transformation from the global frame to the body frame
			tobas_kdl_msgs/Vector trans
				float64 x
				float64 y
				float64 z
			tobas_kdl_msgs/Rotation rot
				float64[9] data
		tobas_kdl_msgs/Twist twist  # The 6D twist expressed in the body frame
			tobas_kdl_msgs/Vector linear
				float64 x
				float64 y
				float64 z
			tobas_kdl_msgs/Vector angular
				float64 x
				float64 y
				float64 z
		tobas_kdl_msgs/Accel accel  # The 6D accel expressed in the body frame
			tobas_kdl_msgs/Vector linear
				float64 x
				float64 y
				float64 z
			tobas_kdl_msgs/Vector angular
				float64 x
				float64 y
				float64 z
	tobas_eigen_msgs/Matrix3d position_covariance     # [m^2]
		float64[9] data
	tobas_eigen_msgs/Matrix3d orientation_covariance  # [rad^2]
		float64[9] data
	tobas_eigen_msgs/Matrix3d velocity_covariance     # [m^2/s^2]
		float64[9] data
	tobas_eigen_msgs/Matrix3d gyro_covariance         # [rad^2/s^2]
		float64[9] data
```

#### gazebo/ground_truth/wind (tobas_msgs/Wind)

This topic reports the ground-truth wind velocity from Gazebo's wind model.
The `vel.x`, `vel.y`, and `vel.z` fields give the wind velocity components [m/s] along the global axes.
Gusts and turbulence can cause the instantaneous wind speed to differ from the mean speed returned by `gazebo/get_wind_parameters`.

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Vector vel  # [m/s]
	float64 x
	float64 y
	float64 z
```

## **Services**

Each service definition lists the request fields above `---` and the response fields below it.

---

### **Common**

These services are available on real hardware and in simulation.

#### set_arm (tobas_msgs/SetArm)

Use this service to arm or disarm all rotors.
Set `arming` to `true` to request arming or `false` to request disarming.
The controller rejects arming requests if it has not received the vehicle health status or if a pre-arm check fails.
Check `success` in the response and read `message` for the reason if the request fails.
Confirm the resulting state on the `arming` topic.

```txt
bool arming
---
bool success
string message
```

### **Gazebo**

These services are available only in Gazebo simulations.

#### gazebo/charge_battery (std_srvs/Empty)

This service restores the simulated battery to full charge.
The request and response have no fields.
After the call, check `voltage` on `gazebo/ground_truth/battery` for the terminal voltage.
Current flowing through the battery's internal resistance causes a voltage drop even at full charge.

```txt
---
```

#### gazebo/get_wind_parameters (tobas_gazebo_msgs/GetWindParams)

This service returns the current settings of Gazebo's wind model.
The `params.mean_speed` field gives the mean wind speed [m/s], and `params.direction` gives the direction the wind blows toward [rad].
In the world frame, `0` points along the positive X axis and π/2 rad points along the positive Y axis.

The `gust_speed_factor` field gives the maximum increase in wind speed as a fraction of the mean speed.
The `gust_duration` field gives the duration of each gust [s], and `gust_interval` gives the time [s] from the end of one gust to the start of the next.

```txt
---
tobas_gazebo_msgs/WindParams params
	float64 mean_speed         # [m/s]
	float64 direction          # [rad]
	float64 gust_speed_factor  # [-]
	float64 gust_duration      # [s]
	float64 gust_interval      # [s]
```

#### gazebo/set_wind_parameters (tobas_gazebo_msgs/SetWindParams)

Use this service to change the mean wind speed, direction, and gust settings in Gazebo.
Set `params.mean_speed` to a nonnegative speed [m/s] and `params.direction` to the direction the wind blows toward [rad].
For example, with a mean speed of 4 m/s and a `gust_speed_factor` of `0.5`, a gust adds up to 2 m/s.
For `gust_speed_factor`, `gust_duration`, and `gust_interval`, a value of zero or less leaves that setting unchanged.
Check `params` in the response to see which values took effect.

```txt
tobas_gazebo_msgs/WindParams params
	float64 mean_speed         # [m/s]
	float64 direction          # [rad]
	float64 gust_speed_factor  # [-]
	float64 gust_duration      # [s]
	float64 gust_interval      # [s]
---
bool success
tobas_gazebo_msgs/WindParams params
	float64 mean_speed         # [m/s]
	float64 direction          # [rad]
	float64 gust_speed_factor  # [-]
	float64 gust_duration      # [s]
	float64 gust_interval      # [s]
```

#### gazebo/get_tether_parameters (tobas_gazebo_msgs/GetTetherParams)

This service returns the settings of Gazebo's tether station.
The `params.maximum_length` field gives the maximum cable length [m].
The station applies the tension [N] specified by `params.tension` while the cable length is within this limit.
Beyond the limit, tension depends on how far and how quickly the cable stretches.

```txt
---
tobas_gazebo_msgs/TetherParams params
	float64 tension         # [N]
	float64 maximum_length  # [m]
```

#### gazebo/set_tether_parameters (tobas_gazebo_msgs/SetTetherParams)

Use this service to change the tension and maximum cable length at Gazebo's tether station.
Set `params.tension` to a nonnegative tension [N] and `params.maximum_length` to a positive length [m].
If the tension is valid but the maximum length is invalid, the station updates only the tension and returns `false` in `success`.
Check both values in the response's `params` field even when the request fails.

```txt
tobas_gazebo_msgs/TetherParams params
	float64 tension         # [N]
	float64 maximum_length  # [m]
---
bool success
tobas_gazebo_msgs/TetherParams params
	float64 tension         # [N]
	float64 maximum_length  # [m]
```

#### gazebo/attach_suspended_load (tobas_gazebo_msgs/AttachSuspendedLoad)

This service creates a box-shaped payload in Gazebo and suspends it from the aircraft by a cable.
Set `attachment_point` to the cable attachment position in the body frame [m].
Set `load_sx`, `load_sy`, and `load_sz` to the dimensions [m] along the payload's X, Y, and Z axes, respectively, and `load_mass` to its mass [kg].

Specify the cable length [m] in `cable_length`, Young's modulus [Pa] in `cable_young_modulus`, and cross-sectional area [m²] in `cable_cross_sectional_area`.
The payload dimensions, mass, and all three cable parameters must be positive.
If a payload is already attached, call `gazebo/detach_suspended_load` before attaching another one.

```txt
geometry_msgs/Vector3 attachment_point  # [m] Attachment point on the aircraft wrt. the local frame
	float64 x
	float64 y
	float64 z
float64 load_sx                         # [m]
float64 load_sy                         # [m]
float64 load_sz                         # [m]
float64 load_mass                       # [kg]
float64 cable_length                    # [m]
float64 cable_young_modulus             # [Pa]
float64 cable_cross_sectional_area      # [m^2]
---
bool success
string message
```

#### gazebo/detach_suspended_load (tobas_gazebo_msgs/DetachSuspendedLoad)

This service detaches the suspended payload from the aircraft in Gazebo.
The request has no fields.
On success, the cable disappears and no longer exerts tension on the aircraft or payload.
The detached payload remains in the simulation.
If the request fails, check `message` in the response for the reason.

```txt
---
bool success
string message
```

#### gazebo/break_rotor/${rotor_link_name} (std_srvs/Trigger)

This service simulates a failure of the specified electric rotor in Gazebo by setting the motor's throttle command to zero.
Replace `${rotor_link_name}` with the rotor's link name.
You can find it in the `link_name` field of the corresponding entry in `rotor_states`.
The service returns `true` in `success` even if the rotor has already failed.
Check `message` to see whether the rotor had already failed before the call.

```txt
---
bool success   # indicate successful run of triggered service
string message # informational, e.g. for error messages
```

## **Actions**

Each action definition lists the goal, result, and feedback fields in that order, separated by `---`.

---

### **Common**

These actions are available on real hardware and in simulation.

#### execute_mission (tobas_mission_msgs/ExecuteMission)

This action executes the entries in `mission.items` in order.
For each item, set `type` to the operation, such as takeoff, waypoint navigation, or landing.
Serialize the parameters for that operation into the byte array `data`.
See `tobas_mission_items` for the item types and parameter definitions.

Set `priority.data` in the goal to `NORMAL` for a regular mission or `DEFENSIVE` for a defensive mission.
The action server rejects a new goal if manual control is enabled or if the new mission has a lower priority than the current one.

The feedback field `current_command_index` identifies the active item, and the result field `last_command_index` identifies the last item processed.
Both indices start at `0` for the first entry in `mission.items`.
When the controller processes consecutive waypoints as a group, the feedback identifies the first waypoint in the group and the result identifies the last.

Check the final action status to determine whether the mission succeeded, was canceled, or was aborted.
For an aborted mission, inspect `error_code.data` and `error_message` for the reason.

| `error_code.data`    | Meaning                                                                                                 |
| -------------------- | ------------------------------------------------------------------------------------------------------- |
| `NO_ERROR`           | No error occurred.                                                                                      |
| `MISSION_SUPERSEDED` | A new mission replaced the current mission.                                                             |
| `MANUAL_OVERRIDE`    | The aircraft switched to manual control.                                                                |
| `ACCEPTANCE_TIMEOUT` | The aircraft failed to meet the waypoint or takeoff altitude acceptance criteria within the time limit. |
| `OTHER_ERROR`        | Another error occurred.                                                                                 |

```txt
# Goal
tobas_mission_msgs/Mission mission
	tobas_mission_msgs/MissionItem[] items
		uint8 type
		byte[] data
tobas_mission_msgs/Priority priority
	uint8 data
	uint8 NORMAL = 0
	uint8 DEFENSIVE = 1

---

# Result
tobas_mission_msgs/ErrorCode error_code
	int8 data
	int8 NO_ERROR = 0
	int8 MISSION_SUPERSEDED = -1
	int8 MANUAL_OVERRIDE = -2
	int8 ACCEPTANCE_TIMEOUT = -3
	int8 OTHER_ERROR = -4
string error_message
uint32 last_command_index

---

# Feedback
uint32 current_command_index
```

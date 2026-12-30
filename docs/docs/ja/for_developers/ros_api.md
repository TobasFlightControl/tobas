# ROS API

Tobas が提供する主要なトピック，サービス，アクションを説明します．
実機とシミュレーションで共通の API を種類ごとに紹介し，Gazebo 固有の API は [Simulation Only](#simulation-only) にまとめています．

利用できる API は機体の構成や起動するノードによって異なります．
実行時に`ros2 topic list`，`ros2 service list`，`ros2 action list`で確認してください．
外部端末から FC と通信する場合は，`remote_interface`名前空間で公開されている API を使用します．

## Topics

<!-- tobas_constants/ros.hpp の分類に合わせ，各セクション内は ROS のトピック名順に掲載． -->

トピックを用途ごとに分類し，各セクション内ではトピック名のアルファベット順に掲載しています．
外部の測定値や補正値を入力する場合は [External Input](#external-input)，
機体に目標位置や姿勢を指令する場合は [High-level Command](#high-level-command) を参照してください．

---

### Model

機体の構成と運動学モデルを確認できます．

#### drone (tobas_drone_msgs/Drone)

機体名，ジョイント，PWM チャンネル，推進系などの構成を配信します．
`prop_type`は推進系の種類，`has_fixed_wing`は固定翼の有無を表します．

```txt
string name
tobas_drone_msgs/JointConfig[] joints
tobas_drone_msgs/PwmConfig[] pwms
int8 prop_type
tobas_drone_msgs/ElectricPropulsionSystemConfig eprop
tobas_drone_msgs/IcePropulsionSystemConfig iprop
bool has_fixed_wing
tobas_drone_msgs/FixedWingConfig fixed_wing
uint32 num_sbus_channels
```

#### kdl_tree (tobas_kdl_msgs/Tree)

機体のリンクとジョイントの接続関係を運動学ツリーとして配信します．
`root_name`はルートリンクの名前，`segments`はツリーを構成する各セグメントの情報です．
`attach_load`や`detach_load`で荷重を変更すると，更新後のツリーが配信されます．

```txt
tobas_kdl_msgs/TreeElement[] segments
	tobas_kdl_msgs/Segment segment
	uint64 q_nr
	string parent_name
string root_name
```

### Sensor

機体に搭載されたセンサの測定値，機器の動作状況，RC レシーバからの入力を確認できます．

#### air_pressure (tobas_msgs/FluidPressure)

気圧センサで測定した大気圧 [Pa] を`pressure`に格納して配信します．
気圧を hPa で表示するには，`pressure`を 100 で割ります．
気圧センサを使用する設定では，状態推定器は初期化時の平均気圧を高度の基準にします．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 pressure  # [Pa]
```

#### battery (tobas_msgs/Battery)

バッテリーの端子電圧 [V] を`voltage`，電流 [A] を`current`に格納して配信します．
同じメッセージの電圧と電流を掛け合わせると，測定時点の電力 [W] を求められます．
Gazebo では測定ノイズを加えた値を配信します．
真値との比較には`gazebo/ground_truth/battery`を使用します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 voltage  # [V]
float64 current  # [A]
```

#### cpu (tobas_msgs/Cpu)

FC の CPU の動作周波数 [Hz]，温度 [degC]，負荷を配信します．
`load`は CPU が処理に費やした時間の割合で，例えば`0.75`は使用率 75% を表します．
実機では`temperature`と`load`にローパスフィルタを適用してから配信します．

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

#### engine_state (tobas_msgs/EngineState)

エンジンの回転速度 [rad/s]，燃料残量 [L]，油温 [degC] を配信します．
`speed`を毎分の回転数 [rpm] に換算するには，`speed`に 60 を掛けて 2π で割ります．
`fuel_quantity`は燃料の体積，`oil_temperature`はエンジンオイルの温度を表します．
Gazebo のエンジンモデルでは，燃料残量と油温は`NaN`になります．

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

#### gnss (tobas_msgs/Gnss)

GNSS による位置・速度の測定値と測位状態を配信します．
`fix_type`は測位種別，`num_satellites_used`は測位に使用した衛星数です．
状態推定器は`fix_type`が`FIX_3D`，`RTK_FLOAT`，`RTK_FIX`のいずれかのときに GNSS の測定値を使用します．

`latitude`と`longitude`は緯度・経度 [deg]，`height_wgs84`は WGS 84 楕円体からの高さ [m]，`height_msl`は平均海面からの高さ [m] です．
`ground_speed`は ENU 座標系での対地速度 [m/s] で，`x`，`y`，`z`はそれぞれ東，北，上向きの成分です．
`position_covariance`と`velocity_covariance`には，位置と速度の測定誤差の共分散行列が入ります．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id

# Fix Type
# Larger values mean better fixes. RTK_FLOAT and RTK_FIX are 3D fixes with an RTK solution.
# Dead reckoning and time-only fixes are regarded as NO_FIX.
uint8 fix_type
uint8 NO_FIX = 0
uint8 FIX_2D = 1
uint8 FIX_3D = 2
uint8 RTK_FLOAT = 3
uint8 RTK_FIX = 4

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

#### imu_filtered (tobas_msgs/Imu)

フィルタリング後の加速度，角速度，角加速度を`imu_raw`と同じ形式で配信します．
例えば，ロータの振動による影響を調べるには，`header.stamp`を基準に`imu_raw`と時刻を合わせて，同じ軸の`accel`や`gyro`を比較します．
状態推定器は`dgyro`を`odom`の角加速度に使用します．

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

#### imu_raw (tobas_msgs/Imu)

IMU の測定値をフィルタリング前に機体座標系で配信します．
`accel`は加速度 [m/s^2]，`gyro`は角速度 [rad/s]，`dgyro`は角速度の時間変化から求めた角加速度 [rad/s^2] です．
状態推定器は`accel`と`gyro`を使って機体の状態を更新します．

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

#### joint_states_2 (tobas_msgs/JointStateArray)

可動ジョイントの状態を`states`にまとめて配信します．
各要素の`name`でジョイントを識別し，`position`，`velocity`，`effort`で状態を確認します．

| ジョイント | `position` | `velocity`     | `effort`     |
| ---------- | ---------- | -------------- | ------------ |
| 回転       | 角度 [rad] | 角速度 [rad/s] | トルク [N·m] |
| 直動       | 変位 [m]   | 速度 [m/s]     | 力 [N]       |

実機で PWM 駆動のジョイントに位置を指令した場合は，`position`に位置指令値が入り，`velocity`と`effort`は`NaN`になります．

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

#### magnetic_field (tobas_msgs/MagneticField)

磁気センサで測定した 3 軸の磁場ベクトルを配信します．
`mag.x`，`mag.y`，`mag.z`は機体座標系の各軸に沿った無次元の成分です．
実機では，キャリブレーションで求めたハードアイアンとソフトアイアンの補正を適用した値を配信します．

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

#### rc_input (tobas_msgs/RCInput)

RC 入力を操縦用の値に変換して配信します．
`status`が`STATUS_OK`のとき，`roll`，`pitch`，`throttle`，`yaw`にはそれぞれ −1 から 1 の範囲に変換した操作量が入ります．
`mode`と`sub_mode`は飛行モード，`enable`は手動操縦の有効・無効，`kill`はキルスイッチ，`gpsw`は汎用スイッチの状態を表します．
フレームが欠落した場合は`STATUS_FRAME_LOST`，受信機がフェイルセーフを通知した場合は`STATUS_FAILSAFE`，S.BUS の受信がタイムアウトした場合は`STATUS_TIMEOUT`になります．
受信機がフレーム欠落とフェイルセーフを同時に通知した場合は`STATUS_FRAME_LOST`を優先します．
`STATUS_OK`以外のメッセージの操作量やスイッチの値は使用しないでください．

無線リンクの監視が有効な場合，最後の正常な RC 入力から 500 ms を超えると，次の定期チェックで通信断と判定します．
`STATUS_FRAME_LOST`と`STATUS_TIMEOUT`が交互に届く場合や，メッセージの配信自体が止まった場合も同じです．
`STATUS_FAILSAFE`を受信すると直ちに通信断と判定し，次の正常な RC 入力まで通信断の状態を維持します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id

uint8 status
uint8 STATUS_OK = 0
uint8 STATUS_FRAME_LOST = 1
uint8 STATUS_FAILSAFE = 2
uint8 STATUS_TIMEOUT = 3
uint8 STATUS_OTHER = 4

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

#### rotor_states (tobas_msgs/RotorStateArray)

各ロータの回転速度 [rad/s]，推力 [N]，通信状態を`states`にまとめて配信します．
確認したいロータのリンク名と`link_name`が一致する要素を参照します．
`status`が`NO_ERROR`なら正常で，`COMMUNICATION_FAILURE`なら通信に失敗しています．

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

#### sbus (tobas_msgs/Sbus)

RC レシーバから受信した S.BUS のチャンネル値と受信状態を配信します．
`periods[0]`から`periods[15]`が CH1 から CH16 に対応し，`ch17`と`ch18`はオン・オフを表します．
`frame_lost`はフレームの欠落，`failsafe`はレシーバのフェイルセーフ状態を示します．
送信機の操作を操縦用の値に変換した結果は，`rc_input`で確認できます．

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

### State

機体の推定状態，制御器の目標値，着陸判定などを確認できます．

#### arming (tobas_msgs/Arming)

ロータの現在のアーム状態を配信します．
`data`が`true`ならアーム状態，`false`ならディスアーム状態です．
`set_arm`で状態の変更を要求した後や，自動ディスアームが働いたときに，このトピックで現在の状態を確認できます．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
bool data
```

#### disturbance_force (tobas_kdl_msgs/WrenchStamped)

外乱オブザーバが推定した機体に作用する外力とトルクを配信します．
`wrench.force`はグローバル座標系での力 [N]，`wrench.torque`は機体座標系でのトルク [N·m] です．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Wrench wrench
	tobas_kdl_msgs/Vector force
		float64 x
		float64 y
		float64 z
	tobas_kdl_msgs/Vector torque
		float64 x
		float64 y
		float64 z
```

#### gnss_origin (tobas_msgs/GeodeticCoordinates)

状態推定器が GNSS の測位結果を機体の位置に変換するときの基準点を配信します．
`latitude`と`longitude`は緯度・経度 [deg]，`altitude`は平均海面からの高さ [m] です．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id

float64 latitude   # [deg]
float64 longitude  # [deg]
float64 altitude   # [m]
```

#### magnetic_field_ref (tobas_msgs/MagneticField)

状態推定器が使用する地磁気の基準ベクトルをグローバル座標系で配信します．
`magnetic_field`の測定値と比較するときは，機体の姿勢を使って両者の座標系をそろえてください．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Vector mag
	float64 x
	float64 y
	float64 z
```

#### odom (tobas_msgs/OdometryWithCovarianceStamped)

状態推定器が推定した機体の位置・姿勢，並進速度・角速度，並進加速度・角加速度を配信します．
`odom.odom.frame.trans`はグローバル座標系での機体原点の位置 [m]，`odom.odom.frame.rot.data`は機体座標系からグローバル座標系への回転行列です．
`odom.odom.twist`と`odom.odom.accel`は機体座標系で表し，`linear`に並進成分，`angular`に回転成分が入ります．

位置，姿勢，並進速度，角速度の推定誤差には，それぞれ 3 × 3 の共分散行列が対応します．
各行列の`data[0]`，`data[4]`，`data[8]`は，それぞれ X，Y，Z 軸の成分の分散です．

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

#### rosbag_state (tobas_msgs/RosbagState)

rosbag の記録状態を配信します．
`recording`が`true`のときは，`file_path`で保存先，`duration`で記録時間，`message_count`で記録済みのメッセージ数を確認できます．
`file_size`と`available_size`は記録サイズと空き容量をバイト単位で表します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
bool recording
string file_path
builtin_interfaces/Duration duration
	int32 sec
	uint32 nanosec
uint64 file_size
uint64 available_size
uint64 message_count
```

#### trajectory_setpoint (tobas_msgs/OdometryStamped)

制御器が現在追従している位置・姿勢，速度，加速度の目標値を配信します．
`odom.frame`はグローバル座標系，`odom.twist`と`odom.accel`は機体座標系で表します．
位置の追従誤差を調べるには，このトピックの`odom.frame.trans`と`odom`トピックの`odom.odom.frame.trans`を同じ時刻で比較します．
制御対象外の成分には`NaN`が入ります．
例えば，姿勢とスロットルを指令しているときは，目標位置と目標並進速度が`NaN`になります．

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

### Diagnostics

各ノードからの通知や機体の健全性に関する判定結果を確認できます．

#### message (tobas_msgs/Message)

各ノードが発行した通知や警告，エラーを配信します．
`level`は重要度，`name`は発行元のノード名，`message`はメッセージ本文です．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
uint8 level
string name
string message
uint8 LEVEL_DEBUG = 0
uint8 LEVEL_INFO = 1
uint8 LEVEL_WARN = 2
uint8 LEVEL_ERROR = 3
uint8 LEVEL_FATAL = 4
```

#### rotor_liveliness (tobas_msgs/RotorLivelinessArray)

ロータごとに通信状態から判定した稼働状況を配信します．
`data`の各要素の`link_name`でロータを識別し，`alive`で判定結果を確認します．
個々の受信データの通信状態は`rotor_states`の`status`で確認できます．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/RotorLiveliness[] data
	string link_name
	bool alive
```

#### vehicle_health (tobas_msgs/VehicleHealth)

機体の健全性に関する総合判定を`ok`に，各チェック項目の判定結果を個別のフィールドに格納して配信します．
各項目の値は`PASSED`（合格），`FAILED`（不合格），`IGNORED`（判定対象外），`UNKNOWN`（不明）のいずれかです．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
bool ok
uint8 realtime_compliance
uint8 battery_voltage
uint8 cpu_temperature
uint8 radio_link
uint8 rotor_links
uint8 attitude_level
uint8 gnss_fix
uint8 position_stability
uint8 horizontal_position_accuracy
uint8 vertical_position_accuracy
uint8 attitude_accuracy
uint8 heading_accuracy
uint8 mag_offset
uint8 mag_alignment
uint8 vibration_level
uint8 user_defined_condition
uint8 PASSED = 0
uint8 FAILED = 1
uint8 IGNORED = 2
uint8 UNKNOWN = 3
```

#### vibration_level (tobas_msgs/VibrationLevel)

`imu_raw`の加速度から求めた機体の振動レベル [m/s^2] を配信します．
`data.x`，`data.y`，`data.z`は各軸の加速度の高周波成分から求めた実効値の近似値です．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Vector data
	float64 x
	float64 y
	float64 z
```

### Timing

制御の遅延や IMU のサンプリング間隔を確認できます．
どちらのトピックも，経過時間の整数秒を`data.sec`に，1 秒未満の部分をナノ秒単位で`data.nanosec`に格納します．

#### control_latency (tobas_msgs/Latency)

実機で推進系の指令を処理したときの遅延時間を配信します．
`data`は指令の`header.stamp`から遅延を計測した時刻までの経過時間です．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
builtin_interfaces/Duration data
	int32 sec
	uint32 nanosec
```

#### imu_sampling_time (tobas_msgs/Latency)

IMU のサンプリング間隔を配信します．
`header.stamp`は今回の測定時刻，`data`は前回の測定からの経過時間です．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
builtin_interfaces/Duration data
	int32 sec
	uint32 nanosec
```

### Communication

ハートビートの送受信と接続状態の確認に使用します．

#### heartbeat (tobas_msgs/Heartbeat)

通信相手が接続状態を確認できるように，ハートビートを周期的に配信します．
`sequence_number`は送信するたびに 1 ずつ増加します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
uint64 sequence_number
```

#### remote_connection (tobas_msgs/RemoteConnection)

ハートビートの受信状況に基づいて通信相手との接続状態を配信します．
`heartbeat`を受信すると`data`が`true`になり，設定したタイムアウト時間内に次のメッセージを受信しないと`false`になります．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
bool data
```

### External Input

ユーザーのプログラムから状態推定器，飛行制御器，ヘルスモニタにデータを入力します．

#### additional_acceleration (tobas_kdl_msgs/AccelStamped)

平面ロータ配置のマルチコプターで，`command/pos_vel_acc_yaw`に基づいて位置制御器が計算した目標並進加速度に，外部からの加速度を加算します．
Setup Assistant で`Use Additional Acceleration`を有効にします．
外部端末からは`remote_interface/additional_acceleration`に配信します．

`accel.linear`にグローバル座標系での加速度 [m/s^2] を指定します．
`accel.angular`は使用しません．
位置制御中は最後に受信した値が引き続き加算されるため，加算を終了するときは`accel.linear`の全成分に`0`を指定して配信してください．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Accel accel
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

モーションキャプチャなどで測定した機体の位置・姿勢を状態推定器に入力します．
外部端末からは`remote_interface/external_pose`に配信します．

Setup Assistant の`State Estimator`で`Use GNSS`を無効にし，`Use External Pose`を有効にします．
外部計測システムの方位を基準にする場合は，コンパス（`Use Magnetometer`）も無効にすることを推奨します．
GNSS が無効な場合，状態推定器は初期姿勢のヨー角を 0 として地磁気の基準を設定します．
この方位基準が外部計測システムの方位基準と異なると，コンパスと`external_pose`によるヨー角の補正が競合します．

`header.stamp`には測定時刻を設定します．
`frame.frame.trans`にはグローバル座標系での IMU の位置 [m] を，`frame.frame.rot.data`には機体座標系からグローバル座標系への回転行列を設定します．
`frame.covariance.data`には位置誤差 [m] の 3 成分，姿勢誤差 [rad] の 3 成分の順で構成した 6 × 6 の共分散行列を設定します．
回転行列と共分散行列の要素は行優先で格納します．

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

#### user_defined_health_status (tobas_msgs/UserDefinedHealthStatus)

ユーザーが定義したチェック項目の判定結果を機体のヘルスモニタに入力します．
Setup Assistant の`Fail-Safe`で`Check user-defined condition`を有効にします．
`check_user_defined_condition`が有効な場合，`data`の値が`vehicle_health`の`user_defined_condition`に反映されます．
判定値には`tobas_msgs/VehicleHealth`の定数を使用します．
メッセージを受信していない場合や判定値が`PASSED`以外の場合は，総合判定の`ok`が`false`になります．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
uint8 data
```

### Low-level Command

推進系や PWM 出力に対する指令を扱います．
機体の位置や姿勢を指定する場合は，[High-level Command](#high-level-command) を参照してください．

#### command/ice_propulsion_system (tobas_msgs/IcePropulsionSystemCommand)

エンジンのスロットルと各プロペラのピッチ角をまとめて指令します．
`engine_throttle`にスロットルを，`pitch_angles`の各要素にロータのリンク名とピッチ角 [rad] を指定します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 engine_throttle
tobas_msgs/PropellerPitchAngle[] pitch_angles
	string link_name
	float64 angle
```

#### command/pwm_periods (tobas_msgs/PwmArray)

PWM の出力チャンネルごとにパルス幅を指令します．
`pwms`の各要素の`channel`にチャンネル番号を，`period`にパルス幅 [µs] を指定します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/Pwm[] pwms
	uint8 channel
	uint16 period
```

#### command/rotor_speeds (tobas_msgs/RotorSpeedArray)

電動ロータごとの目標回転速度を指令します．
`speeds`の各要素の`link_name`にロータのリンク名を，`speed`に回転速度 [rad/s] を指定します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/RotorSpeed[] speeds
	string link_name
	float64 speed
```

#### command/rotor_thrusts (tobas_msgs/RotorThrustArray)

飛行制御器からロータ制御器に各ロータの目標推力を指令します．
`thrusts`の各要素の`link_name`にロータのリンク名を，`thrust`に推力 [N] を指定します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/RotorThrust[] thrusts
	string link_name
	float64 thrust
```

### High-level Command

指令トピックに目標値を配信すると，機体の動きを制御できます．
機体の制御器が購読するトピックは，Setup Assistant の機体タイプによって異なります．
利用できる指令は飛行モードにも依存します．
実行時には`ros2 topic info`で対象トピックの購読状況を確認できます．
次の表ではトピック名の先頭の`command/`を省略しています．
例えば，平面ロータ配置の機体に位置とヨー角を指令する場合は，`command/pos_vel_acc_yaw`を使用します．

| 機体タイプ                                      | 指令対象   | トピック                                                                                                                                                                                                                                                                                                                                                                |
| ----------------------------------------------- | ---------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Planar Multicopter                              | 並進と回転 | [`accel_yaw`](#commandaccel_yaw-tobas_command_msgsaccelyaw)，[`angle_throttle`](#commandangle_throttle-tobas_command_msgsanglethrottle)，[`pos_vel_acc_yaw`](#commandpos_vel_acc_yaw-tobas_command_msgsposvelaccyaw)，[`rate_throttle`](#commandrate_throttle-tobas_command_msgsratethrottle)                                                                           |
| Y-Axis Tilt Multicopter                         | 並進と回転 | [`accel_pitch_yaw`](#commandaccel_pitch_yaw-tobas_command_msgsaccelpitchyaw)，[`angle_throttle_vector`](#commandangle_throttle_vector-tobas_command_msgsanglethrottlevector)，[`pos_vel_acc_pitch_yaw`](#commandpos_vel_acc_pitch_yaw-tobas_command_msgsposvelaccpitchyaw)，[`rate_throttle_vector`](#commandrate_throttle_vector-tobas_command_msgsratethrottlevector) |
| Non-Planar Multicopter，Random Tilt Multicopter | 並進       | [`accel`](#commandaccel-tobas_command_msgsaccel)，[`pos_vel_acc`](#commandpos_vel_acc-tobas_command_msgsposvelacc)                                                                                                                                                                                                                                                      |
| Non-Planar Multicopter，Random Tilt Multicopter | 回転       | [`angle`](#commandangle-tobas_command_msgsangle)，[`rate`](#commandrate-tobas_command_msgsrate)                                                                                                                                                                                                                                                                         |
| Fixed Wing                                      | 速度と姿勢 | [`speed_roll_delta_pitch`](#commandspeed_roll_delta_pitch-tobas_command_msgsspeedrolldeltapitch)                                                                                                                                                                                                                                                                        |

並進と回転を独立に制御する機体では，それぞれの行から 1 つずつ選んで組み合わせます．

`priority`を持つ指令では，`priority.data`に優先度を指定します．
優先度は通常指令の`NORMAL`，防御的な指令の`DEFENSIVE`，手動指令の`MANUAL`の順に高くなります．
制御器は，直前に受け付けた指令と同じか，それより高い優先度の指令を受け付けます．
最後に指令を受け付けてから 200 ms を超えると，より低い優先度の指令も受け付けます．

#### command/accel (tobas_command_msgs/Accel)

グローバル座標系での目標並進加速度 [m/s^2] を`accel.x`，`accel.y`，`accel.z`に指定します．
この指令を受け付けると，制御器は位置・速度の追従を終了し，指定した加速度を使用します．
機体の回転は`command/angle`または`command/rate`で別途指令します．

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

#### command/accel_pitch_yaw (tobas_command_msgs/AccelPitchYaw)

グローバル座標系での目標並進加速度 [m/s^2] と目標ピッチ角・ヨー角 [rad] を指令します．
`accel`に各軸方向の加速度を，`pitch`と`yaw`にそれぞれの目標角度を指定します．
Y 軸チルト機の制御器が，これらの値から目標ロール角と機体の X，Z 軸方向の推力を計算します．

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

#### command/accel_yaw (tobas_command_msgs/AccelYaw)

グローバル座標系での目標並進加速度 [m/s^2] を`accel`に，目標ヨー角 [rad] を`yaw`に指定します．
制御器は指定された加速度を実現するために，目標ロール角，ピッチ角，推力を計算します．
機体の向きを保ったまま加速方向を変える場合は，`yaw`を一定にして`accel`を変更します．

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

#### command/angle (tobas_command_msgs/Angle)

グローバル座標系に対する目標姿勢をオイラー角 [rad] で指令します．
`angle.roll`，`angle.pitch`，`angle.yaw`にそれぞれ目標ロール角，ピッチ角，ヨー角を指定します．
例えば，並進軌道に沿って移動しながら機体の姿勢を一定に保つには，`command/pos_vel_acc`と組み合わせて使います．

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

グローバル座標系に対する目標姿勢とスロットルを同時に指令します．
`angle`にロール・ピッチ・ヨー [rad] を，`throttle`に最大推力に対する目標推力の比率を 0 から 1 の範囲で指定します．
ロール角またはピッチ角の絶対値が π/2 [rad] を超えると，制御器はこの指令を受け付けません．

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

Y 軸チルト機で，目標姿勢と推力の大きさ・方向を同時に指令します．
`angle`にグローバル座標系に対するロール・ピッチ・ヨー [rad] を，`throttle`に 0 から 1 の値を指定します．
`thrust_angle`には機体の Z 軸正方向から X 軸正方向に向かう角度 [rad] を指定します．
例えば，`angle`と`throttle`を一定にしたまま`thrust_angle`を変えると，機体に対する目標推力の向きだけを変えられます．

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

#### command/pos_vel_acc (tobas_command_msgs/PosVelAcc)

グローバル座標系での目標位置 [m]，速度 [m/s]，加速度 [m/s^2] をまとめて指令します．
軌道に追従させる場合は，同じ時刻の軌道上の位置を`pos`に，そのときの速度を`vel`に，加速度を`acc`に指定します．
制御器は位置と速度の偏差に応じて`acc`を補正します．
機体の回転は`command/angle`または`command/rate`で別途指令します．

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

#### command/pos_vel_acc_pitch_yaw (tobas_command_msgs/PosVelAccPitchYaw)

グローバル座標系での目標位置 [m]，速度 [m/s]，加速度 [m/s^2] と目標ピッチ角・ヨー角 [rad] を指令します．
`pos`，`vel`，`acc`に並進軌道の目標値を，`pitch`と`yaw`に目標角度を指定します．
例えば，Y 軸チルト機で機首の傾きと向きを保ちながら移動する場合は，`pitch`と`yaw`を一定にして並進軌道を更新します．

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

#### command/pos_vel_acc_yaw (tobas_command_msgs/PosVelAccYaw)

グローバル座標系での目標位置 [m]，速度 [m/s]，加速度 [m/s^2] と目標ヨー角 [rad] を指令します．
`pos`，`vel`，`acc`に並進軌道の目標値を，`yaw`に機体の向きを指定します．
例えば，一点にとどまって機体の向きを変える場合は，`pos`を固定し，`vel`と`acc`の各成分を`0`にして`yaw`を変化させます．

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

#### command/rate (tobas_command_msgs/Rate)

機体座標系の各軸まわりの目標角速度 [rad/s] を指令します．
`rate.x`，`rate.y`，`rate.z`はそれぞれ X，Y，Z 軸まわりの角速度です．
この指令を受け付けると，制御器は姿勢角の追従を終了し，指定した角速度に追従します．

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

機体座標系の目標角速度 [rad/s] とスロットルを同時に指令します．
`rate`に 3 軸まわりの角速度を，`throttle`に最大推力に対する目標推力の比率を 0 から 1 の範囲で指定します．
例えば，`rate`の全成分を`0`にすると，各軸まわりの回転を止めることが目標になります．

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

Y 軸チルト機で，機体の目標角速度と推力の大きさ・方向を同時に指令します．
`rate`に機体座標系の目標角速度 [rad/s] を，`throttle`に 0 から 1 の値を指定します．
`thrust_angle`は機体の Z 軸正方向を基準とした推力の角度 [rad] です．
機体の X 軸正方向に推力を傾ける向きを正とします．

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

#### command/speed_roll_delta_pitch (tobas_command_msgs/SpeedRollDeltaPitch)

固定翼機の目標速度 [m/s]，ロール角 [rad]，トリム姿勢からのピッチ角の差分 [rad] を指令します．
`speed`には目標速度を，`roll`には目標ロール角を指定します．
`delta_pitch`はトリム時のピッチ角を基準とするため，`0`を指定するとトリム時のピッチ角が目標になります．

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

### Joint Command

ジョイントに指令する場合は，各ジョイントの制御方式に合わせて[`command/joint_efforts`](#commandjoint_efforts-tobas_msgsjointcommandarray)，[`command/joint_positions`](#commandjoint_positions-tobas_msgsjointcommandarray)，[`command/joint_velocities`](#commandjoint_velocities-tobas_msgsjointcommandarray)を使い分けます．

#### command/joint_efforts (tobas_msgs/JointCommandArray)

ジョイントに加えるトルクまたは力を指令します．
`commands`の各要素の`name`にジョイント名を，`data`に回転ジョイントのトルク [N·m] または直動ジョイントの力 [N] を指定します．
指令に対するジョイントの動きは，`joint_states_2`の同じ`name`を持つ要素の`position`や`velocity`で確認できます．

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

#### command/joint_positions (tobas_msgs/JointCommandArray)

位置制御を行うジョイントの目標位置を指令します．
`commands`の各要素の`name`にジョイント名を，`data`に回転ジョイントの角度 [rad] または直動ジョイントの変位 [m] を指定します．
複数のジョイントに同時に指令する場合は，ジョイントごとに要素を追加します．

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

速度制御を行うジョイントの目標速度を指令します．
`commands`の各要素の`name`にジョイント名を，`data`に回転ジョイントの角速度 [rad/s] または直動ジョイントの速度 [m/s] を指定します．
例えば，回転ジョイントを正方向に毎秒 1 回転させる場合は，`data`に 2π [rad/s] を指定します．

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

### Manipulation

ジョイントやリンクの目標状態を入力すると，各制御器が[ジョイント指令](#joint-command)を生成します．
同じ制御器にジョイントとリンクの両方の目標状態を送信した場合は，後から受信した方を使用します．
リンクの目標状態を指定する場合は，`header.frame_id`に基準座標系を指定します．

#### joint_effort_controller/target_joint_states (tobas_msgs/JointStateArray)

ジョイントごとの目標位置と目標速度を`position`と`velocity`に指定します．
制御器は目標値と現在値の偏差に基づいて指令を計算し，`effort`をフィードフォワード項として加えます．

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

#### joint_effort_controller/target_link_states (tobas_msgs/LinkStateArray)

各リンクの目標位置・姿勢を`frame`に，目標速度を`twist`に指定します．
制御器は`accel`と`wrench`も使ってジョイントに加える力やトルクを計算します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/LinkState[] states
	string name
	tobas_kdl_msgs/Frame frame
	tobas_kdl_msgs/Twist twist
	tobas_kdl_msgs/Accel accel
	tobas_kdl_msgs/Wrench wrench
```

#### joint_position_controller/target_joint_states (tobas_msgs/JointStateArray)

`states`の各要素の`name`にジョイント名を，`position`に目標位置を指定します．
制御器は指定された位置を`command/joint_positions`に出力します．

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

#### joint_position_controller/target_link_states (tobas_msgs/LinkStateArray)

リンクの目標位置・姿勢からジョイントの目標位置を求めるためのトピックです．
現在の位置制御器ではこの処理は未実装です．
ジョイントの目標位置は`joint_position_controller/target_joint_states`で指定してください．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/LinkState[] states
	string name
	tobas_kdl_msgs/Frame frame
	tobas_kdl_msgs/Twist twist
	tobas_kdl_msgs/Accel accel
	tobas_kdl_msgs/Wrench wrench
```

#### joint_velocity_controller/target_joint_states (tobas_msgs/JointStateArray)

`states`の各要素の`name`にジョイント名を，`position`に目標位置を指定します．
制御器は現在位置と目標位置の偏差から目標速度を計算し，`command/joint_velocities`に出力します．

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

#### joint_velocity_controller/target_link_states (tobas_msgs/LinkStateArray)

`states`の各要素の`name`にリンク名を，`frame`に目標位置・姿勢を指定します．
制御器は指定されたリンクを目標位置・姿勢に近づけるためのジョイント速度を計算します．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_msgs/LinkState[] states
	string name
	tobas_kdl_msgs/Frame frame
	tobas_kdl_msgs/Twist twist
	tobas_kdl_msgs/Accel accel
	tobas_kdl_msgs/Wrench wrench
```

### Feedback

状態推定器や制御器の内部で計算した値を確認するためのトピックです．

#### feedback/fixed_wing_controller (tobas_debug_msgs/FixedWingControllerFeedback)

固定翼機のトリム状態と，推力や舵角のトリム値からの変化量を記録するためのトピックです．
現在の固定翼機の制御器はこのトピックを配信していません．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
float64 trim_u
float64 trim_alpha
float64[] trim_thrusts
float64[] trim_deflections
float64[] delta_thrusts
float64[] delta_deflections
```

#### feedback/multirotor_controller (tobas_debug_msgs/MulticopterControllerFeedback)

マルチコプターの制御器が内部で保持する偏差の積分値を配信します．
`position_integral_error`は位置，`angle_integral_error`は姿勢の偏差の積分値です．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_kdl_msgs/Vector position_integral_error
	float64 x
	float64 y
	float64 z
tobas_kdl_msgs/Vector angle_integral_error
	float64 x
	float64 y
	float64 z
```

#### feedback/observer (tobas_debug_msgs/ObserverFeedback)

状態推定器の内部状態と推定誤差の共分散を配信します．
`accel_bias`と`gyro_bias`で IMU のバイアス推定値を，`gnss_anomaly_score`で GNSS の異常度を確認できます．

```txt
std_msgs/Header header
	builtin_interfaces/Time stamp
		int32 sec
		uint32 nanosec
	string frame_id
tobas_eigen_msgs/Vector3d position
	float64[3] data
tobas_eigen_msgs/Vector3d velocity
	float64[3] data
tobas_eigen_msgs/Vector4d hamilton
	float64[4] data
tobas_eigen_msgs/Vector3d accel_bias
	float64[3] data
tobas_eigen_msgs/Vector3d gyro_bias
	float64[3] data
tobas_eigen_msgs/Vector3d mag_hard_bias
	float64[3] data
tobas_eigen_msgs/Matrix3d mag_soft_bias
	float64[9] data
float64 baro_alt_bias
float64 gravity
tobas_eigen_msgs/Matrix3d position_cov
	float64[9] data
tobas_eigen_msgs/Matrix3d velocity_cov
	float64[9] data
tobas_eigen_msgs/Matrix3d rotation_cov
	float64[9] data
tobas_eigen_msgs/Matrix3d accel_bias_cov
	float64[9] data
tobas_eigen_msgs/Matrix3d gyro_bias_cov
	float64[9] data
tobas_eigen_msgs/Matrix3d mag_hard_bias_cov
	float64[9] data
tobas_eigen_msgs/Matrix6d mag_soft_bias_cov
	float64[36] data
float64 baro_alt_bias_var
float64 gravity_var
float64 gnss_anomaly_score
```

## Services

各サービスの定義では，`---`の上にリクエスト，下にレスポンスのフィールドを示します．

---

### set_arm (tobas_msgs/SetArm)

全ロータのアーム状態の変更を要求します．
リクエストの`arming`に`true`を指定するとアーム，`false`を指定するとディスアームを要求します．
機体の健全性に関する情報をまだ受信していない場合や，アーム前のチェックに失敗した場合は，アーム要求が拒否されます．
レスポンスの`success`で処理の成否を，失敗時は`message`で理由を確認できます．
変更後の状態は`arming`トピックで確認できます．

```txt
bool arming
---
bool success
string message
```

### attach_load (tobas_msgs/AttachLoad)

機体の運動学ツリーに荷重を追加し，指定した親リンクに固定ジョイントで接続します．
`load_id`には荷重の識別子を，`parent_link`には既存のリンク名を指定します．
空の識別子や取り付け済みの荷重と同じ識別子は使用できません．
取り外すときにも同じ`load_id`を使用します．

`inertia.mass`には質量 [kg] を，`inertia.cog`には親リンク原点から見た重心位置 [m] を指定します．
`inertia.i_cog.data`には重心まわりの慣性テンソル [kg·m^2] の 9 成分を行優先で格納します．
重心位置と慣性テンソルは親リンク座標系で表します．

成功すると，更新後のツリーを`kdl_tree`トピックに配信します．
失敗すると`success`が`false`になり，`message`に理由が入ります．
Gazebo 上に荷物のモデルを生成して固定する場合は，別途`gazebo/attach_fixed_load`を使用します．

```txt
# Attach a load to the robot's kinematic tree with a fixed joint.

# Non-empty identifier that must be unique among currently attached loads.
string load_id

# Name of the existing link to which the load is attached.
string parent_link

# Load inertia expressed in the parent link frame:
# mass [kg], center of gravity relative to the parent link origin [m],
# and rotational inertia about the center of gravity [kg * m^2].
tobas_kdl_msgs/RigidBodyInertia inertia
	float64 mass                            # [kg]
	tobas_kdl_msgs/Vector cog               # [m]
		float64 x
		float64 y
		float64 z
	tobas_kdl_msgs/RotationalInertia i_cog  # [kg * m^2]
		float64[9] data  # [kg * m^2]
---
# True if the load was attached successfully.
bool success

# Error description on failure; empty on success.
string message
```

### detach_load (tobas_msgs/DetachLoad)

`attach_load`で追加した荷重を機体の運動学ツリーから削除します．
`load_id`には取り付け時と同じ識別子を指定します．
成功すると，更新後のツリーを`kdl_tree`トピックに配信し，削除した荷重の識別子を再利用できるようになります．
指定した荷重が取り付けられていない場合などは，`success`が`false`になり，`message`に理由が入ります．
Gazebo 上の固定荷物を取り外す場合は，別途`gazebo/detach_fixed_load`を使用します．

```txt
# Detach a previously attached load from the robot's kinematic tree.

# Identifier specified in the corresponding AttachLoad request.
string load_id
---
# True if the load was detached successfully.
bool success

# Error description on failure; empty on success.
string message
```

## Actions

各アクションの定義では，`---`で区切ってゴール，結果，フィードバックの順にフィールドを示します．

---

### execute_mission (tobas_mission_msgs/ExecuteMission)

`mission.items`に指定したミッション項目を先頭から順番に実行します．
各項目の`type`に離陸，ウェイポイント，着陸などの種類を指定します．
`data`には，その種類に対応するパラメータをバイト列に変換して格納します．
項目の種類とパラメータの定義は`tobas_mission_items`を参照してください．

通常のミッションではゴールの`priority.data`に`NORMAL`を，防御的なミッションでは`DEFENSIVE`を指定します．
手動操縦が有効な場合や，実行中のミッションより優先度が低い場合は，新しいゴールが拒否されます．

実行中の項目はフィードバックの`current_command_index`で，最後に処理した項目は結果の`last_command_index`で確認できます．
どちらも`mission.items`の先頭を`0`とするインデックスです．
連続するウェイポイントをまとめて実行する場合，フィードバックにはその区間の先頭，結果にはその区間の末尾のインデックスが入ります．

実行後は，まずアクションの終了状態で成功，キャンセル，中断を区別します．
中断された場合は，`error_code.data`と`error_message`で理由を確認できます．

| `error_code.data`    | 意味                                                                 |
| -------------------- | -------------------------------------------------------------------- |
| `NO_ERROR`           | エラーはありません．                                                 |
| `MISSION_SUPERSEDED` | 新しいミッションに切り替わりました．                                 |
| `MANUAL_OVERRIDE`    | 手動操縦に切り替わりました．                                         |
| `ACCEPTANCE_TIMEOUT` | 制限時間内にウェイポイントや離陸高度の到達条件を満たせませんでした． |
| `OTHER_ERROR`        | その他のエラーが発生しました．                                       |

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

## Simulation Only

このセクションのトピックとサービスは，Gazebo でのシミュレーション時にのみ使用できます．

---

### Topics

<!-- Gazebo 固有のトピックは tobas_gazebo_common/constants.hpp を参照． -->

#### gazebo/ground_truth/battery (tobas_msgs/Battery)

Gazebo のバッテリーモデルが計算した端子電圧 [V] と電流 [A] の真値を配信します．
`current`は各ロータが消費する電流の合計で，`voltage`は内部抵抗による電圧降下を考慮した値です．
`battery`と比較すると，測定ノイズが電圧や電流に与える影響を確認できます．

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

Gazebo 上の機体の位置・姿勢，並進速度・角速度，並進加速度・角加速度の真値を配信します．
位置・姿勢は Gazebo のワールド座標系，速度・加速度は機体座標系で表します．
各共分散行列の要素はすべて`0`です．
状態推定器の誤差を調べるには，`odom`と時刻や座標系の原点を合わせて，同じフィールドの値を比較します．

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

Gazebo の風モデルが生成した風速ベクトルの真値を配信します．
`vel.x`，`vel.y`，`vel.z`はグローバル座標系の各軸方向の風速 [m/s] です．
平均風に突風と乱流の成分が加わるため，瞬間的な風速は`gazebo/get_wind_parameters`で取得した平均風速と異なる場合があります．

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

### Services

#### gazebo/charge_battery (std_srvs/Empty)

Gazebo のバッテリーの残量を満充電時の容量に戻します．
リクエストとレスポンスにフィールドはありません．
呼び出し後の端子電圧は`gazebo/ground_truth/battery`の`voltage`で確認できます．
電流が流れている場合は，満充電でも内部抵抗による電圧降下が生じます．

```txt
---
```

#### gazebo/lose_gnss_fix (std_srvs/Trigger)

Gazebo で GNSS の測位が失われた状態を再現します．
呼び出し後も`gnss`トピックの配信は続きますが，シミュレーションを再起動するまで`fix_type`は`NO_FIX`になります．
すでに測位不能の場合も`success`は`true`になり，`message`で呼び出し前の状態を確認できます．

```txt
---
bool success   # indicate successful run of triggered service
string message # informational, e.g. for error messages
```

#### gazebo/break_rotor/${rotor_link_name} (std_srvs/Trigger)

Gazebo 上で指定した電動ロータの故障を再現し，モータへのスロットル指令をゼロにします．
`${rotor_link_name}`を対象ロータのリンク名に置き換えて呼び出します．
リンク名は`rotor_states`の各要素の`link_name`で確認できます．
すでに故障している場合も`success`は`true`になり，`message`で呼び出し前の状態を確認できます．

```txt
---
bool success   # indicate successful run of triggered service
string message # informational, e.g. for error messages
```

#### gazebo/get_wind_parameters (tobas_gazebo_msgs/GetWindParams)

Gazebo の風モデルの現在の設定を取得します．
`params.mean_speed`は平均風速 [m/s]，`params.direction`は風が吹いていく方向 [rad] です．
風向はワールド座標系の X 軸正方向を`0`とし，Y 軸正方向を π/2 [rad] とします．
`gust_speed_factor`は平均風速に対する突風の最大増分の倍率，`gust_duration`は突風の継続時間 [s]，`gust_interval`は突風が終わってから次の突風が始まるまでの時間 [s] です．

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

Gazebo の風モデルの平均風速，風向，突風の設定を変更します．
`params.mean_speed`には 0 以上の風速 [m/s] を，`params.direction`には風が吹いていく方向 [rad] を指定します．
例えば，平均風速が 4 m/s で`gust_speed_factor`が`0.5`の場合，突風による風速の増分は最大 2 m/s です．
`gust_speed_factor`，`gust_duration`，`gust_interval`のうち，0 以下の値を指定した項目は変更されません．
レスポンスの`params`で各項目に反映された値を確認してください．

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

Gazebo のテザーステーションの設定を取得します．
`params.tension`はケーブルの長さが上限以内のときに加える張力 [N]，`params.maximum_length`はケーブルの最大長 [m] です．
最大長を超えると，ケーブルの伸びと伸びる速さに応じて張力が変化します．

```txt
---
tobas_gazebo_msgs/TetherParams params
	float64 tension         # [N]
	float64 maximum_length  # [m]
```

#### gazebo/set_tether_parameters (tobas_gazebo_msgs/SetTetherParams)

Gazebo のテザーステーションの張力とケーブルの最大長を変更します．
`params.tension`には 0 以上の張力 [N] を，`params.maximum_length`には 0 より大きい長さ [m] を指定します．
張力が有効で最大長が無効な場合は，張力だけが更新され，`success`は`false`になります．
変更に失敗した場合も，レスポンスの`params`で両方の値を確認してください．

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

#### gazebo/attach_fixed_load (tobas_gazebo_msgs/AttachFixedLoad)

Gazebo 上に直方体の荷物を生成し，機体の取り付け先リンクに固定します．
`load_pose.position`に荷物の重心位置 [m] を，`load_pose.orientation`に荷物の姿勢を表すクォータニオンを指定します．
どちらも取り付け先リンクを基準にします．
`load_size`には荷物座標系の各軸方向の寸法 [m] を，`load_mass`には質量 [kg] を指定します．
各寸法と質量は正の値にしてください．
すでに固定荷物を取り付けている場合は，`gazebo/detach_fixed_load`で取り外してから新しい荷物を取り付けます．

```txt
geometry_msgs/Pose load_pose     # Pose of the load's center of mass relative to the attachment link
	Point position
		float64 x
		float64 y
		float64 z
	Quaternion orientation
		float64 x 0
		float64 y 0
		float64 z 0
		float64 w 1
geometry_msgs/Vector3 load_size  # Box dimensions along the load frame's x, y, z axes [m]
	float64 x
	float64 y
	float64 z
float64 load_mass                # Mass of the load [kg]
---
bool success
string message
```

#### gazebo/detach_fixed_load (tobas_gazebo_msgs/DetachFixedLoad)

Gazebo 上で固定荷物と機体を結ぶジョイントを解除します．
リクエストに荷物の識別子を指定する必要はありません．
取り外した荷物はシミュレーション内に残ります．
固定荷物が取り付けられていない場合は，`success`が`false`になり，`message`に理由が入ります．

```txt
---
bool success
string message
```

#### gazebo/attach_suspended_load (tobas_gazebo_msgs/AttachSuspendedLoad)

Gazebo 上に直方体の荷物を生成し，ケーブルで機体から吊り下げます．
`attachment_point`に機体座標系でのケーブルの取り付け位置 [m] を指定します．
`load_size`には荷物座標系の各軸方向の寸法 [m] を，`load_mass`には荷物の質量 [kg] を指定します．

ケーブルの長さ [m] は`cable_length`，ヤング率 [Pa] は`cable_young_modulus`，断面積 [m^2] は`cable_cross_sectional_area`に指定します．
荷物の各寸法と質量，ケーブルの各パラメータは正の値にしてください．
すでに荷物を吊り下げている場合は，`gazebo/detach_suspended_load`で取り外してから新しい荷物を取り付けます．

```txt
geometry_msgs/Vector3 attachment_point  # Attachment point on the aircraft wrt. the local frame [m]
	float64 x
	float64 y
	float64 z
geometry_msgs/Vector3 load_size         # Box dimensions along the load frame's x, y, z axes [m]
	float64 x
	float64 y
	float64 z
float64 load_mass                       # [kg]
float64 cable_length                    # [m]
float64 cable_young_modulus             # [Pa]
float64 cable_cross_sectional_area      # [m^2]
---
bool success
string message
```

#### gazebo/detach_suspended_load (tobas_gazebo_msgs/DetachSuspendedLoad)

Gazebo 上で吊り下げ荷物と機体の接続を解除します．
リクエストに指定するフィールドはありません．
成功すると，ケーブルの表示が消え，機体と荷物の間にケーブルの張力が作用しなくなります．
取り外した荷物はシミュレーション内に残ります．
失敗した場合は，レスポンスの`message`で理由を確認できます．

```txt
---
bool success
string message
```

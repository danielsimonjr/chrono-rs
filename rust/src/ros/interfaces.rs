//! The ROS 2 message types that the chrono_ros handlers use, in a compact
//! text form: a line `type <package>/msg/<Name>` starts a type, and each
//! following line is `<type> <field>`. A type is a builtin (`bool`, `byte`,
//! `char`, `int8` to `int64`, `uint8` to `uint64`, `float32`, `float64`,
//! `string`) or a type name, with an optional `[]` (sequence), `[N]` (array)
//! or `[<=N]` (bounded sequence). The field order is the order on the wire.
//!
//! Every type matches its public `.msg` file field for field: the standard
//! types those of `common_interfaces` (`std_msgs`, `geometry_msgs`,
//! `sensor_msgs`), `rcl_interfaces` (`builtin_interfaces`, `rosgraph_msgs`)
//! and `geometry2` (`tf2_msgs`); the `chrono_ros_interfaces` types those of
//! the `chrono_ros_interfaces` package (`msg/vehicle/DriverInputs.msg`,
//! `msg/robot/viper/*.msg`), which is not part of the source tree. Constants
//! and default values of a `.msg` file do not change the layout and are left
//! out: a field that is not set encodes as zero or empty, as in the chrono_ros
//! core codec.

pub(crate) const TEXT: &str = r#"
type builtin_interfaces/msg/Time
  int32 sec
  uint32 nanosec
type std_msgs/msg/Header
  builtin_interfaces/msg/Time stamp
  string frame_id
type std_msgs/msg/String
  string data
type rosgraph_msgs/msg/Clock
  builtin_interfaces/msg/Time clock
type geometry_msgs/msg/Point
  float64 x
  float64 y
  float64 z
type geometry_msgs/msg/Quaternion
  float64 x
  float64 y
  float64 z
  float64 w
type geometry_msgs/msg/Vector3
  float64 x
  float64 y
  float64 z
type geometry_msgs/msg/Pose
  geometry_msgs/msg/Point position
  geometry_msgs/msg/Quaternion orientation
type geometry_msgs/msg/Twist
  geometry_msgs/msg/Vector3 linear
  geometry_msgs/msg/Vector3 angular
type geometry_msgs/msg/Accel
  geometry_msgs/msg/Vector3 linear
  geometry_msgs/msg/Vector3 angular
type geometry_msgs/msg/Transform
  geometry_msgs/msg/Vector3 translation
  geometry_msgs/msg/Quaternion rotation
type geometry_msgs/msg/PoseStamped
  std_msgs/msg/Header header
  geometry_msgs/msg/Pose pose
type geometry_msgs/msg/TwistStamped
  std_msgs/msg/Header header
  geometry_msgs/msg/Twist twist
type geometry_msgs/msg/AccelStamped
  std_msgs/msg/Header header
  geometry_msgs/msg/Accel accel
type geometry_msgs/msg/TransformStamped
  std_msgs/msg/Header header
  string child_frame_id
  geometry_msgs/msg/Transform transform
type tf2_msgs/msg/TFMessage
  geometry_msgs/msg/TransformStamped[] transforms
type sensor_msgs/msg/Imu
  std_msgs/msg/Header header
  geometry_msgs/msg/Quaternion orientation
  float64[9] orientation_covariance
  geometry_msgs/msg/Vector3 angular_velocity
  float64[9] angular_velocity_covariance
  geometry_msgs/msg/Vector3 linear_acceleration
  float64[9] linear_acceleration_covariance
type sensor_msgs/msg/MagneticField
  std_msgs/msg/Header header
  geometry_msgs/msg/Vector3 magnetic_field
  float64[9] magnetic_field_covariance
type sensor_msgs/msg/NavSatStatus
  int8 status
  uint16 service
type sensor_msgs/msg/NavSatFix
  std_msgs/msg/Header header
  sensor_msgs/msg/NavSatStatus status
  float64 latitude
  float64 longitude
  float64 altitude
  float64[9] position_covariance
  uint8 position_covariance_type
type sensor_msgs/msg/Image
  std_msgs/msg/Header header
  uint32 height
  uint32 width
  string encoding
  uint8 is_bigendian
  uint32 step
  uint8[] data
type sensor_msgs/msg/PointField
  string name
  uint32 offset
  uint8 datatype
  uint32 count
type sensor_msgs/msg/PointCloud2
  std_msgs/msg/Header header
  uint32 height
  uint32 width
  sensor_msgs/msg/PointField[] fields
  bool is_bigendian
  uint32 point_step
  uint32 row_step
  uint8[] data
  bool is_dense
type sensor_msgs/msg/LaserScan
  std_msgs/msg/Header header
  float32 angle_min
  float32 angle_max
  float32 angle_increment
  float32 time_increment
  float32 scan_time
  float32 range_min
  float32 range_max
  float32[] ranges
  float32[] intensities
type chrono_ros_interfaces/msg/DriverInputs
  std_msgs/msg/Header header
  float64 steering
  float64 throttle
  float64 braking
  float64 clutch
type chrono_ros_interfaces/msg/ViperSteeringCommand
  float64 angle
  uint8 wheel_id
type chrono_ros_interfaces/msg/ViperDriver
  chrono_ros_interfaces/msg/ViperSteeringCommand[<=4] steering_list
  float64 lifting
type chrono_ros_interfaces/msg/ViperMotorStallTorque
  float64 torque
  uint8 wheel_id
type chrono_ros_interfaces/msg/ViperMotorNoLoadSpeed
  float64 speed
  uint8 wheel_id
type chrono_ros_interfaces/msg/ViperDCMotorControl
  chrono_ros_interfaces/msg/ViperDriver driver_commands
  chrono_ros_interfaces/msg/ViperMotorStallTorque stall_torque
  chrono_ros_interfaces/msg/ViperMotorNoLoadSpeed no_load_speed
"#;

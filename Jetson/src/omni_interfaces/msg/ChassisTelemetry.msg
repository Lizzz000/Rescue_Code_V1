uint8 MODE_DISABLED = 0
uint8 MODE_TELEOP_ONLY = 1
uint8 MODE_AUTO = 2
uint8 MODE_ESTOP = 3

uint8 SOURCE_NONE = 0
uint8 SOURCE_AUTONOMY = 1
uint8 SOURCE_TELEOP = 2

uint8 GRIPPER_IDLE = 0
uint8 GRIPPER_MOVING = 1
uint8 GRIPPER_REACHED = 2
uint8 GRIPPER_STALLED = 3
uint8 GRIPPER_TIMEOUT = 4
uint8 GRIPPER_REJECTED = 5

std_msgs/Header header
uint32 stm32_stamp_ms
bool wheels_valid
uint16 command_seq
float64 odom_x_m
float64 odom_y_m
float64 yaw_rad
float64 vx_mps
float64 vy_mps
float64 wz_rad_s
float64 gyro_z_rad_s
float32 battery_v
float32 gripper_pos_deg
uint8 gripper_state
uint32 last_gripper_req_id
uint8 last_gripper_ack_status
bool stm32_enabled
bool watchdog_latched
bool imu_ready
bool motor_fault
uint8 drive_mode
# 人工禁用、遥控接管或急停期间，任务不能切换底盘模式。
bool operator_override
uint8 active_source
bool link_online
uint32 baudrate
uint64 rx_frames
uint64 tx_frames
uint64 crc_errors
string last_error

uint8 STATE_IDLE = 0
uint8 STATE_STARTUP_PREP = 1
uint8 STATE_TRANSIT_TO_PILE = 2
uint8 STATE_SCATTER_PILE = 3
uint8 STATE_SEARCH_AND_SERVO_CARGO = 4
uint8 STATE_GRASP_CARGO = 5
uint8 STATE_CONFIRM_CARGO_ROI = 6
uint8 STATE_ROI_FAIL_RECOVERY = 7
uint8 STATE_NAV_TO_SAFE_ZONE = 8
uint8 STATE_ALIGN_SAFE_HALF_ZONE = 9
uint8 STATE_BLIND_PUSH_RELEASE_RETREAT = 10
uint8 STATE_POST_DROP_REALIGN_ODOM = 11
uint8 STATE_RETURN_TO_CENTER = 12
uint8 STATE_MISSION_COMPLETE = 13
uint8 STATE_FAULT_RECOVERY = 14

uint8 TRIP_FIRST = 0
uint8 TRIP_SUBSEQUENT = 1

uint8 DROP_NONE = 0
uint8 DROP_LEFT = 1
uint8 DROP_RIGHT = 2

std_msgs/Header header
uint8 state
string state_name
uint8 trip_phase
uint8 drop_side
string locked_cargo_class
uint32 delivered_supply_count
uint32 delivered_total_count
string active_vision_task
bool holding_cargo
string detail
string departure_zone
uint32 left_half_visits
uint32 right_half_visits
float64 arena_x_m
float64 arena_y_m
float64 arena_yaw_rad

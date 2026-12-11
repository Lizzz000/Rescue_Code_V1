uint8 STATE_IDLE = 0
uint8 STATE_STARTUP_PREP = 1
uint8 STATE_ALIGN_HOME_ZONE = 2
uint8 STATE_TURN_TO_ARENA = 3
uint8 STATE_SEARCH_AND_SERVO_CARGO = 4
uint8 STATE_GRASP_CARGO = 5
uint8 STATE_HOLONOMIC_RETURN_HOME = 6
uint8 STATE_STRAFE_AND_ALIGN_DROP = 7
uint8 STATE_PUSH_RELEASE_RETREAT = 8
uint8 STATE_RELOCALIZE_HOME = 9
uint8 STATE_MISSION_COMPLETE = 10
uint8 STATE_FAULT_RECOVERY = 11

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

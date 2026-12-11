#pragma once

#include <cstdint>
#include <string>
#include "omni_mission/rules/cargo_policy.hpp"

namespace omni_mission
{

enum class MissionState : std::uint8_t
{
  Idle = 0U,
  StartupPrep = 1U,
  AlignHomeZone = 2U,
  TurnToArena = 3U,
  SearchAndServoCargo = 4U,
  GraspCargo = 5U,
  HolonomicReturnHome = 6U,
  StrafeAndAlignDrop = 7U,
  PushReleaseRetreat = 8U,
  RelocalizeHome = 9U,
  MissionComplete = 10U,
  FaultRecovery = 11U
};

enum class GripperFeedback : std::uint8_t
{
  Idle = 0U,
  Moving = 1U,
  Reached = 2U,
  Stalled = 3U,
  Timeout = 4U,
  Rejected = 5U
};

enum class MissionControlCmd : std::uint8_t
{
  Start = 1U,
  Pause = 2U,
  Reset = 3U,
  ClearFault = 4U
};

struct Twist2D
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct Pose2D
{
  double x_m{0.0};
  double y_m{0.0};
  double yaw_rad{0.0};
  bool valid{false};
};

struct MissionInput
{
  double now_s{0.0};
  Pose2D robot_pose{};

  bool link_online{false};
  bool watchdog_latched{false};
  bool motor_fault{false};
  GripperFeedback gripper_state{GripperFeedback::Idle};

  std::string active_vision_task{"seg"};

  bool target_valid{false};
  std::string target_class_id;
  double target_norm_x{0.5};
  double target_norm_y{0.5};

  bool whole_valid{false};
  double whole_norm_x{0.5};
  double whole_norm_y{0.5};

  bool left_valid{false};
  double left_norm_x{0.5};
  double left_norm_y{0.5};

  bool right_valid{false};
  double right_norm_x{0.5};
  double right_norm_y{0.5};
};

struct MissionOutput
{
  bool publish_servo_twist{false};
  bool publish_nav_twist{false};
  Twist2D twist{};

  bool request_gripper_open{false};
  bool request_gripper_close{false};
  bool request_clear_watchdog{false};

  std::string desired_vision_task{"field"};
  std::uint8_t desired_drive_mode{2U};  // 0=DISABLED, 2=AUTO
  std::string detail{"ready"};
};

struct MissionConfig
{
  bool auto_start{true};
  CargoIds cargo_ids{};
  std::uint32_t max_supply_count{2U};
  std::uint32_t max_total_deliveries{4U};
  double whole_target_x{0.5077};
  double whole_target_y{0.3250};
  double cargo_target_x{0.50};
  double cargo_target_y{0.80};
  double fault_clear_hold_s{0.50};
};

class OmniMissionStateMachine
{
public:
  explicit OmniMissionStateMachine(MissionConfig cfg = {});

  MissionOutput step(const MissionInput & in);
  bool handleControl(MissionControlCmd cmd);

  MissionState state() const noexcept { return state_; }
  const char * stateName() const noexcept;
  TripPhase tripPhase() const noexcept { return trip_phase_; }
  DropSide dropSide() const noexcept { return drop_side_; }
  const std::string & lockedCargo() const noexcept { return locked_cargo_; }
  std::uint32_t deliveredSupplyCount() const noexcept { return delivered_supply_count_; }
  std::uint32_t deliveredTotalCount() const noexcept { return delivered_total_count_; }
  bool holdingCargo() const noexcept { return holding_cargo_; }
  const Pose2D & homePose() const noexcept { return home_pose_; }

private:
  enum class ReleaseStep : std::uint8_t
  {
    PushIn = 0U,
    OpenGripper = 1U,
    Retreat = 2U
  };

  static double wrapAngle(double rad);
  static double clampAbs(double v, double limit);
  static Twist2D worldErrorToBodyTwist(double dx_w, double dy_w, double yaw, double dyaw);

  MissionConfig cfg_;
  MissionState state_{MissionState::Idle};
  TripPhase trip_phase_{TripPhase::First};
  DropSide drop_side_{DropSide::None};
  std::string locked_cargo_;
  std::uint32_t delivered_supply_count_{0U};
  std::uint32_t delivered_total_count_{0U};
  bool holding_cargo_{false};

  Pose2D home_pose_{};
  Pose2D anchor_pose_{};
  double target_yaw_rad_{0.0};

  bool startup_open_sent_{false};
  bool grasp_cmd_sent_{false};
  bool grasp_retreat_active_{false};
  bool release_open_sent_{false};
  std::uint32_t align_streak_{0U};
  ReleaseStep release_step_{ReleaseStep::PushIn};

  double fault_healthy_since_s_{-1.0};
  bool clear_fault_requested_{false};
};

}  // namespace omni_mission

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "omni_mission/field/odometry_calibrator.hpp"
#include "omni_mission/rules/cargo_policy.hpp"
#include "omni_mission/rules/roi_verifier.hpp"

namespace omni_mission
{

inline constexpr double kPi = 3.14159265358979323846;

enum class MissionState : std::uint8_t
{
  Idle = 0U,
  StartupPrep = 1U,
  TransitToPile = 2U,
  ScatterPile = 3U,
  SearchAndServoCargo = 4U,
  GraspCargo = 5U,
  ConfirmCargoRoi = 6U,
  RoiFailRecovery = 7U,
  NavToSafeZone = 8U,
  AlignSafeHalfZone = 9U,
  BlindPushReleaseRetreat = 10U,
  PostDropRealignOdom = 11U,
  ReturnToCenter = 12U,
  MissionComplete = 13U,
  FaultRecovery = 14U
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

struct MissionInput
{
  double now_s{0.0};
  // 场地全局位姿由状态机内部的校准器生成。这里保留原字段，未填 raw 时当作原始里程计。
  Pose2D robot_pose{};
  Pose2D raw_robot_pose{};

  bool link_online{false};
  bool watchdog_latched{false};
  bool motor_fault{false};
  GripperFeedback gripper_state{GripperFeedback::Idle};
  // 0 表示还没有与当前夹爪命令对应的回执。
  std::uint32_t gripper_ack_seq{0U};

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

  // 分割检测序号。确认窗口只统计进入该状态之后的新帧。
  std::uint32_t raw_detections_seq{0U};
  std::vector<NormDetection> raw_detections;
};

struct MissionOutput
{
  bool publish_servo_twist{false};
  bool publish_nav_twist{false};
  Twist2D twist{};

  bool request_gripper_open{false};
  bool request_gripper_close{false};
  // 0 表示本拍没有夹爪动作。非 0 时与 open/close 一起表示第 N 次命令。
  std::uint32_t gripper_cmd_seq{0U};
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
  bool first_trip_single_green{true};
  double fault_clear_hold_s{0.50};

  Pose2D start_pose{-1.20, 0.85, -35.0 * kPi / 180.0, true};
  std::vector<Pose2D> transit_waypoints{};
  double pile_x_m{0.0};
  double pile_y_m{0.0};
  double center_search_standoff_m{0.20};
  Pose2D safe_zone_pose{-1.15, 0.0, kPi, true};
  double left_half_lateral_offset_m{0.155};
  double right_half_lateral_offset_m{-0.155};

  bool scatter_enabled{true};
  double scatter_spin_angle_rad{2.0 * kPi};
  double scatter_spin_wz_rad_s{2.20};
  double scatter_spin_vx_mps{0.0};
  double scatter_timeout_s{5.0};

  double gripper_open_deg{0.0};
  double gripper_close_deg{-50.0};
  int gripper_cmd_timeout_ms{1500};
  bool keep_closed_while_moving{true};
  double grasp_advance_speed_mps{0.18};
  double grasp_advance_duration_s{0.12};

  bool roi_enabled{true};
  double roi_x{0.35};
  double roi_y{0.66};
  double roi_w{0.30};
  double roi_h{0.32};
  double roi_min_confidence{0.25};
  std::uint32_t roi_confirm_frames{3U};
  std::uint32_t roi_min_pass_frames{2U};
  double roi_timeout_s{0.65};
  double roi_fail_retreat_speed_mps{0.22};
  double roi_fail_retreat_duration_s{0.70};
  double roi_fail_turn_away_rad{18.0 * kPi / 180.0};
  double roi_fail_strafe_speed_mps{0.18};

  double whole_target_x{0.5077};
  double whole_target_y{0.3250};
  double left_half_target_x{0.50};
  double left_half_target_y{0.34};
  double right_half_target_x{0.50};
  double right_half_target_y{0.34};
  double zone_align_tol_x{0.020};
  double zone_align_tol_y{0.020};
  std::uint32_t zone_align_confirm_frames{2U};
  double zone_align_timeout_s{4.0};
  double blind_push_speed_mps{0.25};
  double blind_push_duration_s{1.10};
  double retreat_speed_mps{0.25};
  double retreat_duration_s{1.15};
  bool realign_update_yaw{false};

  double nav_kp_xy{1.40};
  double nav_max_speed_mps{0.50};
  double nav_kp_yaw{2.20};
  double nav_max_wz_rad_s{2.00};
  double nav_pos_tol_m{0.05};
  double nav_yaw_tol_rad{3.5 * kPi / 180.0};
  double cargo_target_x{0.50};
  double cargo_target_y{0.80};
  double cargo_align_tol_x{0.025};
  double cargo_align_tol_y{0.025};
  std::uint32_t cargo_align_confirm_frames{2U};
  double cargo_lateral_gate_norm{0.10};
  double cargo_servo_timeout_s{6.0};
  double search_patrol_period_s{8.0};
  double servo_kp_zone{0.55};
  double servo_max_zone_mps{0.30};
  double servo_kp_cargo_x{0.65};
  double servo_kp_cargo_y{0.60};
  double servo_max_cargo_mps{0.35};
  double scan_wz_rad_s{0.45};
  double scan_half_sector_rad{75.0 * kPi / 180.0};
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
  const Pose2D & homePose() const noexcept { return anchored_pose_; }
  const Pose2D & arenaPose() const noexcept { return arena_pose_; }
  std::uint32_t leftHalfVisits() const noexcept { return left_half_visits_; }
  std::uint32_t rightHalfVisits() const noexcept { return right_half_visits_; }

private:
  enum class GraspStep : std::uint8_t
  {
    OpenBeforeGrasp = 0U,
    AdvanceIngest = 1U,
    CloseJaws = 2U
  };

  enum class RecoverStep : std::uint8_t
  {
    OpenJaws = 0U,
    Retreat = 1U,
    CloseJaws = 2U,
    TurnAway = 3U
  };

  enum class ReleaseStep : std::uint8_t
  {
    BlindPush = 0U,
    OpenGripper = 1U,
    Retreat = 2U
  };

  enum class GripperWait : std::uint8_t
  {
    Pending = 0U,
    Success = 1U,
    Failed = 2U
  };

  static double wrapAngle(double rad);
  static double clampAbs(double v, double limit);
  Pose2D resolvedRaw(const MissionInput & in) const;
  Twist2D holonomic(double dx, double dy, double yaw, double dyaw) const;
  bool driveTo(MissionOutput & out, const Pose2D & pose, double x, double y, double yaw, bool require_yaw) const;
  void beginGripper(bool open);
  void publishGripper(MissionOutput & out) const;
  void clearGripper(MissionOutput & out) const;
  GripperWait runGripper(MissionOutput & out, const MissionInput & in, bool open);
  void latchFault(MissionOutput & out, const char * why);
  void enterState(MissionState next, double now_s);
  void acceptCargo(DropSide side, std::uint32_t supply_delta, double now_s);
  void finishRecoveryToSearch(double now_s);
  double arenaFacingYaw() const;
  void patrolGoal(double & x, double & y, double & yaw) const;
  void applyCargoScan(MissionOutput & out, const Pose2D & pose);
  void servoImage(MissionOutput & out, double ex, double ey, double yaw_err, bool cargo) const;
  double holdYaw(const Pose2D & pose) const;
  void halfGoal(double & x, double & y, double & yaw) const;
  void centerGoal(double & x, double & y, double & yaw) const;
  bool alignedNorm(double ex, double ey) const;

  MissionConfig cfg_;
  OdometryCalibrator calibrator_{};
  MissionState state_{MissionState::Idle};
  TripPhase trip_phase_{TripPhase::First};
  DropSide drop_side_{DropSide::None};
  std::string locked_cargo_;
  std::uint32_t delivered_supply_count_{0U};
  std::uint32_t delivered_total_count_{0U};
  std::uint32_t confirmed_supply_delta_{0U};
  std::uint32_t left_half_visits_{0U};
  std::uint32_t right_half_visits_{0U};
  bool holding_cargo_{false};
  bool gripper_is_closed_{false};

  Pose2D anchored_pose_{};
  Pose2D arena_pose_{};
  Pose2D last_raw_{};
  bool pending_anchor_{false};
  bool start_at_pile_{false};
  double pile_yaw_rad_{0.0};

  std::uint32_t gripper_seq_{0U};
  std::uint32_t gripper_attempts_{0U};
  bool gripper_waiting_{false};
  bool gripper_wants_open_{false};

  GraspStep grasp_step_{GraspStep::OpenBeforeGrasp};
  RecoverStep recover_step_{RecoverStep::OpenJaws};
  ReleaseStep release_step_{ReleaseStep::BlindPush};
  std::size_t transit_index_{0U};
  std::uint32_t align_streak_{0U};

  bool scatter_inited_{false};
  double accum_scatter_rad_{0.0};
  double last_scatter_yaw_{0.0};
  bool turn_inited_{false};
  double accum_turn_rad_{0.0};
  double last_turn_yaw_{0.0};

  std::uint32_t roi_entry_det_seq_{0U};
  std::uint32_t roi_counted_seq_{0U};
  std::uint32_t roi_sampled_{0U};
  std::uint32_t roi_pass_votes_{0U};
  bool return_close_finished_{false};

  double fault_healthy_since_s_{-1.0};
  double phase_start_s_{0.0};
  double scan_dir_{1.0};
  double servo_lock_start_s_{-1.0};
  double scan_idle_start_s_{-1.0};
  bool patrol_active_{false};
  std::uint32_t patrol_slot_{0U};
  std::uint32_t consecutive_roi_failures_{0U};
  bool clear_fault_requested_{false};
  bool auto_start_consumed_{false};
  bool latched_software_fault_{false};
};

}  // namespace omni_mission

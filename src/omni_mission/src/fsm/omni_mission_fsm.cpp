#include "omni_mission/fsm/omni_mission_fsm.hpp"

#include <algorithm>
#include <cmath>

namespace omni_mission
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kZoneTol = 0.020;
constexpr double kObjTol = 0.025;
constexpr double kStrafeDistM = 0.18;
constexpr double kPushInDistM = 0.35;
constexpr double kRetreatDistM = 0.30;
constexpr double kGraspFailRetreatM = 0.15;
}  // namespace

OmniMissionStateMachine::OmniMissionStateMachine(MissionConfig cfg)
: cfg_(std::move(cfg))
{
}

double OmniMissionStateMachine::wrapAngle(double rad)
{
  while (rad > kPi) {
    rad -= 2.0 * kPi;
  }
  while (rad < -kPi) {
    rad += 2.0 * kPi;
  }
  return rad;
}

double OmniMissionStateMachine::clampAbs(double v, double limit)
{
  if (!std::isfinite(v)) {
    return 0.0;
  }
  return std::max(-limit, std::min(limit, v));
}

Twist2D OmniMissionStateMachine::worldErrorToBodyTwist(
  double dx_w, double dy_w, double yaw, double dyaw)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double ex_b = c * dx_w + s * dy_w;
  const double ey_b = -s * dx_w + c * dy_w;
  return {
    clampAbs(1.4 * ex_b, 0.45),
    clampAbs(1.4 * ey_b, 0.45),
    clampAbs(2.2 * dyaw, 2.0)
  };
}

const char * OmniMissionStateMachine::stateName() const noexcept
{
  switch (state_) {
    case MissionState::Idle: return "IDLE";
    case MissionState::StartupPrep: return "STARTUP_PREP";
    case MissionState::AlignHomeZone: return "ALIGN_HOME_ZONE";
    case MissionState::TurnToArena: return "TURN_TO_ARENA";
    case MissionState::SearchAndServoCargo: return "SEARCH_AND_SERVO_CARGO";
    case MissionState::GraspCargo: return "GRASP_CARGO";
    case MissionState::HolonomicReturnHome: return "HOLONOMIC_RETURN_HOME";
    case MissionState::StrafeAndAlignDrop: return "STRAFE_AND_ALIGN_DROP";
    case MissionState::PushReleaseRetreat: return "PUSH_RELEASE_RETREAT";
    case MissionState::RelocalizeHome: return "RELOCALIZE_HOME";
    case MissionState::MissionComplete: return "MISSION_COMPLETE";
    case MissionState::FaultRecovery: return "FAULT_RECOVERY";
  }
  return "UNKNOWN";
}

bool OmniMissionStateMachine::handleControl(MissionControlCmd cmd)
{
  switch (cmd) {
    case MissionControlCmd::Start:
      if (state_ == MissionState::Idle) {
        state_ = MissionState::StartupPrep;
        startup_open_sent_ = false;
        return true;
      }
      return false;
    case MissionControlCmd::Pause:
      state_ = MissionState::Idle;
      align_streak_ = 0U;
      return true;
    case MissionControlCmd::Reset:
      state_ = MissionState::Idle;
      trip_phase_ = TripPhase::First;
      drop_side_ = DropSide::None;
      locked_cargo_.clear();
      delivered_supply_count_ = 0U;
      delivered_total_count_ = 0U;
      holding_cargo_ = false;
      home_pose_ = {};
      startup_open_sent_ = false;
      grasp_cmd_sent_ = false;
      grasp_retreat_active_ = false;
      release_open_sent_ = false;
      align_streak_ = 0U;
      return true;
    case MissionControlCmd::ClearFault:
      clear_fault_requested_ = true;
      return true;
  }
  return false;
}

MissionOutput OmniMissionStateMachine::step(const MissionInput & in)
{
  MissionOutput out;

  if ((in.watchdog_latched || in.motor_fault) && state_ != MissionState::FaultRecovery) {
    state_ = MissionState::FaultRecovery;
    fault_healthy_since_s_ = -1.0;
    out.request_clear_watchdog = in.watchdog_latched;
    out.desired_drive_mode = 0U;
    out.detail = in.motor_fault ? "motor_fault" : "watchdog_latched";
    return out;
  }

  switch (state_) {
    case MissionState::Idle: {
      out.desired_vision_task = "field";
      if (cfg_.auto_start && in.link_online) {
        state_ = MissionState::StartupPrep;
        startup_open_sent_ = false;
        out.detail = "auto_start";
      }
      break;
    }

    case MissionState::StartupPrep: {
      out.desired_vision_task = "field";
      if (!startup_open_sent_) {
        startup_open_sent_ = true;
        out.request_gripper_open = true;
        out.detail = "opening_gripper";
      } else if (in.gripper_state == GripperFeedback::Reached ||
        in.gripper_state == GripperFeedback::Idle)
      {
        align_streak_ = 0U;
        state_ = MissionState::AlignHomeZone;
        out.detail = "aligning_home_zone";
      }
      break;
    }

    case MissionState::AlignHomeZone: {
      out.desired_vision_task = "field";
      if (in.active_vision_task != "field" || !in.whole_valid) {
        align_streak_ = 0U;
        break;
      }
      const double ex = in.whole_norm_x - cfg_.whole_target_x;
      const double ey = cfg_.whole_target_y - in.whole_norm_y;
      if (std::fabs(ex) <= kZoneTol && std::fabs(ey) <= kZoneTol) {
        if (++align_streak_ >= 2U && in.robot_pose.valid) {
          home_pose_ = in.robot_pose;
          target_yaw_rad_ = wrapAngle(home_pose_.yaw_rad + kPi);
          state_ = MissionState::TurnToArena;
          out.detail = "home_locked_turning";
        }
      } else {
        align_streak_ = 0U;
        out.publish_servo_twist = true;
        out.twist.vx = clampAbs(0.55 * ey, 0.30);
        out.twist.vy = clampAbs(-0.55 * ex, 0.30);
      }
      break;
    }

    case MissionState::TurnToArena: {
      out.desired_vision_task = "seg";
      if (!in.robot_pose.valid) {
        break;
      }
      const double err = wrapAngle(target_yaw_rad_ - in.robot_pose.yaw_rad);
      out.publish_servo_twist = true;
      if (std::fabs(err) <= 0.04) {
        out.twist.wz = 0.0;
        grasp_cmd_sent_ = false;
        align_streak_ = 0U;
        state_ = MissionState::SearchAndServoCargo;
        out.detail = "searching_cargo";
      } else {
        out.twist.wz = clampAbs(2.4 * err, 2.5);
      }
      break;
    }

    case MissionState::SearchAndServoCargo: {
      out.desired_vision_task = "seg";
      if (grasp_retreat_active_) {
        out.publish_servo_twist = true;
        out.twist.vx = -0.20;
        if (in.robot_pose.valid &&
          std::hypot(in.robot_pose.x_m - anchor_pose_.x_m, in.robot_pose.y_m - anchor_pose_.y_m) >= kGraspFailRetreatM)
        {
          grasp_retreat_active_ = false;
          out.twist.vx = 0.0;
        }
        break;
      }
      if (in.active_vision_task != "seg" || !in.target_valid) {
        align_streak_ = 0U;
        out.publish_servo_twist = true;
        out.twist.wz = 0.40;
        out.detail = "scanning";
        break;
      }
      const auto decision = evaluateCargoPolicy(
        in.target_class_id, cfg_.cargo_ids, trip_phase_,
        delivered_supply_count_, cfg_.max_supply_count);
      if (!decision.accepted) {
        align_streak_ = 0U;
        out.publish_servo_twist = true;
        out.twist.wz = 0.40;
        out.detail = "skipping_ineligible";
        break;
      }
      locked_cargo_ = in.target_class_id;
      drop_side_ = decision.drop_side;
      const double ex = in.target_norm_x - cfg_.cargo_target_x;
      const double ey = cfg_.cargo_target_y - in.target_norm_y;
      out.publish_servo_twist = true;
      if (std::fabs(ex) <= kObjTol && std::fabs(ey) <= kObjTol) {
        if (++align_streak_ >= 2U) {
          grasp_cmd_sent_ = false;
          state_ = MissionState::GraspCargo;
          out.detail = "cargo_aligned";
        }
      } else {
        align_streak_ = 0U;
        out.twist.vy = clampAbs(-0.65 * ex, 0.35);
        out.twist.vx = std::fabs(ex) > 0.12 ? 0.0 : clampAbs(0.60 * ey, 0.35);
      }
      break;
    }

    case MissionState::GraspCargo: {
      out.desired_vision_task = "seg";
      if (!grasp_cmd_sent_) {
        grasp_cmd_sent_ = true;
        out.request_gripper_close = true;
        out.detail = "closing_gripper";
      } else if (in.gripper_state == GripperFeedback::Reached ||
        in.gripper_state == GripperFeedback::Stalled)
      {
        holding_cargo_ = true;
        state_ = MissionState::HolonomicReturnHome;
        out.detail = "grasp_success";
      } else if (in.gripper_state == GripperFeedback::Timeout ||
        in.gripper_state == GripperFeedback::Rejected)
      {
        out.request_gripper_open = true;
        grasp_retreat_active_ = true;
        anchor_pose_ = in.robot_pose;
        drop_side_ = DropSide::None;
        state_ = MissionState::SearchAndServoCargo;
        out.detail = "grasp_retry";
      }
      break;
    }

    case MissionState::HolonomicReturnHome: {
      out.desired_vision_task = "field";
      if (!in.robot_pose.valid) {
        break;
      }
      const double dx = home_pose_.x_m - in.robot_pose.x_m;
      const double dy = home_pose_.y_m - in.robot_pose.y_m;
      const double dyaw = wrapAngle(home_pose_.yaw_rad - in.robot_pose.yaw_rad);
      out.publish_nav_twist = true;
      if (std::hypot(dx, dy) <= 0.05 && std::fabs(dyaw) <= 0.05) {
        anchor_pose_ = in.robot_pose;
        state_ = MissionState::StrafeAndAlignDrop;
        out.detail = "strafing_to_drop_side";
      } else {
        out.twist = worldErrorToBodyTwist(dx, dy, in.robot_pose.yaw_rad, dyaw);
      }
      break;
    }

    case MissionState::StrafeAndAlignDrop: {
      out.desired_vision_task = "field";
      if (!in.robot_pose.valid) {
        break;
      }
      const double side_sign = (drop_side_ == DropSide::Right) ? -1.0 : 1.0;
      const double target_x = anchor_pose_.x_m - side_sign * kStrafeDistM * std::sin(anchor_pose_.yaw_rad);
      const double target_y = anchor_pose_.y_m + side_sign * kStrafeDistM * std::cos(anchor_pose_.yaw_rad);
      const double dx = target_x - in.robot_pose.x_m;
      const double dy = target_y - in.robot_pose.y_m;
      const double dyaw = wrapAngle(anchor_pose_.yaw_rad - in.robot_pose.yaw_rad);
      out.publish_nav_twist = true;
      if (std::hypot(dx, dy) <= 0.035) {
        anchor_pose_ = in.robot_pose;
        release_step_ = ReleaseStep::PushIn;
        release_open_sent_ = false;
        state_ = MissionState::PushReleaseRetreat;
        out.detail = "pushing_in";
      } else {
        out.twist = worldErrorToBodyTwist(dx, dy, in.robot_pose.yaw_rad, dyaw);
      }
      break;
    }

    case MissionState::PushReleaseRetreat: {
      out.desired_vision_task = "field";
      if (!in.robot_pose.valid) {
        break;
      }
      const double moved = std::hypot(
        in.robot_pose.x_m - anchor_pose_.x_m, in.robot_pose.y_m - anchor_pose_.y_m);
      switch (release_step_) {
        case ReleaseStep::PushIn:
          out.publish_servo_twist = true;
          out.twist.vx = 0.28;
          if (moved >= kPushInDistM) {
            out.twist.vx = 0.0;
            release_step_ = ReleaseStep::OpenGripper;
            release_open_sent_ = false;
          }
          break;
        case ReleaseStep::OpenGripper:
          if (!release_open_sent_) {
            release_open_sent_ = true;
            out.request_gripper_open = true;
          } else if (in.gripper_state == GripperFeedback::Reached) {
            holding_cargo_ = false;
            anchor_pose_ = in.robot_pose;
            release_step_ = ReleaseStep::Retreat;
          } else if (in.gripper_state == GripperFeedback::Timeout ||
            in.gripper_state == GripperFeedback::Rejected)
          {
            state_ = MissionState::FaultRecovery;
            out.detail = "release_failed";
          }
          break;
        case ReleaseStep::Retreat:
          out.publish_servo_twist = true;
          out.twist.vx = -0.28;
          if (moved >= kRetreatDistM) {
            out.twist.vx = 0.0;
            if (trip_phase_ == TripPhase::First) {
              trip_phase_ = TripPhase::Subsequent;
            }
            if (locked_cargo_ == cfg_.cargo_ids.green || locked_cargo_ == cfg_.cargo_ids.black) {
              ++delivered_supply_count_;
            }
            ++delivered_total_count_;
            drop_side_ = DropSide::None;
            locked_cargo_.clear();
            align_streak_ = 0U;
            if (delivered_total_count_ >= cfg_.max_total_deliveries) {
              state_ = MissionState::MissionComplete;
              out.detail = "mission_complete";
            } else {
              state_ = MissionState::RelocalizeHome;
              out.detail = "relocalizing_home";
            }
          }
          break;
      }
      break;
    }

    case MissionState::RelocalizeHome: {
      out.desired_vision_task = "field";
      if (in.active_vision_task != "field" || !in.whole_valid) {
        align_streak_ = 0U;
        break;
      }
      const double ex = in.whole_norm_x - cfg_.whole_target_x;
      const double ey = cfg_.whole_target_y - in.whole_norm_y;
      if (std::fabs(ex) <= kZoneTol && std::fabs(ey) <= kZoneTol) {
        if (++align_streak_ >= 2U && in.robot_pose.valid) {
          home_pose_ = in.robot_pose;  // Zero out cumulative wheel odometry drift!
          target_yaw_rad_ = wrapAngle(home_pose_.yaw_rad + kPi);
          state_ = MissionState::TurnToArena;
          out.detail = "relocalized_turning";
        }
      } else {
        align_streak_ = 0U;
        out.publish_servo_twist = true;
        out.twist.vx = clampAbs(0.55 * ey, 0.30);
        out.twist.vy = clampAbs(-0.55 * ex, 0.30);
      }
      break;
    }

    case MissionState::MissionComplete: {
      out.desired_vision_task = "field";
      out.detail = "mission_complete";
      break;
    }

    case MissionState::FaultRecovery: {
      out.desired_drive_mode = 0U;
      if (in.watchdog_latched) {
        out.request_clear_watchdog = true;
        fault_healthy_since_s_ = -1.0;
      } else if (!in.motor_fault) {
        if (fault_healthy_since_s_ < 0.0) {
          fault_healthy_since_s_ = in.now_s;
        }
        if (clear_fault_requested_ || (in.now_s - fault_healthy_since_s_) >= cfg_.fault_clear_hold_s) {
          clear_fault_requested_ = false;
          fault_healthy_since_s_ = -1.0;
          out.desired_drive_mode = 2U;
          if (holding_cargo_) {
            state_ = MissionState::HolonomicReturnHome;
          } else if (home_pose_.valid) {
            state_ = MissionState::SearchAndServoCargo;
          } else {
            startup_open_sent_ = false;
            state_ = MissionState::StartupPrep;
          }
          out.detail = "recovered";
        }
      } else {
        fault_healthy_since_s_ = -1.0;
      }
      break;
    }
  }

  return out;
}

}  // namespace omni_mission

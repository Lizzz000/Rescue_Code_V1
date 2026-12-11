#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "omni_mission/field/field_geometry.hpp"
#include "omni_mission/fsm/omni_mission_fsm.hpp"

using namespace omni_mission;

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct Pt { double x{0.0}; double y{0.0}; double z{0.0}; };
struct Ctr { bool valid{false}; double x{0.0}; double y{0.0}; };
struct MockObs
{
  bool valid{false};
  bool committed{false};
  int bev_width{400};
  int bev_height{200};
  std::vector<Pt> corners;
  std::vector<Pt> left_region;
  std::vector<Pt> right_region;
  std::vector<Pt> split_line;
  Ctr whole_center;
  Ctr left_center;
  Ctr right_center;
};

void testFieldGeometry()
{
  MockObs obs;
  obs.valid = true;
  obs.committed = true;
  obs.corners = {{0, 0, 0}, {100, 0, 0}, {100, 50, 0}, {0, 50, 0}};
  obs.whole_center = {true, 0.5, 0.5};
  assert(field_geometry::validObservation(obs));
  field_geometry::sanitizeCenters(obs);
  assert(obs.whole_center.valid && !obs.left_center.valid);
}

void testOmniMultiTripAndRelocalizeAndFault()
{
  OmniMissionStateMachine fsm;
  MissionInput in{};
  in.link_online = true;
  in.robot_pose = {0.0, 0.0, 0.0, true};
  in.active_vision_task = "field";

  // IDLE -> StartupPrep -> AlignHomeZone
  fsm.step(in);
  assert(fsm.state() == MissionState::StartupPrep);
  fsm.step(in);
  in.gripper_state = GripperFeedback::Reached;
  fsm.step(in);
  assert(fsm.state() == MissionState::AlignHomeZone);

  // AlignHomeZone -> TurnToArena
  in.whole_valid = true;
  in.whole_norm_x = 0.5077;
  in.whole_norm_y = 0.3250;
  fsm.step(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::TurnToArena);

  // TurnToArena -> SearchAndServoCargo
  in.robot_pose.yaw_rad = kPi;
  in.active_vision_task = "seg";
  fsm.step(in);
  assert(fsm.state() == MissionState::SearchAndServoCargo);

  // Servo onto green cargo -> GraspCargo
  in.target_valid = true;
  in.target_class_id = "0";
  in.target_norm_x = 0.50;
  in.target_norm_y = 0.80;
  fsm.step(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::GraspCargo);

  // Torque-stall close -> HolonomicReturnHome
  in.gripper_state = GripperFeedback::Idle;
  fsm.step(in);
  in.gripper_state = GripperFeedback::Stalled;
  fsm.step(in);
  assert(fsm.state() == MissionState::HolonomicReturnHome);
  assert(fsm.holdingCargo());

  // Watchdog fault during HolonomicReturnHome -> FaultRecovery -> auto recover
  in.watchdog_latched = true;
  in.now_s = 2.0;
  auto out = fsm.step(in);
  assert(fsm.state() == MissionState::FaultRecovery);
  assert(out.request_clear_watchdog);
  in.watchdog_latched = false;
  in.now_s = 2.1;
  fsm.step(in);
  in.now_s = 2.7;
  fsm.step(in);
  assert(fsm.state() == MissionState::HolonomicReturnHome);

  // Return home -> Strafe left (+y) -> Push -> Open -> Retreat -> RelocalizeHome
  in.robot_pose = {0.0, 0.0, 0.0, true};
  fsm.step(in);
  assert(fsm.state() == MissionState::StrafeAndAlignDrop);
  in.robot_pose.y_m = 0.18;
  fsm.step(in);
  assert(fsm.state() == MissionState::PushReleaseRetreat);
  in.robot_pose.x_m = 0.36;
  fsm.step(in);
  in.gripper_state = GripperFeedback::Moving;
  fsm.step(in);
  in.gripper_state = GripperFeedback::Reached;
  fsm.step(in);
  in.robot_pose.x_m = 0.0;
  fsm.step(in);
  assert(fsm.state() == MissionState::RelocalizeHome);
  assert(fsm.tripPhase() == TripPhase::Subsequent);
  assert(fsm.deliveredSupplyCount() == 1U);

  // RelocalizeHome resets home_pose -> TurnToArena for next trip!
  in.active_vision_task = "field";
  in.robot_pose = {0.02, 0.01, 0.0, true};
  fsm.step(in);
  fsm.step(in);
  assert(fsm.state() == MissionState::TurnToArena);
  assert(std::fabs(fsm.homePose().x_m - 0.02) < 1e-6);
}
}  // namespace

int main()
{
  testFieldGeometry();
  testOmniMultiTripAndRelocalizeAndFault();
  std::printf("test_omni_mission PASSED\n");
  return 0;
}

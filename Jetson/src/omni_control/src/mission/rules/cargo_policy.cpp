#include "omni_control/mission/rules/cargo_policy.hpp"

namespace omni_control_mission
{

// 货物分流规则：禁抓蓝块；首趟仅抓绿块投左；后续橙块投右，绿/黑投左。
CargoDecision evaluateCargoPolicy(
  const std::string & class_id,
  const CargoIds & ids,
  TripPhase trip_phase)
{
  if (class_id.empty() || class_id == ids.blue) {
    return {false, DropSide::None};
  }
  if (trip_phase == TripPhase::First) {
    if (class_id == ids.green) {
      return {true, DropSide::Left};
    }
    return {false, DropSide::None};
  }
  if (class_id == ids.orange) {
    return {true, DropSide::Right};
  }
  if (class_id == ids.green || class_id == ids.black) {
    return {true, DropSide::Left};
  }
  return {false, DropSide::None};
}

}  // namespace omni_control_mission

#include "omni_control/mission/rules/cargo_policy.hpp"

namespace omni_control_mission
{

// 货物分流规则：禁抓蓝块；首趟仅抓绿块投左；后续橙块投右，绿/黑未达上限投左。
CargoDecision evaluateCargoPolicy(
  const std::string & class_id,
  const CargoIds & ids,
  TripPhase trip_phase,
  std::uint32_t delivered_supply_count,
  std::uint32_t max_supply_count)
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
  if ((class_id == ids.green || class_id == ids.black) &&
    delivered_supply_count < max_supply_count)
  {
    return {true, DropSide::Left};
  }
  return {false, DropSide::None};
}

}  // namespace omni_control_mission

#pragma once

#include <cstdint>
#include <string>

namespace omni_control_mission
{

// 搬运趟次阶段（首趟仅绿块，后续按规则分流）。
enum class TripPhase : std::uint8_t
{
  First = 0U,
  Subsequent = 1U
};

// 安全区投放半区（无 / 左半区物资 / 右半区高分）。
enum class DropSide : std::uint8_t
{
  None = 0U,
  Left = 1U,
  Right = 2U
};

struct CargoIds
{
  std::string green{"0"};
  std::string blue{"1"};
  std::string black{"2"};
  std::string orange{"3"};
};

struct CargoDecision
{
  bool accepted{false};
  DropSide drop_side{DropSide::None};
};

// 按物块类别与趟次规则判定是否允许抓取及目标投放半区。
CargoDecision evaluateCargoPolicy(
  const std::string & class_id,
  const CargoIds & ids,
  TripPhase trip_phase,
  std::uint32_t delivered_supply_count,
  std::uint32_t max_supply_count = 2U);

}  // namespace omni_control_mission

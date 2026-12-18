#pragma once

#include <cstdint>
#include <string>

namespace omni_control_mission
{

enum class TripPhase : std::uint8_t
{
  First = 0U,
  Subsequent = 1U
};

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

CargoDecision evaluateCargoPolicy(
  const std::string & class_id,
  const CargoIds & ids,
  TripPhase trip_phase,
  std::uint32_t delivered_supply_count,
  std::uint32_t max_supply_count = 2U);

}  // namespace omni_control_mission

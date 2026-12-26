#pragma once
// 货物件数和组合拒绝。不保存流程，不访问 ROS。

// ---- 货物规则 ----
// 职责：件数和组合拒绝，不保存流程、不访问 ROS。
// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0
// 货物组合与生产件数的唯一规则定义；不保存流程状态、不访问 ROS，也不提交运输。

#include <cstdint>

namespace cargo
{
struct Counts
{
  std::uint32_t green{0}, blue{0}, black{0}, orange{0}, other{0};
};

// 单位为件；相加前提升到 64 位，多个 uint32 极值不会回绕。
constexpr std::uint64_t supplyCount(const Counts & counts) noexcept
{
  return static_cast<std::uint64_t>(counts.green) + counts.black;
}

constexpr std::uint64_t totalCount(const Counts & counts) noexcept
{
  return supplyCount(counts) + counts.blue + counts.orange + counts.other;
}

// 选块时预测闭爪组合，抓取后按新鲜检测验收。两处使用相同的颜色和单爪容量规则。
constexpr const char * pickupRejection(
  const Counts & counts, bool first, bool single_green, std::uint32_t capacity,
  const Counts & edge = {}) noexcept
{
  if (counts.blue > 0 || edge.blue > 0) {return "blue in ROI";}
  if (counts.other > 0 || edge.other > 0) {return "unknown class in ROI";}
  const auto total = totalCount(counts);
  if (total == 0) {return "empty ROI";}
  const auto total_with_edge = total + totalCount(edge);
  if ((counts.orange > 0 || edge.orange > 0) &&
    (counts.orange != 1 || total_with_edge != 1))
  {
    return "orange must be exactly one and alone";
  }
  if (first) {
    if (counts.orange > 0 || edge.orange > 0 || counts.black > 0 || edge.black > 0) {
      return "first trip only green";
    }
    if (single_green && static_cast<std::uint64_t>(counts.green) + edge.green != 1U) {
      return "first trip requires one green";
    }
  }
  if (capacity != 0 && supplyCount(counts) + supplyCount(edge) > capacity) {
    return "per-trip target limit exceeded";
  }
  return nullptr;
}
}  // namespace cargo

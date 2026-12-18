// 不依赖 GTest 和 Eigen 的目标选择主机测试。只链接 selector.cpp。
#include "tracking/selector.hpp"

#include <cassert>
#include <iostream>
#include <limits>
#include <string>

namespace {

RecognitionDetection makeBox(
  std::size_t index, double center_x, double center_y, const std::string & class_id)
{
  RecognitionDetection detection;
  detection.id = std::to_string(index);
  detection.input_index = index;
  detection.box = PixelBox{center_x, center_y, 40.0, 40.0, 0.0};
  detection.hypothesis = RecognitionHypothesis{class_id, 0.9};
  return detection;
}

TargetSelector makeSelector(double blue_ratio, bool with_points)
{
  std::vector<double> points;
  if (with_points) {
    points = {5.0, 10.0, 15.0};
  }
  return TargetSelector(1000, 1000, blue_ratio, {0, 2, 3}, 1, {}, points);
}

// 首趟只保留绿色（类别 "0"），黑块和橙块即使更靠近画面底边也不入选。
void checkFirstTrip()
{
  auto selector = makeSelector(0.10, true);
  selector.setFirstClass("0");
  assert(selector.setLaterTransports(false));
  const auto orange = makeBox(0, 500, 920, "3");
  const auto black = makeBox(1, 500, 900, "2");
  const auto green = makeBox(2, 500, 400, "0");
  const auto picked = selector.select({orange, black, green});
  assert(picked.has_value());
  assert(*picked == 2u);
  assert(!selector.select({orange, black}).has_value());
}

// 后续趟次同时权衡比赛分、到底边中心的距离，以及邻块拥挤。
void checkLaterTripTradeoff()
{
  auto selector = makeSelector(0.05, true);
  assert(selector.setLaterTransports(false));
  assert(selector.setLaterTransports(true));
  selector.reset();

  const auto green = makeBox(0, 500, 840, "0");
  const auto black = makeBox(1, 500, 800, "2");
  auto orange = makeBox(2, 500, 780, "3");
  // 黑块分更高，近距离的绿块压不过分差。
  assert(selector.select({green, black}) == 1u);
  selector.reset();
  // 橙块分最高，略远一点仍然胜出。
  assert(selector.select({black, orange}) == 2u);
  selector.reset();
  // 橙块离底边太远时，距离代价盖过分数，改选绿块。
  orange.box.center_y = 390;
  assert(selector.select({green, orange}) == 0u);

  selector.reset();
  const auto nearby = makeBox(0, 500, 840, "0");
  const auto isolated = makeBox(1, 500, 640, "0");
  const auto neighbour = makeBox(2, 515, 810, "2");
  assert(selector.select({nearby, isolated}) == 0u);
  selector.reset();
  // 贴着近处绿块的邻居把拥挤代价抬高，孤立绿块反而更优。
  assert(selector.select({nearby, isolated, neighbour}) == 1u);
}

// 蓝色障碍在两个轴上的间隙都小于 blue_min_distance_ratio 时挡住候选。
void checkBlueObstacle()
{
  auto selector = makeSelector(0.10, false);
  selector.setLaterTransports(true);
  const auto green = makeBox(0, 500, 800, "0");
  const auto near_blue = makeBox(1, 560, 800, "1");
  assert(!selector.select({green, near_blue}).has_value());

  selector.reset();
  const auto far_blue = makeBox(1, 900, 800, "1");
  assert(selector.select({green, far_blue}) == 0u);

  selector.reset();
  const auto black = makeBox(2, 150, 700, "2");
  assert(selector.select({green, near_blue, black}) == 2u);
}

// 物资配额到顶后不再选绿块和黑块，橙块仍可选。
void checkSupplyQuota()
{
  auto selector = makeSelector(0.10, true);
  selector.setLaterTransports(true);
  selector.setSupplyClasses({0, 2});
  // 绿块和黑块横向分开，避免拥挤代价盖过分数差；橙块离底边更远。
  const auto green = makeBox(0, 650, 900, "0");
  const auto black = makeBox(1, 500, 800, "2");
  const auto orange = makeBox(2, 500, 400, "3");
  assert(selector.select({green, black, orange}) == 1u);
  selector.reset();
  assert(selector.setSupplyQuotaReached(true));
  assert(selector.select({green, black, orange}) == 2u);
  selector.reset();
  assert(!selector.select({green, black}).has_value());
}

// 已锁且合规的目标不因邻块分更高切换。
void checkLockedTargetStaysOverBetterNeighbour()
{
  auto selector = makeSelector(0.05, true);
  selector.setLaterTransports(true);
  const auto green = makeBox(0, 500, 800, "0");
  const auto orange = makeBox(1, 500, 800, "3");
  // 先只有绿块，锁定后即使同位置的橙块分更高也保持绿块。
  assert(selector.select({green}) == 0u);
  assert(selector.select({green, orange}) == 0u);
}

// 短暂丢失两帧只等旧目标且不输出选择；旧目标返回后继续锁定，连续丢失超两帧才解锁。
void checkLockLostAndPersistentLoss()
{
  auto selector = makeSelector(0.05, true);
  const auto green = makeBox(0, 500, 800, "0");
  const auto orange = makeBox(1, 500, 800, "3");
  assert(selector.select({green}) == 0u);
  // 两帧看不到绿块：不返回任何选择，也不能换成分数更高的橙块。
  assert(!selector.select({orange}).has_value());
  assert(!selector.select({orange}).has_value());
  // 绿块在等待期内回来，仍选绿块。
  assert(selector.select({green, orange}) == 0u);
  // 再次短暂丢失重新计数，两帧后第三帧才允许解锁并选橙块。
  assert(!selector.select({orange}).has_value());
  assert(!selector.select({orange}).has_value());
  auto orange_alone = orange;
  orange_alone.input_index = 0;
  assert(selector.select({orange_alone}) == 0u);
}

// 蓝块挡住锁定目标时当帧解锁，并可直接选择另一个安全目标。
void checkBlueBlockUnlocksImmediately()
{
  auto selector = makeSelector(0.10, true);
  const auto green = makeBox(0, 500, 800, "0");
  const auto orange = makeBox(1, 500, 400, "3");
  const auto blue = makeBox(2, 500, 800, "1");
  assert(selector.select({green}) == 0u);
  // 输入索引 1 的橙块安全；绿块被同位置的蓝块挡住，不能继续占锁。
  assert(selector.select({green, orange, blue}) == 1u);
}

// 重复 ID 按输入顺序保留最后一个合规框，输出原始检测索引。
void checkLockWithDuplicateIds()
{
  auto selector = makeSelector(0.10, true);
  const auto green = makeBox(7, 500, 800, "0");
  auto last_safe = makeBox(24, 750, 800, "0");
  last_safe.id = green.id;
  auto blocked = makeBox(31, 200, 800, "0");
  blocked.id = green.id;
  const auto blue = makeBox(42, 200, 800, "1");
  assert(selector.select({green}) == 7u);
  assert(selector.select({green, last_safe, blocked, blue}) == 24u);
  assert(selector.select({last_safe, green, blocked, blue}) == 7u);
}

// 锁定复核仍拒绝计算溢出的代价，并在同一帧选择其他安全目标。
void checkLockRejectsNonfiniteCost()
{
  SelectionPolicy policy;
  policy.lateral_weight = std::numeric_limits<double>::max();
  TargetSelector selector(1000, 1000, 0.05, {0, 2, 3}, 1, policy);
  const auto green = makeBox(7, 500, 800, "0");
  auto overflowing = makeBox(24, 3000, 800, "0");
  overflowing.id = green.id;
  const auto orange = makeBox(42, 500, 300, "3");
  assert(selector.select({green}) == 7u);
  assert(selector.select({green, overflowing, orange}) == 7u);
  assert(selector.select({overflowing, orange}) == 42u);
}

// 同 ID 的检测仍存在但类别失去首趟资格时立即重选。
void checkLockRejectsIneligibleClass()
{
  auto selector = makeSelector(0.05, true);
  selector.setLaterTransports(false);
  const auto green = makeBox(7, 500, 800, "0");
  auto black = makeBox(24, 500, 800, "2");
  black.id = green.id;
  const auto other_green = makeBox(42, 500, 400, "0");
  assert(selector.select({green}) == 7u);
  assert(selector.select({black, other_green}) == 42u);
}

// 任务阶段切换立即清锁；新阶段按当前画面重新择优，不沿用旧 ID。
void checkPhaseChangeClearsLock()
{
  auto selector = makeSelector(0.05, true);
  assert(selector.setLaterTransports(false));
  const auto green = makeBox(0, 500, 800, "0");
  const auto orange = makeBox(1, 500, 800, "3");
  assert(selector.select({green}) == 0u);
  assert(selector.setLaterTransports(true));
  assert(selector.select({green, orange}) == 1u);
  // 显式 reset 也立即解锁，不等两帧丢失。
  selector.reset();
  const auto black = makeBox(0, 500, 800, "2");
  assert(selector.select({black}) == 0u);
}

}  // namespace

int main()
{
  checkFirstTrip();
  checkLaterTripTradeoff();
  checkBlueObstacle();
  checkSupplyQuota();
  checkLockedTargetStaysOverBetterNeighbour();
  checkLockLostAndPersistentLoss();
  checkBlueBlockUnlocksImmediately();
  checkLockWithDuplicateIds();
  checkLockRejectsNonfiniteCost();
  checkLockRejectsIneligibleClass();
  checkPhaseChangeClearsLock();
  std::cout << "test_selector_host PASSED\n";
  return 0;
}

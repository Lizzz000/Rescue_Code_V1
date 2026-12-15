// 不依赖 GTest 和 Eigen 的目标选择主机测试。只链接 selector.cpp。
#include "tracking/selector.hpp"

#include <cassert>
#include <iostream>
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

// 已选轨迹要一直保留，直到新候选的代价好过 switch_margin。
void checkSwitchMargin()
{
  auto selector = makeSelector(0.05, false);
  selector.setLaterTransports(true);
  auto larger = makeBox(0, 500, 50, "2");
  auto smaller = makeBox(1, 500, 50, "2");
  larger.id = "9007199254740993";
  smaller.id = "9007199254740992";
  // 代价相同，取数值较小的轨迹 ID。
  assert(selector.select({larger, smaller}) == 1u);
  // 40 像素对应的归一化改进小于 0.05，继续留在原轨迹。
  larger.box.center_y += 40;
  assert(selector.select({larger, smaller}) == 1u);
  // 再近 20 像素后，改进超过 switch_margin，才允许切换。
  larger.box.center_y += 20;
  assert(selector.select({larger, smaller}) == 0u);
}

}  // namespace

int main()
{
  checkFirstTrip();
  checkLaterTripTradeoff();
  checkBlueObstacle();
  checkSupplyQuota();
  checkSwitchMargin();
  std::cout << "test_selector_host PASSED\n";
  return 0;
}

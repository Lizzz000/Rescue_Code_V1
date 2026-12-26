// 不依赖 GTest 和 Eigen 的目标选择主机测试。只链接 target_selector.cpp。
#include "tracking/target_selector.hpp"

#include <cassert>
#include <iostream>
#include <limits>
#include <stdexcept>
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

TargetSelector makeSelector(bool with_points)
{
  std::vector<double> points;
  if (with_points) {
    points = {5.0, 10.0, 15.0};
  }
  return TargetSelector(1000, 1000, {0, 2, 3}, 1, {}, points);
}

// 首趟只保留绿色（类别 "0"），黑块和橙块即使更靠近画面底边也不入选。
void checkFirstTrip()
{
  auto selector = makeSelector(true);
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

// 按夹取行程、比赛分和实际夹口内的相邻物块选取。
void checkLaterTripTradeoff()
{
  auto selector = makeSelector(true);
  assert(selector.setLaterTransports(false));
  assert(selector.setLaterTransports(true));
  selector.reset();

  const auto green = makeBox(0, 500, 840, "0");
  auto black = makeBox(1, 500, 800, "2");
  auto orange = makeBox(2, 580, 780, "3");
  // 黑块分更高，近距离的绿块压不过分差。
  assert(selector.select({green, black}) == 1u);
  selector.reset();
  // 橙块分最高，略远一点仍然胜出。
  black.box.center_x = 420;
  assert(selector.select({black, orange}) == 2u);
  selector.reset();
  // 橙块离底边太远时，距离代价盖过分数，改选绿块。
  orange.box.center_y = 390;
  assert(selector.select({green, orange}) == 0u);

  selector.reset();
  const auto nearby = makeBox(0, 500, 840, "0");
  const auto isolated = makeBox(1, 610, 800, "0");
  const auto neighbour = makeBox(2, 515, 810, "2");
  assert(selector.select({nearby, isolated}) == 0u);
  selector.reset();
  // 贴着近处绿块的邻居把拥挤代价抬高，孤立绿块反而更优。
  assert(selector.select({nearby, isolated, neighbour}) == 1u);
}

// 蓝块进入预期夹口时排除目标，侧向安全的物块仍可选。
void checkBlueObstacle()
{
  auto selector = makeSelector(false);
  selector.setLaterTransports(true);
  const auto green = makeBox(0, 500, 800, "0");
  const auto near_blue = makeBox(1, 610, 800, "1");
  assert(!selector.select({green, near_blue}).has_value());

  selector.reset();
  const auto far_blue = makeBox(1, 900, 800, "1");
  assert(selector.select({green, far_blue}) == 0u);

  selector.reset();
  const auto black = makeBox(2, 150, 700, "2");
  assert(selector.select({green, near_blue, black}) == 2u);
}

// 选取到达夹口最省动作的目标，同时考虑接近路径和混夹风险。
void checkPickupPath()
{
  auto selector = makeSelector(false);
  const auto aligned = makeBox(7, 500, 800, "0");
  const auto too_close = makeBox(11, 500, 965, "0");
  assert(selector.select({too_close, aligned}) == 7u);

  selector.reset();
  // 蓝块与目标框在画面上分开，却位于夹爪前进路径中。
  const auto far = makeBox(9, 500, 365, "2");
  const auto blue = makeBox(12, 500, 600, "1");
  assert(!selector.select({far, blue}));
  assert(selector.select({far}) == 9u);
  assert(!selector.select({far}, {blue.box}));

  selector.reset();
  const auto good = makeBox(13, 720, 650, "0");
  const auto mixed = makeBox(10, 505, 806, "3");
  assert(selector.select({aligned, mixed, good}) == 13u);
  selector.reset();
  assert(!selector.select({aligned, mixed}));

  // 目标已锁定后新发现第二块时，也要重算闭爪组合。
  selector.setLaterTransports(false);
  assert(selector.select({aligned}) == 7u);
  const auto neighbour = makeBox(8, 525, 790, "0");
  assert(selector.select({aligned, neighbour, good}) == 13u);
  selector.reset();
  assert(!selector.select({aligned, neighbour}));
  selector.setLaterTransports(true);
  assert(selector.select({aligned, neighbour}));

  // 闭爪位置旁的蓝块即使不在夹口正中，进入验收窗口也必须提前换目标。
  selector.reset();
  const auto edge_blue = makeBox(10, 610, 750, "1");
  assert(!selector.select({aligned, edge_blue}));
}

// 已锁且合规的目标不因邻块分更高切换。
void checkLockedTargetStaysOverBetterNeighbour()
{
  auto selector = makeSelector(true);
  selector.setLaterTransports(true);
  const auto green = makeBox(0, 500, 800, "0");
  const auto orange = makeBox(1, 600, 800, "3");
  // 先只有绿块，锁定后即使旁边的橙块分更高也保持绿块。
  assert(selector.select({green}) == 0u);
  assert(selector.select({green, orange}) == 0u);
}

// 短暂丢失两帧只等旧目标且不输出选择；旧目标返回后继续锁定，连续丢失超两帧才解锁。
void checkLockLostAndPersistentLoss()
{
  auto selector = makeSelector(true);
  const auto green = makeBox(0, 500, 800, "0");
  const auto orange = makeBox(1, 600, 800, "3");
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
  auto selector = makeSelector(true);
  const auto green = makeBox(0, 500, 800, "0");
  const auto orange = makeBox(1, 280, 400, "3");
  const auto blue = makeBox(2, 610, 800, "1");
  assert(selector.select({green}) == 0u);
  // 输入索引 1 的橙块安全；绿块被同位置的蓝块挡住，不能继续占锁。
  assert(selector.select({green, orange, blue}) == 1u);
}

// 重复 ID 按输入顺序保留最后一个合规框，输出原始检测索引。
void checkLockWithDuplicateIds()
{
  auto selector = makeSelector(true);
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

// 锁定复核跳过非有限输入，重复 ID 的合法轨迹仍可用。
void checkLockRejectsNonfiniteCost()
{
  SelectionPolicy policy;
  policy.target_x = 0.5;
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1, policy);
  const auto green = makeBox(7, 500, 800, "0");
  auto overflowing = makeBox(24, std::numeric_limits<double>::infinity(), 800, "0");
  overflowing.id = green.id;
  const auto orange = makeBox(42, 500, 300, "3");
  assert(selector.select({green}) == 7u);
  assert(selector.select({green, overflowing, orange}) == 7u);
  assert(!selector.select({overflowing, orange}));
}

// 同 ID 的检测仍存在但类别失去首趟资格时立即重选。
void checkLockRejectsIneligibleClass()
{
  auto selector = makeSelector(true);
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
  auto selector = makeSelector(true);
  assert(selector.setLaterTransports(false));
  const auto green = makeBox(0, 500, 800, "0");
  const auto orange = makeBox(1, 600, 800, "3");
  assert(selector.select({green}) == 0u);
  assert(selector.setLaterTransports(true));
  auto separated = green;
  separated.box.center_x = 390;
  assert(selector.select({separated, orange}) == 1u);
  // 显式 reset 也立即解锁，不等两帧丢失。
  selector.reset();
  const auto black = makeBox(0, 500, 800, "2");
  assert(selector.select({black}) == 0u);
}

template <typename Fn>
void expectInvalidArgument(Fn && fn)
{
  bool threw = false;
  try {
    fn();
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);
}

// setFirstClass 规范化前导零并拒绝非法类别字符串。
void checkFirstClassCanonicalizationAndValidation()
{
  auto selector = makeSelector(true);
  assert(selector.setLaterTransports(false));
  const auto green = makeBox(0, 500, 800, "0");
  const auto black = makeBox(1, 800, 800, "2");
  assert(selector.select({green, black}) == 0u);

  // "00" 与默认首趟类别 "0" 等价，不应清除既有锁定。
  selector.setFirstClass("00");
  assert(selector.select({green, black}) == 0u);

  // "02" 规范化为 "2" 并清除旧锁定，使类别 "2" 成为首趟目标。
  selector.setFirstClass("02");
  assert(selector.select({green, black}) == 1u);

  for (const char * bad : {"", "abc", "-1", "0a", " 0"}) {
    expectInvalidArgument([&selector, bad]() {selector.setFirstClass(bad);});
  }
}

// 构造函数拒绝重复候选类别、非法 ROI 与非法相机参数。
void checkConstructorValidation()
{
  expectInvalidArgument([]() {
    TargetSelector(1000, 1000, {0, 2, 0}, 1);
  });

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  {
    SelectionPolicy bad_roi;
    bad_roi.roi.width = 0.0;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_roi);});
    bad_roi.roi.width = -0.1;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_roi);});
    bad_roi.roi.width = 0.3;
    bad_roi.roi.height = 0.0;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_roi);});
    bad_roi.roi.height = nan;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_roi);});
    bad_roi.roi.height = 0.32;
    bad_roi.roi.x = inf;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_roi);});
  }

  {
    SelectionPolicy bad_cam;
    bad_cam.camera.fx_px = 0.0;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_cam);});
    bad_cam.camera.fx_px = 780.0;
    bad_cam.camera.fy_px = -10.0;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_cam);});
    bad_cam.camera.fy_px = 780.0;
    bad_cam.camera.z_m = bad_cam.camera.plane_z_m;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_cam);});
    bad_cam.camera.z_m = bad_cam.camera.plane_z_m - 0.05;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_cam);});
    bad_cam.camera.z_m = 0.25;
    bad_cam.camera.plane_z_m = nan;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_cam);});
    bad_cam.camera.plane_z_m = 0.03;
    bad_cam.camera.pitch_rad = nan;
    expectInvalidArgument([&]() {TargetSelector(1000, 1000, {0, 2, 3}, 1, bad_cam);});
  }
}

// 蓝块在夹口扫掠走廊（含大横差先横移再前进）中应阻止对应目标。
void checkBlueCorridorBlocking()
{
  SelectionPolicy policy;
  const auto & cam = policy.camera;
  TargetSelector selector(
    static_cast<std::int64_t>(cam.image_width_px),
    static_cast<std::int64_t>(cam.image_height_px),
    {0, 2, 3}, 1, policy, {5.0, 10.0, 15.0});

  const auto makeBodyBox = [&](std::size_t idx, const std::string & cls, double fwd, double left) {
      double u = 0.0, v = 0.0;
      assert(cam.bodyToImage(fwd, left, u, v));
      return makeBox(idx, u * cam.image_width_px, v * cam.image_height_px, cls);
    };

  // 目标位于左前方（大横差 >= lateral_gate_norm），机器先横移到 left=0.14 再前进。
  const auto target_orange = makeBodyBox(0, "3", 0.50, 0.14);
  const auto safe_green = makeBodyBox(1, "0", 0.45, -0.18);
  // 蓝块放在横移后的前进走廊中段 (forward=0.35, left=0.14)，阻止橙块而不影响右侧绿块。
  const auto corridor_blue = makeBodyBox(2, "1", 0.35, 0.14);
  assert(selector.select({target_orange, safe_green}, {corridor_blue.box}) == 1u);

  // 若蓝块只留在对角线上、未在横移后前进走廊内，则不应误拦橙块。
  selector.reset();
  const auto off_corridor_blue = makeBodyBox(2, "1", 0.35, 0.04);
  assert(selector.select({target_orange, safe_green}, {off_corridor_blue.box}) == 0u);

  const auto lateral = makeBodyBox(3, "1", 0.16, 0.06);
  assert(!selector.select({target_orange}, {lateral.box}));
  const auto near = makeBodyBox(4, "0", 0.10, 0.08);
  assert(!selector.select({near}, {makeBodyBox(5, "1", 0.16, 0.02).box}));
  const auto diagonal = makeBodyBox(6, "0", 0.50, 0.06);
  assert(!selector.select({diagonal}, {makeBodyBox(7, "1", 0.34, -0.015).box}));
  // 近目标先斜向后退，随后前伸。只在假想横移段上的蓝块不应阻挡。
  const auto reverse = makeBodyBox(9, "0", 0.11, 0.14);
  assert(!selector.select({reverse}, {makeBodyBox(10, "1", 0.05, 0.14).box}));
  assert(selector.select({reverse}, {makeBodyBox(11, "1", 0.199, 0.11).box}) == 9u);
  auto invalid = corridor_blue;
  invalid.hypothesis->score = 0.1;
  assert(!eligibleBlueObstacle(invalid, 0.25f));
  invalid.hypothesis->score = 0.9;
  invalid.box.width = 0;
  assert(!eligibleBlueObstacle(invalid, 0.25f));
  invalid.box.width = 40;
  invalid.box.center_x = std::numeric_limits<double>::quiet_NaN();
  assert(!eligibleBlueObstacle(invalid, 0.25f));
  assert(eligibleBlueObstacle(corridor_blue, 0.25f));
  const auto unknown = makeBodyBox(8, "8", 0.50, 0.06);
  assert(!selector.select({diagonal, unknown}));
  assert(!selector.select({unknown}));
}

}  // namespace

int main()
{
  checkPickupPath();
  checkFirstTrip();
  checkLaterTripTradeoff();
  checkBlueObstacle();
  checkLockedTargetStaysOverBetterNeighbour();
  checkLockLostAndPersistentLoss();
  checkBlueBlockUnlocksImmediately();
  checkLockWithDuplicateIds();
  checkLockRejectsNonfiniteCost();
  checkLockRejectsIneligibleClass();
  checkPhaseChangeClearsLock();
  checkFirstClassCanonicalizationAndValidation();
  checkConstructorValidation();
  checkBlueCorridorBlocking();
  std::cout << "test_selector_host PASSED\n";
  return 0;
}

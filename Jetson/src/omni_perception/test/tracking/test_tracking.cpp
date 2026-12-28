#include <gtest/gtest.h>
#include "tracking/seg_tracker.hpp"
#include "omni_interfaces/common/core/frame_gate.hpp"
#include <set>

namespace {
RecognitionDetection detection(double x, const std::string & category = "0002")
{
  RecognitionDetection result;
  result.id = "source";
  result.box = {x, 50, 40, 40, 0};
  result.hypothesis = RecognitionHypothesis{category, 0.9};
  return result;
}

RecognitionDetection candidate(
  std::size_t index, double x, double y, const std::string & category, double confidence)
{
  auto result = detection(x, category);
  result.id = std::to_string(index);
  result.input_index = index;
  result.box.center_y = y;
  result.hypothesis->score = confidence;
  return result;
}

SegTracker tracker()
{
  return SegTracker(TrackerParameters::validated(.3, 30, 1, .3, 3, .2, true));
}
}

TEST(TrackingAdapter, NewClassesAndResetRequireContinuousHits)
{
  SegTracker core(TrackerParameters::validated(.3, 30, 3, .3, 3, .2, true));
  for (int pass = 0; pass < 2; ++pass) {
    const auto green = detection(40, "0");
    const auto black = detection(140, "2");
    EXPECT_TRUE(core.update({green}).empty());
    EXPECT_TRUE(core.update({green}).empty());
    ASSERT_EQ(core.update({green, black}).size(), 1u);
    ASSERT_EQ(core.update({green, black}).size(), 1u);
    ASSERT_EQ(core.update({green, black}).size(), 2u);
    core.reset();
  }
}

TEST(TrackingAdapter, IntegerIdentitySurvivesAllGeometryPrecisionBoundaries)
{
  const auto saved = KalmanBoxTracker::count.load();
  for (const std::uint64_t base : {16777214ULL, 2147483645ULL, 9007199254740991ULL}) {
    KalmanBoxTracker::count.store(base);
    auto core = tracker();
    const auto output = core.update({detection(40), detection(140), detection(240)});
    std::set<std::string> ids;
    for (const auto & item : output) {
      ids.insert(item.id);
      ASSERT_TRUE(item.hypothesis);
      EXPECT_EQ(item.hypothesis->class_id, "2");
      EXPECT_DOUBLE_EQ(item.box.width, 40);
      EXPECT_DOUBLE_EQ(item.box.height, 40);
      EXPECT_FLOAT_EQ(item.hypothesis->score, .9f);
    }
    EXPECT_EQ(ids, (std::set<std::string>{std::to_string(base + 1), std::to_string(base + 2),
      std::to_string(base + 3)}));
  }
  KalmanBoxTracker::count.store(saved);
}

TEST(TrackingAdapter, ClassesAndSessionResetRetainIndependentIdentities)
{
  auto core = tracker();
  const auto first = core.update({detection(40, "0"), detection(140, "2"), detection(240, "3")});
  ASSERT_EQ(first.size(), 3u);
  std::set<std::string> ids;
  for (const auto & item : first) ids.insert(item.id);
  EXPECT_EQ(ids.size(), 3u);
  const auto next = core.update({detection(241, "3"), detection(141, "2"), detection(41, "0")});
  ASSERT_EQ(next.size(), 3u);
  for (std::size_t i = 0; i < first.size(); ++i) EXPECT_EQ(next[i].id, first[i].id);
  core.reset();
  const auto reset = core.update({detection(40, "0")});
  ASSERT_EQ(reset.size(), 1u);
  EXPECT_EQ(ids.count(reset[0].id), 0u);
}

TEST(TrackingAdapter, EmptyFramesAndMalformedInputDoNotPublishPredictions)
{
  auto core = tracker();
  const auto first = core.update({detection(40)});
  ASSERT_EQ(first.size(), 1u);
  EXPECT_TRUE(core.update({}).empty());
  auto malformed = detection(40);
  malformed.box.width = 0;
  EXPECT_TRUE(core.update({malformed}).empty());
  const auto next = core.update({detection(40)});
  ASSERT_EQ(next.size(), 1u);
  EXPECT_EQ(next[0].id, first[0].id);
}

TEST(TrackingAdapter, ReusedClassBufferOnlyProcessesCurrentRows)
{
  auto core = tracker();
  RecognitionDetections crowded;
  for (int i = 0; i < 9; ++i) {
    crowded.push_back(detection(60 + 80 * i));
  }
  const auto first = core.update(crowded.size(), [&crowded](std::size_t i) -> const RecognitionDetection & {
      return crowded[i];
    });
  ASSERT_EQ(first.size(), crowded.size());
  const auto next = core.update({crowded.back()});
  ASSERT_EQ(next.size(), 1u);
  EXPECT_DOUBLE_EQ(next[0].box.center_x, crowded.back().box.center_x);
  EXPECT_TRUE(core.update({}).empty());
}

TEST(TargetSelection, LargeNumericIdentitiesRetainTieAndLockSemantics)
{
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1);
  auto larger = detection(500), smaller = detection(500);
  larger.id = "9007199254740993";
  smaller.id = "9007199254740992";
  smaller.input_index = 1;
  // 代价相同取数值较小的轨迹 ID。
  EXPECT_EQ(selector.select({larger, smaller}), 1u);
  // 已锁目标不因邻块分数更高而切换。
  larger.box.center_y += 40;
  EXPECT_EQ(selector.select({larger, smaller}), 1u);
  larger.box.center_y += 60;
  EXPECT_EQ(selector.select({larger, smaller}), 1u);
  // 连续丢失两帧仍等待旧目标；第三帧解锁并按当前画面选 larger。
  EXPECT_FALSE(selector.select({}));
  EXPECT_FALSE(selector.select({}));
  EXPECT_EQ(selector.select({larger}), 0u);
  // reset 立即清锁；代价重新相同时仍按较小数值 ID 决胜。
  larger.box.center_y = smaller.box.center_y;
  selector.reset();
  EXPECT_EQ(selector.select({larger, smaller}), 1u);
}

TEST(TargetSelection, LockedTargetWaitsTwoLostFramesWithoutStaleOutput)
{
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1, {}, {5, 10, 15});
  const auto green = candidate(0, 500, 800, "0", .95);
  const auto orange = candidate(1, 590, 800, "3", .95);
  ASSERT_EQ(selector.select({green}), 0u);
  // 短暂丢失两帧：返回空目标而不发旧坐标，也不改选分数更高的橙块。
  EXPECT_FALSE(selector.select({orange}));
  EXPECT_FALSE(selector.select({orange}));
  // 旧目标在等待期内回来，锁定保持。
  EXPECT_EQ(selector.select({green, orange}), 0u);
  // 重新丢失两帧仍等待；第三帧才解锁并选橙块。
  EXPECT_FALSE(selector.select({orange}));
  EXPECT_FALSE(selector.select({orange}));
  auto orange_alone = orange;
  orange_alone.input_index = 0;
  EXPECT_EQ(selector.select({orange_alone}), 0u);
}

TEST(TargetSelection, BlueBlockingUnlocksImmediatelyAndPhaseResetDropsLock)
{
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1, {}, {5, 10, 15});
  const auto green = candidate(0, 500, 800, "0", .95);
  const auto orange = candidate(1, 280, 400, "3", .95);
  const auto blue = candidate(2, 610, 800, "1", .95);
  ASSERT_EQ(selector.select({green}), 0u);
  // 锁定目标被蓝块挡住时当帧解锁，可立即选择同一帧中的安全目标。
  EXPECT_EQ(selector.select({green, orange, blue}), 1u);
  // 首趟资格切换会立即清掉后续趟次的锁定，不等丢失帧。
  EXPECT_TRUE(selector.setLaterTransports(false));
  const auto green_first = candidate(0, 500, 800, "0", .95);
  EXPECT_EQ(selector.select({green_first}), 0u);
}

TEST(TargetSelection, BlueObstacleOverridesPreviousIdentityAndTripEligibility)
{
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1);
  auto first = detection(500, "0"), later = detection(700, "2");
  first.id = "16777217";
  later.id = "16777218";
  later.input_index = 1;
  EXPECT_TRUE(selector.setLaterTransports(false));
  EXPECT_FALSE(selector.setLaterTransports(false));
  EXPECT_EQ(selector.select({first, later}), 0u);
  auto blue = first;
  blue.id = "blue";
  blue.input_index = 2;
  blue.hypothesis->class_id = "1";
  EXPECT_FALSE(selector.select({first, later, blue}));
  EXPECT_TRUE(selector.setLaterTransports(true));
  EXPECT_EQ(selector.select({first, later, blue}), 1u);
}

TEST(TargetSelection, CompetitionPointsTradeOffAgainstDistance)
{
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1, {}, {5, 10, 15});
  const auto green = candidate(0, 500, 840, "0", .95);
  auto black = candidate(1, 500, 800, "2", .6);
  auto orange = candidate(2, 500, 780, "3", .55);
  EXPECT_EQ(selector.select({green, black}), 1u);
  selector.reset();
  black.box.center_x = 410;
  EXPECT_EQ(selector.select({black, orange}), 2u);
  selector.reset();
  orange.box.center_y = 390;
  EXPECT_EQ(selector.select({green, orange}), 0u);
  selector.reset();
  orange.box.center_y = 780;
  black.box.center_x = 500;
  const auto isolated_green = candidate(0, 500, 580, "0", .95);
  EXPECT_EQ(selector.select({isolated_green, black, orange}), 0u);
  selector.reset();
  selector.setLaterTransports(false);
  orange.box.center_y = 870;
  EXPECT_FALSE(selector.select({green, black, orange}));
  EXPECT_EQ(selector.select({green}), 0u);
}

TEST(TargetSelection, NearbyCargoCountsOnEveryTrip)
{
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1);
  const auto nearby = candidate(0, 500, 840, "0", .95);
  const auto isolated = candidate(1, 610, 800, "0", .85);
  const auto neighbour = candidate(2, 515, 810, "2", .6);
  for (const bool later : {false, true}) {
    selector.setLaterTransports(later);
    selector.reset();
    EXPECT_EQ(selector.select({nearby, isolated}), 0u);
    selector.reset();
    EXPECT_EQ(selector.select({nearby, isolated, neighbour}), 1u);
  }
}

TEST(TargetSelection, CrowdingIncreasesWithNeighbourCountAndProximity)
{
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1);
  const auto left = candidate(0, 350, 800, "0", .9);
  const auto right = candidate(1, 650, 800, "0", .9);
  const auto left_neighbour = candidate(2, 350, 770, "2", .9);
  const auto right_neighbour = candidate(3, 650, 750, "2", .9);
  const auto extra_neighbour = candidate(4, 650, 720, "3", .9);
  EXPECT_EQ(selector.select({left, right, left_neighbour, right_neighbour}), 1u);
  selector.reset();
  EXPECT_EQ(selector.select({left, right, left_neighbour, right_neighbour, extra_neighbour}), 0u);
}

TEST(TargetSelection, PointsMustMatchTheCandidateClasses)
{
  EXPECT_THROW((TargetSelector(1000, 1000, {0, 2, 3}, 1, {}, {5, 10})),
    std::invalid_argument);
  EXPECT_THROW((TargetSelector(1000, 1000, {0, 2, 3}, 1, {}, {5, -10, 15})),
    std::invalid_argument);
}

TEST(FrameGate, ClearingHistoryKeepsTheLatestCutoff)
{
  using namespace std::chrono_literals;
  FrameGate gate(0.25);
  const FrameGate::Clock::time_point arrival{};
  EXPECT_TRUE(gate.accepts(1000000000, 1250000000));
  gate.record(1000000000, "front", arrival);
  EXPECT_FALSE(gate.accepts(1000000000, 1100000000));
  EXPECT_FALSE(gate.expired(arrival + 250ms));
  EXPECT_TRUE(gate.expired(arrival + 251ms));
  EXPECT_TRUE(gate.historyChanged(1100000000, "rear"));
  EXPECT_TRUE(gate.historyChanged(1250000001, "front"));

  gate.clear(2000000000);
  gate.clear(1500000000);
  EXPECT_FALSE(gate.expired(arrival + 5s));
  EXPECT_FALSE(gate.accepts(1999999999, 2000000000));
  EXPECT_TRUE(gate.accepts(2000000000, 2000000000));
  EXPECT_FALSE(gate.historyChanged(2000000000, "rear"));
}

TEST(TrackingAdapter, ReactivationAndSameTaskRenewalDiscardQueuedHits)
{
  FrameGate gate(1.0);
  SegTracker core(TrackerParameters::validated(.25, 10, 3, .3, 3, .2, false));
  const auto green = detection(40, "0");
  const auto receive = [&](std::int64_t stamp, std::int64_t now) {
      if (!gate.accepts(stamp, now)) {return RecognitionDetections{};}
      auto output = core.update({green});
      gate.record(stamp, "front", FrameGate::Clock::now());
      return output;
    };
  std::optional<recognition::TaskSession> session;
  for (std::uint64_t epoch = 1; epoch <= 2; ++epoch) {
    const std::int64_t cutoff = 1000000000LL + 200000000LL * epoch;
    recognition::TaskSession next{"seg", epoch, cutoff};
    ASSERT_TRUE(recognition::isNewSession(session, next));
    session = next;
    gate.clear(cutoff);
    core.reset();
    // 更晚收到的旧会话通知不能将激活截止时间倒退。
    gate.clear(cutoff - 150000000);
    EXPECT_TRUE(receive(cutoff - 100000000, cutoff).empty());
    EXPECT_TRUE(receive(cutoff + 1, cutoff + 1).empty());
    EXPECT_TRUE(receive(cutoff + 2, cutoff + 2).empty());
    EXPECT_EQ(receive(cutoff + 3, cutoff + 3).size(), 1u);
    EXPECT_FALSE(recognition::isNewSession(session, next));
  }
}

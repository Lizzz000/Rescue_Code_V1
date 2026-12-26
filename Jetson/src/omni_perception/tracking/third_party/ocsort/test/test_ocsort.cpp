#include <gtest/gtest.h>
#include "OCSort.hpp"
#include "lapjv.hpp"
#include <cstdint>
#include <set>

static Eigen::MatrixXf detection(float x = 10.0f) {
  Eigen::MatrixXf input(1, 6);
  input << x, 10, x + 40, 50, .9f, 0;
  return input;
}

TEST(OCSortCore, GapReplaysOnlyMissingMeasurements) {
  KalmanFilterNew gap(7, 4), reference(7, 4);
  gap.H.leftCols<4>().setIdentity();
  reference.H = gap.H;
  Eigen::VectorXf start(4), middle(4), end(4);
  start << 10, 20, 400, 1;
  middle << 12, 20, 400, 1;
  end << 14, 20, 400, 1;
  gap.update(&start);
  reference.update(&start);
  gap.predict();
  reference.predict();
  gap.update(nullptr);
  reference.update(&middle);
  gap.predict();
  reference.predict();
  gap.update(&end);
  reference.update(&end);
  EXPECT_TRUE(gap.x.isApprox(reference.x));
  EXPECT_TRUE(gap.P.isApprox(reference.P));
}

TEST(OCSortCore, SquareAssignmentAndInvalidRows) {
  std::vector<int> rows, cols;
  EXPECT_EQ(execLapjv({{8, 1}, {2, 6}}, rows, cols, false,
    std::numeric_limits<float>::max(), true), 3.0f);
  EXPECT_EQ(rows, (std::vector<int>{1, 0}));
  EXPECT_EQ(cols, (std::vector<int>{1, 0}));
  EXPECT_THROW(execLapjv({{1, 2}, {3}}, rows, cols, true, 1.0f, true), std::invalid_argument);
}

TEST(OCSortCore, EmptyFramesAgeAndExpireTracks) {
  OCSort tracker(.3f, 2, 1);
  Eigen::MatrixXf empty(0, 6);
  EXPECT_TRUE(tracker.update(empty).empty());
  tracker.update(detection());
  for (int i = 0; i < 3; ++i) EXPECT_TRUE(tracker.update(empty).empty());
  EXPECT_TRUE(tracker.trackers.empty());
}

TEST(OCSortCore, MovingTargetRetainsIdentity) {
  OCSort tracker(.3f, 30, 1);
  auto first = tracker.update(detection());
  ASSERT_EQ(first.size(), 1u);
  for (int i = 1; i < 20; ++i) {
    auto result = tracker.update(detection(10 + i));
    ASSERT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0].id, first[0].id);
    EXPECT_TRUE(result[0].box.allFinite());
  }
}

TEST(OCSortCore, ReappearanceRetainsIdentityWithinMaxAge) {
  OCSort tracker(.3f, 30, 1);
  auto first = tracker.update(detection());
  tracker.update(detection(11));
  tracker.update(detection(12));
  tracker.update(Eigen::MatrixXf(0, 6));
  tracker.update(Eigen::MatrixXf(0, 6));
  auto result = tracker.update(detection(15));
  ASSERT_EQ(result.size(), 1u);
  EXPECT_EQ(result[0].id, first[0].id);
}

TEST(OCSortCore, IndependentInstancesNeverResetIds) {
  OCSort first(.3f, 30, 1);
  const auto a = first.update(detection());
  OCSort second(.3f, 30, 1);
  const auto b = second.update(detection());
  ASSERT_EQ(a.size(), 1u);
  ASSERT_EQ(b.size(), 1u);
  EXPECT_NE(a[0].id, b[0].id);
}

TEST(OCSortCore, RejectsMalformedInput) {
  OCSort tracker(.3f);
  EXPECT_THROW(tracker.update(Eigen::MatrixXf(0, 0)), std::invalid_argument);
}

TEST(OCSortCore, IncludesConfidenceThresholdAndRecoversWeakDetection) {
  OCSort tracker(.3f, 30, 1, .3f, 3, "iou", .2f, true);
  auto input = detection();
  input(0, 4) = .3f;
  const auto first = tracker.update(input);
  ASSERT_EQ(first.size(), 1u);
  input(0, 4) = .2f;
  const auto weak = tracker.update(input);
  ASSERT_EQ(weak.size(), 1u);
  EXPECT_EQ(weak[0].id, first[0].id);
  EXPECT_FLOAT_EQ(weak[0].confidence, .2f);
}

TEST(OCSortCore, DiscardsCollapsedPredictionWithoutLosingOtherTracks) {
  OCSort tracker(.3f, 30, 1);
  Eigen::MatrixXf input(3, 6);
  input.row(0) = detection(10);
  input.row(1) = detection(100);
  input.row(2) = detection(200);
  ASSERT_EQ(tracker.update(input).size(), 3u);
  const auto first_id = tracker.trackers[0].id;
  const auto last_id = tracker.trackers[2].id;
  tracker.trackers[1].kf->x(2) = 0;  // Zero predicted area.
  tracker.trackers[1].kf->x(6) = 0;
  EXPECT_TRUE(tracker.update(Eigen::MatrixXf(0, 6)).empty());
  ASSERT_EQ(tracker.trackers.size(), 2u);
  EXPECT_EQ(tracker.trackers[0].id, first_id);
  EXPECT_EQ(tracker.trackers[1].id, last_id);
}

TEST(OCSortCore, MotionDirectionResolvesAmbiguousOverlap) {
  Eigen::MatrixXf detections(2, 6);
  detections.row(0) = detection(5);
  detections.row(1) = detection(15);
  Eigen::MatrixXf tracks(2, 5);
  tracks.row(0) = detection().leftCols(5);
  tracks.row(1) = tracks.row(0);
  Eigen::MatrixXf velocities(2, 2);
  velocities << 0, -1, 0, 1;
  const auto result = associate(detections, tracks, .3f, velocities, tracks, .2f);
  ASSERT_EQ(std::get<0>(result).size(), 2u);
  EXPECT_TRUE(std::get<1>(result).empty());
  EXPECT_TRUE(std::get<2>(result).empty());
  for (const auto& match : std::get<0>(result)) EXPECT_EQ(match(0), match(1));
}

TEST(OCSortCore, MultipleTargetsKeepIdsAcrossInputReordering) {
  OCSort tracker(.3f, 30, 1);
  Eigen::MatrixXf input(2, 6);
  input.row(0) = detection(10);
  input.row(1) = detection(200);
  const auto first = tracker.update(input);
  ASSERT_EQ(first.size(), 2u);
  input.row(0) = detection(201);
  input.row(1) = detection(11);
  const auto next = tracker.update(input);
  ASSERT_EQ(next.size(), 2u);
  for (const auto& track : next) {
    const auto& previous = track.box(0) > 100 ? first[0] : first[1];
    EXPECT_EQ(track.id, previous.id);
  }
  EXPECT_EQ(tracker.update(detection(12)).size(), 1u);
}

TEST(OCSortCore, IdentityRemainsExactBeyondFloatIntegerPrecision) {
  const auto saved = KalmanBoxTracker::count.load();
  KalmanBoxTracker::count.store(16777214);
  OCSort tracker(.3f, 30, 1);
  Eigen::MatrixXf input(3, 6);
  for (int i = 0; i < 3; ++i) input.row(i) = detection(10 + 100 * i);
  std::set<std::uint64_t> ids;
  for (const auto & track : tracker.update(input)) ids.insert(track.id);
  EXPECT_EQ(ids, (std::set<std::uint64_t>{16777215, 16777216, 16777217}));
  KalmanBoxTracker::count.store(saved);
}

TEST(OCSortCore, IdentityRemainsPositiveAcrossSigned32BitBoundary) {
  const auto saved = KalmanBoxTracker::count.load();
  KalmanBoxTracker::count.store(2147483645);
  OCSort tracker(.3f, 30, 1);
  Eigen::MatrixXf input(3, 6);
  for (int i = 0; i < 3; ++i) input.row(i) = detection(10 + 100 * i);
  std::set<std::uint64_t> ids;
  for (const auto & track : tracker.update(input)) ids.insert(track.id);
  EXPECT_EQ(ids, (std::set<std::uint64_t>{2147483646, 2147483647, 2147483648}));
  KalmanBoxTracker::count.store(saved);
}

TEST(OCSortCore, ByteAndUnmatchedRematchReuseLapHelper) {
  OCSort tracker(.5f, 5, 1, .3f, 3, "iou", .2f, true);
  Eigen::MatrixXf init(2, 6);
  init.row(0) = detection(10.0f);
  init.row(1) = detection(200.0f);
  const auto first = tracker.update(init);
  ASSERT_EQ(first.size(), 2u);

  // Step target 1 at +20 px/frame (IoU = 0.333 >= 0.3) to build Kalman velocity.
  Eigen::MatrixXf step1(2, 6);
  step1 << 10.0f, 10.0f, 50.0f, 50.0f, 0.90f, 0.0f,
           220.0f, 10.0f, 260.0f, 50.0f, 0.90f, 0.0f;
  ASSERT_EQ(tracker.update(step1).size(), 2u);

  Eigen::MatrixXf step2(2, 6);
  step2 << 10.0f, 10.0f, 50.0f, 50.0f, 0.90f, 0.0f,
           240.0f, 10.0f, 280.0f, 50.0f, 0.90f, 0.0f;
  const auto before = tracker.update(step2);
  ASSERT_EQ(before.size(), 2u);

  // Target 0 drops to weak BYTE confidence (second pass).
  // Target 1 snaps back to 225..265: vs Kalman prediction (~260..300) IoU ~ 0.07 < 0.3,
  // while vs last_observation (240..280) IoU ~ 0.45 >= 0.3, forcing the unmatched lapMatch rematch.
  Eigen::MatrixXf next(2, 6);
  next << 11.0f, 10.0f, 51.0f, 50.0f, 0.25f, 0.0f,
          225.0f, 10.0f, 265.0f, 50.0f, 0.90f, 0.0f;
  const auto matched = tracker.update(next);
  ASSERT_EQ(matched.size(), 2u);
  for (const auto & track : matched) {
    const bool right = track.box(0) > 100.0f;
    const auto & previous = (before[0].box(0) > 100.0f) == right ? before[0] : before[1];
    EXPECT_EQ(track.id, previous.id);
  }
}

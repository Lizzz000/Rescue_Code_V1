#include "tracking/tracking.hpp"

#include <cassert>
#include <cmath>
#include <iostream>

namespace
{
void checkOverlap()
{
  Eigen::MatrixXf boxes(4, 5);
  boxes << 0, 0, 4, 4, 1,
           2, 2, 6, 6, 1,
           4, 0, 8, 4, 1,
           1, 1, 1, 1, 1;
  const auto overlap = iou_batch(boxes, boxes.topRows(2));
  assert(overlap.rows() == 4 && overlap.cols() == 2);
  assert(overlap(0, 0) == 1 && overlap(2, 0) == 0);
  assert(std::abs(overlap(1, 0) - 1.0f / 7) < 1e-6f);
  const auto generalized = giou_batch(boxes, boxes);
  assert(std::abs(generalized(1, 0) - (1.0f + 1.0f / 7 - 8.0f / 36) / 2) < 1e-6f);
  assert(generalized(2, 0) == 0.5f);
  assert(iou_batch(boxes, boxes)(3, 3) == 0);
  assert(generalized(3, 3) == 0);
  const auto empty = iou_batch(boxes.topRows(0), boxes);
  assert(empty.rows() == 0 && empty.cols() == 4);
}

RecognitionDetection detection(double x)
{
  RecognitionDetection result;
  result.box = {x, 50, 40, 40, 0};
  result.hypothesis = RecognitionHypothesis{"2", 0.9};
  return result;
}

void checkTrackAssociation()
{
  SegTracker tracker(TrackerParameters::validated(.3, 3, 1, .3, 3, .2, true));
  const auto first = tracker.update({detection(50), detection(200)});
  assert(first.size() == 2 && first[0].id != first[1].id);
  const auto reordered = tracker.update({detection(199), detection(51)});
  assert(reordered.size() == 2);
  for (const auto & item : reordered) {
    const auto & previous = item.id == first[0].id ? first[0] : first[1];
    assert(item.id == previous.id);
    assert(std::abs(item.box.center_x - previous.box.center_x) < 5);
  }
  assert(tracker.update({}).empty());
  const auto recovered = tracker.update({detection(52)});
  assert(recovered.size() == 1);
  const auto & left = first[0].box.center_x < 100 ? first[0] : first[1];
  assert(recovered.front().id == left.id);
}
}  // namespace

int main()
{
  checkOverlap();
  checkTrackAssociation();
  std::cout << "test_association_host PASSED\n";
}

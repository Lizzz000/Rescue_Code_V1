#include "tracking/seg_tracker.hpp"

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

RecognitionDetection detection(double x, const std::string & class_id = "2")
{
  RecognitionDetection result;
  result.box = {x, 50, 40, 40, 0};
  result.hypothesis = RecognitionHypothesis{class_id, 0.9};
  return result;
}

void checkTrackAssociation()
{
  SegTracker tracker(TrackerParameters::validated(.3, 3, 1, .3, 3, .2, true));
  SegTracker exact(TrackerParameters::validated(.3, 3, 1, 1.0, 3, .2, true));
  const auto initial = exact.update({detection(50)});
  const auto repeated = exact.update({detection(50)});
  assert(initial.size() == 1 && repeated.size() == 1 && initial[0].id == repeated[0].id);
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

// 跟踪输出是新的输入数组；选择器返回的位置必须能直接取回被锁定的完整轨迹。
void checkTrackSelection()
{
  SegTracker tracker(TrackerParameters::validated(.3, 3, 1, .3, 3, .2, true));
  TargetSelector selector(1000, 1000, {0, 2, 3}, 1, {}, {5, 10, 15});
  auto green = detection(350, "0");
  auto black = detection(850, "2");
  auto orange = detection(500, "3");
  green.input_index = 91;
  black.input_index = 12;
  orange.input_index = 43;

  const auto first = tracker.update({orange, green, black});
  assert(first.size() == 3);
  const auto selected = selector.select(first);
  assert(selected.has_value());
  const auto & locked = first.at(*selected);
  assert(locked.hypothesis->class_id == "3");
  assert(std::abs(locked.box.center_x - orange.box.center_x) < 5);
  const auto locked_id = locked.id;
  for (std::size_t i = 0; i < first.size(); ++i) {
    assert(first[i].input_index == i);
  }

  // 输入重排且绿块暂时消失，橙块输出位置改变，锁定身份须保持。
  orange.box.center_x += 2;
  const auto reordered = tracker.update({black, orange});
  assert(reordered.size() == 2);
  const auto shifted = selector.select(reordered);
  assert(shifted.has_value() && shifted != selected);
  assert(reordered.at(*shifted).id == locked_id);
  assert(reordered.at(*shifted).hypothesis->class_id == "3");

  // 橙块短暂遮挡时，即使其他货物仍在场也不能发布其他目标。
  assert(!selector.select(tracker.update({green, black})).has_value());
  assert(!selector.select(tracker.update({black, green})).has_value());
  const auto recovered = tracker.update({green, orange, black});
  const auto recovery = selector.select(recovered);
  assert(recovery.has_value());
  assert(recovered.at(*recovery).id == locked_id);
  assert(recovered.at(*recovery).hypothesis->class_id == "3");
  assert(std::abs(recovered.at(*recovery).box.center_x - orange.box.center_x) < 5);

  // 蓝块遮挡之前的锁定目标，必须当帧发布安全的绿块。
  const auto blocked = tracker.update({black, detection(502, "1"), orange, green});
  const auto safe = selector.select(blocked);
  assert(safe.has_value());
  assert(blocked.at(*safe).id != locked_id);
  assert(blocked.at(*safe).hypothesis->class_id == "0");
  assert(std::abs(blocked.at(*safe).box.center_x - green.box.center_x) < 5);
}
}  // namespace

int main()
{
  checkOverlap();
  checkTrackAssociation();
  checkTrackSelection();
  std::cout << "test_association_host PASSED\n";
}

#include "check.hpp"
#include "node/field_ros_convert.hpp"

#include <cmath>
#include <initializer_list>

namespace {

FieldConfig processingSize()
{
  FieldConfig cfg;
  cfg.proc_width = 800;
  cfg.proc_height = 400;
  return cfg;
}

FieldResult measuredField()
{
  FieldResult result;
  result.ok = true;
  result.committed = true;
  result.corners = {{160, 80}, {640, 80}, {760, 360}, {40, 360}};
  result.split_line = {{400, 80}, {400, 360}};
  result.left_region = {{160, 80}, {400, 80}, {400, 360}, {40, 360}};
  result.right_region = {{400, 80}, {640, 80}, {760, 360}, {400, 360}};
  return result;
}

bool close(double value, double expected)
{
  return std::abs(value - expected) < 1e-6;
}

void checkCenter(const omni_interfaces::msg::FieldCenter & center, double x, double y)
{
  CHECK(center.valid);
  CHECK(close(center.x, x));
  CHECK(close(center.y, y));
}

template<class Points>
void checkPoints(const Points & actual, std::initializer_list<cv::Point2f> expected)
{
  CHECK(actual.size() == expected.size());
  if (actual.size() != expected.size()) {return;}
  std::size_t i = 0;
  for (const auto & point : expected) {
    CHECK(close(actual[i].x, point.x));
    CHECK(close(actual[i].y, point.y));
    CHECK(actual[i].z == 0);
    ++i;
  }
}

void normalizedGeometry()
{
  Group group("one observation contains three normalized projective centers");
  const auto cfg = processingSize();
  auto result = measuredField();
  result.bev = cv::Mat(120, 240, CV_8UC3);
  result.split_x = 119.5;
  result.split_measured = 118.5;
  std_msgs::msg::Header header;
  header.stamp.sec = 42;
  header.stamp.nanosec = 9000;
  header.frame_id = "camera_optical";
  for (const auto & size : {cv::Size(1280, 720), cv::Size(1920, 1080), cv::Size(640, 480)}) {
    const auto msg = toFieldObservation(result, cfg, size, header);
    CHECK(msg.valid && msg.committed);
    CHECK(msg.header.frame_id == header.frame_id && msg.header.stamp.sec == header.stamp.sec &&
      msg.header.stamp.nanosec == header.stamp.nanosec);
    checkPoints(msg.corners, {{0.20f, 0.20f}, {0.80f, 0.20f}, {0.95f, 0.90f}, {0.05f, 0.90f}});
    checkPoints(msg.left_region, {{0.20f, 0.20f}, {0.50f, 0.20f}, {0.50f, 0.90f}, {0.05f, 0.90f}});
    checkPoints(msg.right_region, {{0.50f, 0.20f}, {0.80f, 0.20f}, {0.95f, 0.90f}, {0.50f, 0.90f}});
    checkPoints(msg.split_line, {{0.50f, 0.20f}, {0.50f, 0.90f}});
    // 梯形对角线在 192px 高度相交；四个角点的算术平均为 220px。
    checkCenter(msg.whole_center, 0.50, 0.48);
    checkCenter(msg.left_center, 0.32, 0.48);
    checkCenter(msg.right_center, 0.68, 0.48);
    CHECK(msg.bev_width == 240 && msg.bev_height == 120);
    CHECK(msg.split_x == 119.5 && msg.split_measured == 118.5);
  }

  auto automatic = cfg;
  automatic.proc_height = 0;
  const auto msg = toFieldObservation(result, automatic, {1920, 1200}, header);
  // 宽度 800、原图比例 1920:1200 时，处理高度由原图推得 500。
  checkCenter(msg.whole_center, 0.50, 0.384);
  checkPoints(msg.split_line, {{0.50f, 0.16f}, {0.50f, 0.72f}});
}

void independentRegions()
{
  Group group("whole and half regions are reported independently");
  const auto cfg = processingSize();
  const cv::Size original(1600, 800);
  for (bool left : {false, true}) {
    auto result = measuredField();
    result.corners.clear();
    (left ? result.right_region : result.left_region).clear();
    const auto msg = toFieldObservation(result, cfg, original, std_msgs::msg::Header{});
    CHECK(msg.valid && msg.committed);
    CHECK(msg.corners.empty() && !msg.whole_center.valid);
    CHECK((left ? msg.right_region : msg.left_region).empty());
    CHECK(!(left ? msg.right_center : msg.left_center).valid);
    CHECK((left ? msg.left_region : msg.right_region).size() == 4);
    checkPoints(msg.split_line, {{0.50f, 0.20f}, {0.50f, 0.90f}});
    checkCenter(left ? msg.left_center : msg.right_center, left ? 0.32 : 0.68, 0.48);
  }
  auto result = measuredField();
  result.left_region.clear();
  result.right_region.clear();
  result.split_line.clear();
  const auto msg = toFieldObservation(result, cfg, original, std_msgs::msg::Header{});
  CHECK(msg.valid && msg.committed);
  CHECK(msg.corners.size() == 4 && msg.split_line.empty());
  checkCenter(msg.whole_center, 0.50, 0.48);
  CHECK(!msg.left_center.valid && !msg.right_center.valid);
}

void diagnosticsAndImageBounds()
{
  Group group("rejected geometry is diagnostic and off-frame points are not clipped");
  const auto cfg = processingSize();
  const cv::Size original(1600, 800);
  auto result = measuredField();
  result.committed = false;
  result.switched = true;
  result.quality = "hold";
  result.hold_reason = "candidate rejected";
  result.candidate_corners = {{-40, 80}, {640, 80}, {880, 360}, {40, 360}};
  const auto diagnostic = toFieldObservation(result, cfg, original, std_msgs::msg::Header{});
  CHECK(!diagnostic.valid && !diagnostic.committed && !diagnostic.switched);
  CHECK(diagnostic.quality == result.quality && diagnostic.hold_reason == result.hold_reason);
  CHECK(diagnostic.corners.empty() && diagnostic.split_line.empty());
  CHECK(diagnostic.left_region.empty() && diagnostic.right_region.empty());
  CHECK(!diagnostic.whole_center.valid && !diagnostic.left_center.valid && !diagnostic.right_center.valid);
  checkPoints(diagnostic.candidate_corners,
    {{-0.05f, 0.20f}, {0.80f, 0.20f}, {1.10f, 0.90f}, {0.05f, 0.90f}});

  result = measuredField();
  result.left_region.clear();
  result.right_region.clear();
  result.split_line.clear();
  // 这组成对角点的交点恰在 x=800。先舍入到 Point32 再求交会漂到画外。
  result.corners = {{659, 80}, {941, 80}, {1081, 360}, {519, 360}};
  const auto on_edge = toFieldObservation(result, cfg, original, std_msgs::msg::Header{});
  CHECK(on_edge.valid && on_edge.committed);
  const double expected_y = (80 + 280 * (141.0 / 422.0)) / 400.0;
  checkCenter(on_edge.whole_center, 1.0, expected_y);
  for (auto & point : result.corners) {point.x += 1;}
  const auto beyond_edge = toFieldObservation(result, cfg, original, std_msgs::msg::Header{});
  CHECK(beyond_edge.valid && beyond_edge.corners.size() == 4);
  CHECK(!beyond_edge.whole_center.valid);
}

}  // namespace

int main()
{
  normalizedGeometry();
  independentRegions();
  diagnosticsAndImageBounds();
  return finishTests("ROS field observations");
}

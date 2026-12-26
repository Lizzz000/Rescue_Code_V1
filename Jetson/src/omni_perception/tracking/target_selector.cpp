// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0
#include "tracking/target_selector.hpp"
#include "omni_interfaces/common/core/cargo.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <unordered_set>

namespace
{
constexpr std::uint32_t kLostHoldFrames = 2U;

bool smallerTrackId(const std::string & left, const std::string & right)
{
  // 纯数字轨迹 ID 去掉前导零后按长度和数值文本比较，无须窄化成固定宽度整数。
  // 非数字或数值等价的文本仍保留确定性的后备比较。
  // numericClass 在此只复用纯数字串判据，轨迹 ID 不解释为模型类别。
  if (RecognitionValueValidation::numericClass(left) &&
    RecognitionValueValidation::numericClass(right))
  {
    const auto canonical = [](std::string_view id) {
        const auto first = id.find_first_not_of('0');
        return first == std::string_view::npos ? std::string_view("0") : id.substr(first);
      };
    const auto a = canonical(left), b = canonical(right);
    if (a.size() != b.size()) {return a.size() < b.size();}
    if (a != b) {return a < b;}
  }
  return left < right;
}

}  // namespace

TargetSelector::TargetSelector(
  std::int64_t width, std::int64_t height,
  const std::vector<std::int64_t> & candidate_class_ids, std::int64_t blue_class_id,
  SelectionPolicy policy, const std::vector<double> & candidate_class_points)
: image_width_(width), image_height_(height), blue_class_(std::to_string(blue_class_id)),
  orange_class_(std::to_string(policy.orange_class)), policy_(policy)
{
  const auto & jaw = policy_.gripper;
  const auto & roi = policy_.roi;
  const auto & camera = policy_.camera;
  if (width <= 0 || height <= 0 || width > std::numeric_limits<int>::max() ||
    height > std::numeric_limits<int>::max() || candidate_class_ids.empty() || blue_class_id < 0 ||
    !std::isfinite(jaw.x_min_m) || !std::isfinite(jaw.x_max_m) || !std::isfinite(jaw.half_width_m) ||
    !(jaw.half_width_m > 0.0 && jaw.x_max_m > jaw.x_min_m) ||
    !std::isfinite(roi.x) || !std::isfinite(roi.y) ||
    !std::isfinite(roi.width) || !std::isfinite(roi.height) ||
    roi.width <= 0.0 || roi.height <= 0.0 ||
    !camera.validProjection() || !std::isfinite(camera.plane_z_m) || camera.z_m <= camera.plane_z_m ||
    !std::isfinite(policy_.advance_m) || policy_.advance_m < 0.0 ||
    !std::isfinite(policy_.lateral_gate_norm) || policy_.lateral_gate_norm <= 0.0 ||
    !camera.imageToBody(policy_.target_x, policy_.target_y, target_.forward, target_.left))
  {
    throw std::invalid_argument("invalid pickup geometry or classes");
  }
  Position near_stop;
  if (policy_.align_tol_y < 0.0 || !camera.imageToBody(
      policy_.target_x, policy_.target_y + policy_.align_tol_y, near_stop.forward, near_stop.left))
  {
    throw std::invalid_argument("invalid cargo alignment window");
  }
  ingress_m_ = policy_.advance_m + target_.forward - near_stop.forward;
  if (!candidate_class_points.empty() && candidate_class_points.size() != candidate_class_ids.size()) {
    throw std::invalid_argument("candidate_class_points must match candidate_class_ids");
  }
  double highest_points = 0.0;
  for (double points : candidate_class_points) {
    if (!std::isfinite(points) || points < 0.0) {
      throw std::invalid_argument("candidate_class_points must be finite and nonnegative");
    }
    highest_points = std::max(highest_points, points);
  }
  candidate_classes_.reserve(candidate_class_ids.size());
  std::unordered_set<std::int64_t> seen_classes;
  seen_classes.reserve(candidate_class_ids.size());
  for (std::size_t i = 0; i < candidate_class_ids.size(); ++i) {
    const auto id = candidate_class_ids[i];
    if (id < 0 || id == blue_class_id) {
      throw std::invalid_argument("candidate class must be nonnegative and non-blue");
    }
    if (!seen_classes.insert(id).second) {
      throw std::invalid_argument("duplicate candidate_class_ids");
    }
    const double points = (!candidate_class_points.empty() && highest_points > 0.0) ?
      candidate_class_points[i] / highest_points : 0.0;
    candidate_classes_.push_back({std::to_string(id), points});
  }
}

void TargetSelector::reset()
{
  locked_id_.clear();
  missed_frames_ = 0U;
}

bool TargetSelector::setLaterTransports(bool later)
{
  if (later == later_transports_) {return false;}
  later_transports_ = later;
  reset();
  return true;
}

void TargetSelector::setFirstClass(const std::string & class_id)
{
  const auto canonical = RecognitionValueValidation::classId(class_id);
  if (canonical.empty()) {
    throw std::invalid_argument("first class must be a numeric class id");
  }
  if (canonical == first_class_) {return;}
  first_class_ = canonical;
  reset();
}

void TargetSelector::acceptBlue(const PixelBox & box)
{
  const auto & camera = policy_.camera;
  double forward, left;
  if (!RecognitionValueValidation::axisAlignedBox(box) ||
    !camera.imageToBody(box.center_x / image_width_, box.center_y / image_height_, forward, left))
  {
    return;
  }
  // 以当前深度估算物块尺寸，靠近后按新深度投回验收窗口。
  const double depth = camera.opticalDepth(forward, camera.plane_z_m);
  if (!(depth > 1e-4)) {return;}
  blues_.push_back({forward, left, box.width / image_width_ * depth * camera.image_width_px / camera.fx_px,
    box.height / image_height_ * depth * camera.image_height_px / camera.fy_px});
}

void TargetSelector::acceptDetection(const RecognitionDetection & detection, bool include_blue)
{
  if (!detection.hypothesis || !RecognitionValueValidation::axisAlignedBox(detection.box)) {
    return;
  }
  const auto class_id = RecognitionValueValidation::classId(*detection.hypothesis);
  if (class_id.empty()) {return;}
  if (class_id == blue_class_) {
    if (include_blue) {acceptBlue(detection.box);}
    return;
  }
  const double x = detection.box.center_x / image_width_;
  const double y = detection.box.center_y / image_height_;
  const bool selectable = x >= 0 && x <= 1 && y >= 0 && y <= 1;
  // 夹口近侧的邻块可能只有上沿仍在画面内。它会影响闭爪组合，但不能作为伺服目标。
  if (!selectable) {
    const auto & box = detection.box;
    if (box.center_x + box.width * 0.5 <= 0 || box.center_x - box.width * 0.5 >= image_width_ ||
      box.center_y + box.height * 0.5 <= 0 || box.center_y - box.height * 0.5 >= image_height_)
    {
      return;
    }
  }
  double forward, left;
  if (!policy_.camera.imageToBody(x, y, forward, left)) {return;}
  if (detection.id.empty()) {return;}
  const auto cargo_class = std::find_if(candidate_classes_.begin(), candidate_classes_.end(),
    [&class_id](const auto & item) {return item.id == class_id;});
  const bool known = cargo_class != candidate_classes_.end();
  cargo_.push_back({detection.input_index, detection.id, forward, left,
    std::abs(x - policy_.target_x), detection.hypothesis->score, known ? cargo_class->points : 0.0,
    class_id == first_class_, class_id == orange_class_, selectable && known, !known});
}

bool TargetSelector::blockedByBlue(const Candidate & candidate) const
{
  // 大横差时先横移，再沿物块方向前进。检查夹口沿接近路径扫过的空间。
  const double dx_servo = candidate.forward - target_.forward;
  const double dx = dx_servo + ingress_m_;
  const double dy = candidate.left - target_.left;
  const auto & jaw = policy_.gripper;
  const auto & camera = policy_.camera;
  for (const auto & blue : blues_) {
    const double forward = blue.forward - dx;
    const double left = blue.left - dy;
    if (jaw.contains(forward, left)) {return true;}
    const double depth = camera.opticalDepth(forward, camera.plane_z_m);
    double u = 0.0;
    double v = 0.0;
    if (depth > 1e-4 && camera.bodyToImage(forward, left, u, v)) {
      const double width = blue.width_m * camera.fx_px / (depth * camera.image_width_px);
      const double height = blue.height_m * camera.fy_px / (depth * camera.image_height_px);
      if (policy_.roi.coversObstacle(u, v, width, height)) {
        return true;
      }
    }
    if (dx_servo > 0 && candidate.offset_x >= policy_.lateral_gate_norm) {
      const bool lateral = blue.forward >= jaw.x_min_m && blue.forward <= jaw.x_max_m &&
        blue.left >= std::min(0.0, dy) - jaw.half_width_m &&
        blue.left <= std::max(0.0, dy) + jaw.half_width_m;
      const bool longitudinal = blue.forward >= std::min(0.0, dx) + jaw.x_min_m &&
        blue.forward <= std::max(0.0, dx) + jaw.x_max_m &&
        std::abs(blue.left - dy) <= jaw.half_width_m;
      if (lateral || longitudinal) {return true;}
      continue;
    }
    // 两个轴的接触时间区间必须在同一段行程内重叠。
    double begin = 0.0;
    double end = 1.0;
    const auto intersects = [&](double position, double delta, double low, double high) {
        if (std::abs(delta) < 1e-9) {return position >= low && position <= high;}
        const double a = (position - high) / delta;
        const double b = (position - low) / delta;
        begin = std::max(begin, std::min(a, b));
        end = std::min(end, std::max(a, b));
        return begin <= end;
      };
    if (intersects(blue.forward, dx_servo, jaw.x_min_m, jaw.x_max_m) &&
      intersects(blue.left, dy, -jaw.half_width_m, jaw.half_width_m))
    {
      return true;
    }
    // 伺服结束后单独前伸，不能抵消之前的后退行程。
    if (std::abs(left) <= jaw.half_width_m &&
      blue.forward >= dx_servo + jaw.x_min_m && blue.forward <= dx + jaw.x_max_m)
    {
      return true;
    }
  }
  return false;
}

std::optional<double> TargetSelector::pickupCost(const Candidate & candidate) const
{
  if (!candidate.selectable || (!later_transports_ && !candidate.green) || blockedByBlue(candidate)) {
    return std::nullopt;
  }
  const double dx = candidate.forward - target_.forward;
  const double dy = candidate.left - target_.left;
  const bool lateral_first = dx > 0.0 && candidate.offset_x >= policy_.lateral_gate_norm;
  const double path_m = lateral_first ? dx + std::abs(dy) : std::hypot(dx, dy);

  // 进爪前已经在夹口内的邻块也可能被带走，不能只检查前移结束的瞬间。
  const auto & jaw = policy_.gripper;
  auto swept = jaw;
  swept.x_max_m += ingress_m_;
  cargo::Counts counts;
  double overlap = 0.0;
  for (const auto & other : cargo_) {
    if (&other != &candidate) {
      const double left = other.left - dy;
      if (!swept.contains(other.forward - dx, left)) {continue;}
      const double gap = std::hypot(other.forward - candidate.forward, other.left - candidate.left);
      overlap += std::max(0.0, 1.0 - gap / (2.0 * jaw.half_width_m));
    }
    if (other.unknown) {++counts.other;}
    else if (other.green) {++counts.green;}
    else if (other.orange) {++counts.orange;}
    else {++counts.black;}
  }
  if (cargo::pickupRejection(counts, !later_transports_, policy_.first_single_green, policy_.capacity)) {
    return std::nullopt;
  }
  // 将分值收益限制在一个夹口纵深内，避免追逐更远的高分块。
  const double depth_m = jaw.x_max_m - jaw.x_min_m;
  const double reward = candidate.confidence * candidate.points;
  return path_m + depth_m * (overlap - reward);
}

std::optional<std::size_t> TargetSelector::select(
  const RecognitionDetections & tracks, const std::vector<PixelBox> & fresh_blues)
{
  cargo_.clear();
  blues_.clear();
  cargo_.reserve(tracks.size());
  blues_.reserve(fresh_blues.size());
  // 节点提供的是本帧全部蓝框，不重复加入跟踪器的同一观测。
  for (const auto & track : tracks) {acceptDetection(track, fresh_blues.empty());}
  for (const auto & blue : fresh_blues) {acceptBlue(blue);}

  if (!locked_id_.empty()) {
    bool present = false;
    for (auto it = cargo_.rbegin(); it != cargo_.rend(); ++it) {
      if (it->id != locked_id_) {continue;}
      present = true;
      if (pickupCost(*it)) {
        missed_frames_ = 0U;
        return it->index;
      }
    }
    // 短暂丢失时不输出旧框。蓝块挡路或闭爪组合失效时当帧解除锁定。
    if (!present && ++missed_frames_ <= kLostHoldFrames) {return std::nullopt;}
    reset();
  }

  const Candidate * best = nullptr;
  double best_cost = 0.0;
  for (const auto & candidate : cargo_) {
    const auto cost = pickupCost(candidate);
    if (!cost) {continue;}
    if (!best || *cost < best_cost - 1e-12 ||
      (std::abs(*cost - best_cost) <= 1e-12 && smallerTrackId(candidate.id, best->id)))
    {
      best = &candidate;
      best_cost = *cost;
    }
  }
  if (!best) {return std::nullopt;}
  locked_id_ = best->id;
  return best->index;
}

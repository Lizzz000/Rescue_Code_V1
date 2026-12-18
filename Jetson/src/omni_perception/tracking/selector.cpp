// 目标选择：代价、锁定稳定性和拥挤判据。不改写输入检测。
// 跟踪在 tracking.cpp。本文件不订阅 ROS。

#include "tracking/selector.hpp"

// ---- 目标选择实现 ----
// 职责：代价、锁定稳定性和拥挤判据。
// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0
// 实现不依赖 ROS 的候选筛选、避蓝、归一化择优、锁定保持和丢失计数，不改写输入检测。

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace
{

// 锁定目标短暂丢失时继续等待的帧数；超过后才释放锁定。
constexpr std::uint32_t kLostHoldFrames = 2U;

/**
 * @brief 在构造入口校验选择策略的参考点及非负系数。
 * @param[in] policy 归一化参考点必须有限；代价、切换和拥挤系数必须有限且非负。
 * @throws std::invalid_argument 策略非法时抛出，不创建选择历史。
 */
void validateSelectionPolicy(const SelectionPolicy & policy)
{
  if (!std::isfinite(policy.reference.x) || !std::isfinite(policy.reference.y)) {
    throw std::invalid_argument("invalid selection geometry or classes");
  }
  for (double coefficient : {policy.lateral_weight, policy.points_weight, policy.switch_margin,
    policy.crowding_radius, policy.crowding_weight})
  {
    if (!std::isfinite(coefficient) || coefficient < 0) {
      throw std::invalid_argument("invalid selection geometry or classes");
    }
  }
}

}  // namespace

// ---- TargetSelector：选择算法 ----
// 比赛分、画面距离和拥挤度使用同一代价，比较点是检测框底边中点。
// 亮蓝按归一化框间隙挡路：两个方向的间隙都小于阈值才淘汰，等于阈值仍安全。
// 底边只决定选中哪一个框。类型 3 使用框几何中心，换算在桥接包的定点量化节。
// 锁定目标合规时保持 ID，不因邻块分更高切换；丢失两帧内只等待、不输出坐标；
// 目标被蓝块挡住、失去资格或连续丢失超过两帧时立即解锁；无锁时按代价取最优，
// 代价相同则取数值较小的 ID（"2" 先于 "10"）。
/**
 * @brief 在构造入口一次校验画幅、类别与策略；实例只接收已建立的配置。
 * @param[in] width 图像宽度，像素，范围[1,INT_MAX]。
 * @param[in] height 图像高度，像素，范围[1,INT_MAX]。
 * @param[in] blue_min_distance_ratio 避蓝框间隙，无量纲，范围[0,1]。
 * @param[in] candidate_class_ids 非空非负类别列表，不得包含蓝色类别。
 * @param[in] blue_class_id 非负蓝色类别编号。
 * @param[in] policy 有限的归一化参考与非负策略系数。
 * @param[in] candidate_class_points 与候选类别同序的非负分值，省略时各类别同分。
 * @throws std::invalid_argument 非法配置时构造失败，不创建选择历史。
 */
TargetSelector::TargetSelector(
  std::int64_t width, std::int64_t height, double blue_min_distance_ratio,
  const std::vector<std::int64_t> & candidate_class_ids, std::int64_t blue_class_id,
  SelectionPolicy policy, const std::vector<double> & candidate_class_points)
: image_width_(width), image_height_(height),
  blue_distance_(blue_min_distance_ratio), blue_class_(std::to_string(blue_class_id)),
  policy_(policy)
{
  if (width <= 0 || height <= 0 || width > std::numeric_limits<int>::max() ||
    height > std::numeric_limits<int>::max() || !std::isfinite(blue_min_distance_ratio) ||
    blue_min_distance_ratio < 0 || blue_min_distance_ratio > 1 ||
    candidate_class_ids.empty() || blue_class_id < 0)
  {
    throw std::invalid_argument("invalid selection dimensions, geometry or classes");
  }
  validateSelectionPolicy(policy);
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
  for (std::size_t i = 0; i < candidate_class_ids.size(); ++i) {
    const auto id = candidate_class_ids[i];
    if (id < 0 || id == blue_class_id) {
      throw std::invalid_argument("candidate class must be nonnegative and non-blue");
    }
    const double points = highest_points > 0.0 ? candidate_class_points[i] / highest_points : 0.0;
    candidate_classes_.push_back({std::to_string(id), points});
  }
}

void TargetSelector::reset() {clearLock();}

bool TargetSelector::setLaterTransports(bool later)
{
  if (later == later_transports_) {return false;}
  later_transports_ = later;
  clearLock();
  return true;
}

void TargetSelector::setFirstClass(const std::string & class_id)
{
  if (class_id == first_class_) {return;}
  first_class_ = class_id;
  clearLock();
}

void TargetSelector::setSupplyClasses(const std::vector<std::int64_t> & class_ids)
{
  std::vector<std::string> next;
  next.reserve(class_ids.size());
  for (const auto class_id : class_ids) {
    next.push_back(std::to_string(class_id));
  }
  if (next == supply_classes_) {return;}
  supply_classes_ = next;
  clearLock();
}

bool TargetSelector::setSupplyQuotaReached(bool reached)
{
  if (reached == supply_quota_reached_) {return false;}
  supply_quota_reached_ = reached;
  clearLock();
  return true;
}

namespace
{

// 指针始终指向只读原输入记录；相同轨迹 ID 的两条记录仍有独立几何与原始位置。
struct NormBox
{
  const RecognitionDetection * detection;
  double left, right, top, bottom, x;
  double class_points{0.0};
  bool selectable{false};
};

/**
 * @brief 将已校验的像素框换成归一化边界，拒绝换算结果溢出的记录。
 * @param[in] detection 合法的原始检测；返回值中的指针仅借用该输入。
 * @param[in] image_width 已校验的图像宽度，像素，正数。
 * @param[in] image_height 已校验的图像高度，像素，正数。
 * @return 保留有限画外坐标的框；换算溢出时为空，不改变输入。
 */
std::optional<NormBox> normalizedBox(
  const RecognitionDetection & detection, double image_width, double image_height)
{
  const auto & box = detection.box;
  const double x = box.center_x / image_width;
  const double bottom = (box.center_y + box.height / 2.0) / image_height;
  const double top = (box.center_y - box.height / 2.0) / image_height;
  const double half_width = box.width / image_width / 2.0;
  const double left = x - half_width, right = x + half_width;
  // 输入分量有限不保证计算结果有限；画外有限边界仍保留，避免改变避蓝和评分。
  if (!std::isfinite(x) || !std::isfinite(bottom) || !std::isfinite(top) ||
    !std::isfinite(left) || !std::isfinite(right)) {return std::nullopt;}
  return NormBox{&detection, left, right, top, bottom, x};
}

double axisGap(double a0, double a1, double b0, double b1)
{
  // 两个闭区间重叠或触边时间隙为零；分别计算横、纵间隙，不计算中心点距离。
  if (a1 < b0) {return b0 - a1;}
  if (b1 < a0) {return a0 - b1;}
  return 0;
}

bool blockedByBlue(
  const NormBox & candidate, const std::vector<NormBox> & blues, double blue_distance)
{
  for (const auto & blue : blues) {
    const double dx = axisGap(candidate.left, candidate.right, blue.left, blue.right);
    const double dy = axisGap(candidate.top, candidate.bottom, blue.top, blue.bottom);
    // EPS 仅补偿间隙比较的浮点误差；代价比较的容差另行保留，不共用此容差。
    if (dx + 1e-12 < blue_distance && dy + 1e-12 < blue_distance) {return true;}
  }
  return false;
}

double crowding(const NormBox & candidate, const std::vector<NormBox> & cargo, double radius)
{
  double density = 0.0;
  // 首趟未获选择资格的黑、橙货物也会占据夹取空间。
  for (const auto & other : cargo) {
    if (other.detection == candidate.detection) {continue;}
    const double distance = std::hypot(candidate.x - other.x, candidate.bottom - other.bottom);
    if (distance < radius) {density += 1.0 - distance / radius;}
  }
  return density;
}

std::optional<double> safeSelectionCost(
  const NormBox & candidate, const std::vector<NormBox> & cargo,
  const std::vector<NormBox> & blues, double blue_distance, const SelectionPolicy & policy)
{
  if (!candidate.selectable || blockedByBlue(candidate, blues, blue_distance)) {
    return std::nullopt;
  }
  const double depth = policy.reference.y - candidate.bottom;
  // 纵深是带符号差值，横向偏离取绝对值；不计算欧氏距离或裁剪有限画外底边。
  const double lateral = std::abs(candidate.x - policy.reference.x);
  const double cost = depth + policy.lateral_weight * lateral +
         policy.crowding_weight * crowding(candidate, cargo, policy.crowding_radius) -
         policy.points_weight * candidate.class_points;
  if (!std::isfinite(cost)) {return std::nullopt;}
  return cost;
}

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

// 每次select调用独占该输入集合；框指针只在本次只读输入有效期内使用。
struct TargetSelector::SelectionInput
{
  std::vector<NormBox> cargo;
  std::vector<NormBox> blues;
};

/**
 * @brief 完成单框接收，登记可计算的候选或蓝色框。
 * @param[in] detection 原始像素检测，非法项忽略，输入不变。
 * @param[in,out] accepted 本轮已接受集合，按原输入顺序追加。
 */
void TargetSelector::acceptDetection(
  const RecognitionDetection & detection, SelectionInput & accepted) const
{
  if (detection.id.empty() || !detection.hypothesis ||
    !RecognitionValueValidation::axisAlignedBox(detection.box)) {return;}
  const auto class_id = RecognitionValueValidation::classId(*detection.hypothesis);
  if (class_id.empty()) {return;}
  const bool blue = class_id == blue_class_;
  const auto cargo_class = std::find_if(candidate_classes_.begin(), candidate_classes_.end(),
    [&class_id](const auto & cargo) {return cargo.id == class_id;});
  if (!blue && cargo_class == candidate_classes_.end()) {return;}
  auto entry = normalizedBox(detection, image_width_, image_height_);
  if (!entry) {return;}
  if (blue) {
    accepted.blues.push_back(*entry);
    return;
  }
  entry->class_points = cargo_class->points;
  const bool supply_blocked = supply_quota_reached_ &&
    std::find(supply_classes_.begin(), supply_classes_.end(), class_id) != supply_classes_.end();
  if (!later_transports_) {
    entry->selectable = class_id == first_class_ && !supply_blocked;
  } else {
    entry->selectable = !supply_blocked;
  }
  // 不可选的货物仍要进入候选，后面的拥挤度要算上它们。
  accepted.cargo.push_back(*entry);
}

/**
 * @brief 归一化候选框、排除蓝色障碍，再按比赛分、距离和拥挤度择优。
 * @param[in] input 原始像素检测，非法单项被忽略，输入不变。
 * @return 原输入位置或空值；更新锁定目标与短暂丢失计数。
 */
std::optional<std::size_t> TargetSelector::select(const RecognitionDetections & input)
{
  SelectionInput accepted;
  for (const auto & detection : input) {
    acceptDetection(detection, accepted);
  }
  if (!locked_id_.empty()) {
    bool locked_present = false;
    // 从后往前复核锁定 ID，重复 ID 保留最后一个安全且代价有限的匹配。
    for (auto it = accepted.cargo.rbegin(); it != accepted.cargo.rend(); ++it) {
      if (it->detection->id != locked_id_) {continue;}
      locked_present = true;
      if (safeSelectionCost(*it, accepted.cargo, accepted.blues, blue_distance_, policy_)) {
        missed_frames_ = 0U;
        return it->detection->input_index;
      }
    }
    if (locked_present) {
      // 目标还在画面里但被蓝块挡住或不再合规，立即解锁，不占用丢失等待帧。
      clearLock();
    } else {
      ++missed_frames_;
      if (missed_frames_ <= kLostHoldFrames) {
        // 短暂丢失只等旧目标，不输出任何旧坐标，也不改选其他候选。
        return std::nullopt;
      }
      clearLock();
    }
  }

  // 只有无锁或锁定失效时才全量计算拥挤代价并重新择优。
  const RecognitionDetection * best = nullptr;
  double best_cost = 0.0;
  for (const auto & candidate : accepted.cargo) {
    const auto cost = safeSelectionCost(
      candidate, accepted.cargo, accepted.blues, blue_distance_, policy_);
    if (!cost) {continue;}
    if (!best || *cost + 1e-12 < best_cost ||
      (std::abs(*cost - best_cost) <= 1e-12 &&
      smallerTrackId(candidate.detection->id, best->id)))
    {
      best = candidate.detection;
      best_cost = *cost;
    }
  }
  if (!best) {
    clearLock();
    return std::nullopt;
  }
  locked_id_ = best->id;
  missed_frames_ = 0U;
  return best->input_index;
}

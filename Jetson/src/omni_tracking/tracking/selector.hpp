#pragma once
// ---- 目标选择 ----
// 职责：按归一化画面代价选择原输入索引。
// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0
// 纯值目标选择核心，返回原输入索引，供 SelectNode 的 ROS 适配层原样转发。


#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include <omni_interfaces/common/core/core.hpp>

// 生产 SelectNode 和未显式传策略的纯值调用共用以下默认值。
// 底边参考点、代价、锁定规则和拥挤判据只在这里维护，单位为归一化画面比例。
struct SelectionReference
{
  // 坐标按图像宽、高分别归一化；默认点是画面底边中央，不是像素坐标。
  double x{0.5};
  double y{1.0};
};

struct SelectionPolicy
{
  // 下列代价系数共用无量纲尺度；switch_margin 仅为旧配置兼容保留。
  SelectionReference reference{};
  // 画面距离代价 = (参考点 y - 底边 y) + lateral_weight * |底边 x - 参考点 x|。
  double lateral_weight{2.0};
  // 比赛分除以最高类别分，再按此权重降低代价。
  double points_weight{0.60};
  // 兼容旧配置保留；锁定目标在合规期间不按该余量更换。
  double switch_margin{0.05};
  // 半径内每个其他货物都增加代价，越靠近增幅越大。
  double crowding_radius{0.15};
  double crowding_weight{1.0};
};

// 维护锁定目标 ID 与短暂丢失计数；合规期间不因邻块分更高换目标。
// 输入只读、无线程；调用方决定阶段、资格和断流时重置。
class TargetSelector
{
public:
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
  TargetSelector(
    std::int64_t width, std::int64_t height, double blue_min_distance_ratio,
    const std::vector<std::int64_t> & candidate_class_ids, std::int64_t blue_class_id,
    SelectionPolicy policy = {}, const std::vector<double> & candidate_class_points = {});
  /**
   * @brief 在输入入口筛选一次检测，再执行避蓝、首趟资格与目标择优。
   * @param[in] input 原始像素检测，保持原索引；非法单项被忽略。
   * @return 原输入索引或空值；更新锁定目标与短暂丢失计数。
   */
  std::optional<std::size_t> select(const RecognitionDetections & input);
  // 首次运输只保留 first_class。资格改变时清空锁定目标并返回 true，供调用方清理旧帧。
  bool setLaterTransports(bool later);
  // 物资类别用规范数字字符串保存。列表变化时清空锁定目标；配额到顶后这些类别不再被选，但仍计入拥挤度。
  void setSupplyClasses(const std::vector<std::int64_t> & class_ids);
  // 配额状态变化时清空锁定目标并返回 true，供调用方清掉旧目标。
  bool setSupplyQuotaReached(bool reached);
  // 首趟类别由节点启动校验后传入，须为候选中的规范数字类别串；变化时清空锁定目标。
  void setFirstClass(const std::string & class_id);
  // 清空锁定目标与丢失计数，不改变参数；重置后按当前安全候选重新择优。
  void reset();

private:
  // 本轮已接受的货物与蓝色框；定义随实现保留，不公开内部几何表示。
  struct SelectionInput;
  /**
   * @brief 接收单个检测，将可计算的框归入候选集合。
   * @param[in] detection 原始像素检测，非法项忽略，输入不变。
   * @param[in,out] accepted 本轮已接受的货物和蓝色框，按输入顺序追加。
   */
  void acceptDetection(
    const RecognitionDetection & detection, SelectionInput & accepted) const;
  // 清除锁定目标及短暂丢失计数。
  void clearLock() noexcept {locked_id_.clear(); missed_frames_ = 0U;}
  double image_width_, image_height_, blue_distance_;
  struct CargoClass
  {
    std::string id;
    double points;
  };
  std::vector<CargoClass> candidate_classes_;
  std::string blue_class_, first_class_{"0"}, locked_id_;
  std::vector<std::string> supply_classes_;
  SelectionPolicy policy_{};
  bool later_transports_{true};
  bool supply_quota_reached_{false};
  std::uint32_t missed_frames_{0U};
};

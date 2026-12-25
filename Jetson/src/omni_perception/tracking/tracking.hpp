#pragma once
#include "tracking/selector.hpp"
// 跟踪运行时合在一个头里，按节区分选择、跟踪和节点。OC-SORT 仍用第三方库。

// ---- 分割跟踪 ----
// 职责：按类别维护 OC-SORT，不创建线程。
// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0
// 声明按类别维护 OC-SORT 的纯值核心与窄化后校验的跟踪参数。


#include <map>
#include <string>
#include <vector>
#include "OCSort.hpp"

// OC-SORT 参数在窄化到 float 之后校验：double 合法但 float 非法的值必须在启动期失败。
// 例如 iou_threshold=1e-300 下溢为 0，会让无交集框命中同一轨迹；det_threshold=0.9999999999 舍入为 1，会丢弃全部检测。
struct TrackerParameters
{
  // 阈值与惯性均无量纲；max_age/delta_t以跟踪帧为单位，min_hits约束连续匹配次数。
  float detection_threshold;
  float iou_threshold;
  float inertia;
  int max_age;
  int min_hits;
  int delta_t;
  bool use_byte;

  /**
   * @brief 唯一参数入口：浮点按实际float精度校验，整数在窄化前校验。
   * @param[in] threshold 检测置信度，无量纲，转float后须在[0,1)。
   * @param[in] max_age 未命中帧数上限，范围[1,10000]。
   * @param[in] min_hits 连续命中帧数，范围[1,max_age]。
   * @param[in] iou IoU阈值，无量纲，转float后须在(0,1]。
   * @param[in] delta_t 速度回看帧数，范围[1,max_age]。
   * @param[in] inertia 方向惯性，无量纲，转float后须在[0,1]。
   * @param[in] use_byte 是否启用BYTE弱检测关联。
   * @return 已校验的参数值；非法输入抛invalid_argument，不创建跟踪状态。
   */
  static TrackerParameters validated(
    double threshold, std::int64_t max_age, std::int64_t min_hits, double iou,
    std::int64_t delta_t,
    double inertia, bool use_byte);

private:
  TrackerParameters() = default;
};

// 每个模型类别独立维护 OC-SORT，只跟踪框和轨迹身份，不跟踪分割掩膜。
// 只接受已校验的参数，构造出来即合法。
class SegTracker
{
public:
  explicit SegTracker(const TrackerParameters & parameters);
  // min_hits 预热按每类实例 update 次数计，空帧也计入；预热后新轨迹需要再关联 min_hits 次才输出。
  // max_age 按已接受帧推进。未命中的轨迹不输出；超过配置帧数才删除，恰好等于时仍保留。
  // 输出轨迹的 input_index 是本次返回数组中的位置，供选择器直接索引。
  RecognitionDetections update(const RecognitionDetections & detections);
  // 逐条读取输入，让 ROS 适配层把检测直接送入类别缓冲。
  template<class ReadDetection>
  RecognitionDetections update(std::size_t count, ReadDetection read_detection)
  {
    for (auto & entry : trackers_) {
      entry.second.rows = 0;
    }
    for (std::size_t i = 0; i < count; ++i) {
      acceptDetection(read_detection(i));
    }
    return collectTracks(count);
  }
  // 清空全部类别跟踪器，不复位上游进程级 ID 计数器；新轨迹继续取号。
  void reset();

private:
  /**
   * @brief 在检测输入入口校验框、幅度和假设，并返回规范类别。
   * @param[in] detection 输入检测；像素幅度与尺寸和不得超过1e7。
   * @return 合法类别字符串；空串表示拒绝，输入不变。
   */
  static std::string validatedClass(const RecognitionDetection & detection);
  /**
   * @brief 接收单个检测，校验并转成float角点后追加到对应类别的本帧缓冲。
   * @param[in] detection 原始像素检测；非法项和转float后坍缩的框忽略。
   * @details 仅接受后才创建类别会话，不推进跟踪帧龄或改写原检测。
   */
  void acceptDetection(const RecognitionDetection & detection);
  RecognitionDetections collectTracks(std::size_t detection_count);
  static RecognitionDetection toDetection(
    const OCSortTrack & track, const std::string & class_id);

  TrackerParameters parameters_;
  struct ClassTracker
  {
    explicit ClassTracker(const TrackerParameters & parameters);
    OCSort tracker;
    // 容量只在增长时调整，OC-SORT 以视图读取本帧使用的前 rows 行。
    Eigen::MatrixXf input;
    Eigen::Index rows{0};
  };
  // 键是去前导零后的数字类别串，与轨迹 id 和显示用标签名称无关。
  std::map<std::string, ClassTracker> trackers_;
};

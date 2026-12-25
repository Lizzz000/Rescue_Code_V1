#pragma once
// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: AGPL-3.0
// GPU 提交适配器；纯 CPU 后处理与交付 DTO 在 postprocess.hpp/types.hpp。
#include "yolo/postprocess.hpp"
#include "yolo/engine/engine.hpp"
#include <yolos/tasks/segmentation.hpp>

// 单次调用耗时，单位毫秒；gpu_ms 用主机单调计时包围 inferNvmm，并非 CUDA event 纯 kernel 时间。
// 两种输出布局均分开统计 GPU 提交/回传与 CPU 后处理。
struct SegTiming
{
  double gpu_ms{0.0};
  double post_ms{0.0};
};

// 有界掩膜数量和局部后处理的分割适配器。
class FastSegmentor : public yolos::seg::YOLOSegDetector {
public:
  FastSegmentor(
    const std::string & engine_path, const std::string & labels_path,
    int dla_core = -1, std::optional<SegOutputLayout> declared_layout = std::nullopt);

  // 启动时已结合类别/可信导出合同确定为 end-to-end 时返回 true。
  bool isEndToEnd() const noexcept {return end_to_end_;}

  int prototypeCount() const noexcept {return proto_count_;}
  // 优先用标签数量。无标签的 legacy 按输出形状推断；无标签的 end2end 返回 0。
  int classCount() const noexcept {return num_classes_;}

  // 必须提供同一帧的 NVMM I420/BGRx 表面。后处理尺寸直接来自 EGL 与表面核对过的视图。
  // label_mask 未请求时为空，timing 只统计推理与后处理，不含调用方的发布开销。
  std::vector<SegDetection> segmentFast(
    const void * nvmm, const SegOptions & options, cv::Mat & label_mask, SegTiming * timing = nullptr);

protected:
  // 静态引擎只在构造时设置；显式声明用于已知输出合同的适配调用，不从张量内容猜测。
  void configureOutputLayout(
    std::size_t class_count, std::optional<SegOutputLayout> declared_layout = std::nullopt);
  // 只处理本次已同步到主机的输出；不得在下一次 inferNvmm 覆盖缓冲后调用。
  std::vector<SegDetection> postprocessOutputs(
    const cv::Size & image_size, const SegOptions & options, cv::Mat & label_mask);

private:
  // NVMM（I420/BGRx）→ 融合核 → TRT。
  cv::Size inferNvmm(const void * nvmm, std::size_t host_output_count);

  SegPostprocessor postprocessor_;
  bool end_to_end_{false};
  int proto_count_{32};
  cv::Size proto_size_{0, 0};
  int num_classes_{0};
};

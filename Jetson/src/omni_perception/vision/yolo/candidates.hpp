#pragma once
// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: AGPL-3.0
#include "yolo/postprocess.hpp"

namespace vision::detail
{
/// 当前主机输出中的候选；掩膜系数只借用，不进入跨线程结果。
struct Candidate
{
  float conf{0.0f};
  int cls{0};
  BBox2i box{};
  cv::Rect2d letterbox_box{};  // 两种布局的 NMS 均使用未裁剪、未取整的 letterbox 坐标。
  const float * coeff{nullptr};
};

// 每个推理线程复用索引与候选缓冲，指针仅在当前张量有效期内使用。
class CandidateDecoder
{
public:
  const std::vector<Candidate> & select(const SegOutputView & output, const SegOptions & options);

private:
  std::vector<Candidate> candidates_;
  std::vector<std::size_t> order_;
  std::vector<Candidate> kept_;
};
}  // namespace vision::detail

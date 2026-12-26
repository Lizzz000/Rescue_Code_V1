#pragma once

#include "field/field.hpp"

#include <stdexcept>

namespace vision_field::detail {

class CudaEvidenceError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// 每个检测会话复用一条 CUDA 流和设备缓冲；输入为与 CPU 路径相同的八位 Lab。
FieldLocator::SegmentEvidence makeCudaEvidence();

}  // namespace vision_field::detail

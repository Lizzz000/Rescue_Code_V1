#pragma once

// Copyright 2026 li
// SPDX-License-Identifier: AGPL-3.0

#include <stdexcept>

namespace vision
{
// CUDA 前处理与 TensorRT 提交共用同一失败类型，运行时不得继续在损坏的上下文上推理。
class BackendError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};
}  // namespace vision

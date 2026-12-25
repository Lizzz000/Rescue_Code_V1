#pragma once

// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>

class RuntimeLog
{
public:
  enum class Event
  {
    Info, Reopening, OpenFailed, ReadFailed, InferenceFailed, ResultPublishFailed, RawPublishFailed
  };

  using Clock = std::chrono::steady_clock;

  bool allow(Event event, Clock::time_point now = Clock::now())
  {
    if (event == Event::Info || event == Event::Reopening) {return true;}
    auto & next = next_ms_[index(event) - index(Event::OpenFailed)];
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
    auto deadline = next.load(std::memory_order_relaxed);
    // 仅争用本类错误的下次输出时间，不通过计数器发布其他线程的数据。
    return ms >= deadline &&
           next.compare_exchange_strong(deadline, ms + 5000, std::memory_order_relaxed);
  }

private:
  static constexpr std::size_t index(Event e) {return static_cast<std::size_t>(e);}
  static constexpr std::size_t kErrors = static_cast<std::size_t>(Event::RawPublishFailed) -
    static_cast<std::size_t>(Event::OpenFailed) + 1;
  std::array<std::atomic<std::int64_t>, kErrors> next_ms_{};
};

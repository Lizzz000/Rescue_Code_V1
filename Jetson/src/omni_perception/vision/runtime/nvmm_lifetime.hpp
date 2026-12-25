#pragma once

// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0

#include <condition_variable>
#include <cstddef>
#include <memory>
#include <mutex>
#include <utility>

// 采集线程暂停入槽、清空待推理帧后才能等待。计数器须比持有表面的推理帧活得久。
class NvmmLifetime
{
public:
  // 直接嵌入共享的推理帧。每帧只登记一次，消费者只借用表面指针。
  class Lease
  {
  public:
    Lease(NvmmLifetime & owner, std::shared_ptr<void> surface)
    : owner_(owner), surface_(std::move(surface))
    {
      if (!surface_) {return;}
      std::lock_guard<std::mutex> lock(owner_.mutex_);
      ++owner_.active_;
    }

    Lease(const Lease &) = delete;
    Lease & operator=(const Lease &) = delete;

    ~Lease()
    {
      if (!surface_) {return;}
      // 解映射和归还样本可能调用驱动，必须在锁外完成，再允许采集线程关闭管线。
      surface_.reset();
      std::lock_guard<std::mutex> lock(owner_.mutex_);
      if (--owner_.active_ == 0) {owner_.idle_.notify_all();}
    }

    void * get() const {return surface_.get();}

  private:
    NvmmLifetime & owner_;
    std::shared_ptr<void> surface_;
  };

  void waitIdle()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    idle_.wait(lock, [this] {return active_ == 0;});
  }

  std::size_t active() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_;
  }

private:
  mutable std::mutex mutex_;
  std::condition_variable idle_;
  std::size_t active_{0};
};

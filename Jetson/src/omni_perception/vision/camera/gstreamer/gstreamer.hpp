#pragma once
#include "camera/v4l2_controls.hpp"
#include <atomic>
#include <chrono>
#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace vision_camera {
#if VISION_ENABLE_NVMM
// 调用者持有本帧的 NVMM 到返回为止，转出的 BGR 不再依赖表面或管线。
bool copyNvmmBgr(void * nvmm, cv::Mat & image, std::string & error);
#endif

class GstreamerCapture {
public:
  GstreamerCapture();
  ~GstreamerCapture();
  GstreamerCapture(const GstreamerCapture &) = delete;
  GstreamerCapture & operator=(const GstreamerCapture &) = delete;

  bool open(const std::string & pipeline, const std::atomic<bool> & cancelled,
    bool require_bgr = false, const CameraControls & controls = {});
  /// nvmm：appsink 协商为 memory:NVMM 时持有本帧 NvBufSurface（get() 即 NvBufSurface*，
  /// 释放即归还 GstSample）。need_bgr 为 false 的 NVMM 帧只交付表面，image 为空。
  bool read(cv::Mat & image, std::chrono::steady_clock::time_point & at,
    const std::atomic<bool> & cancelled, std::shared_ptr<void> & nvmm, bool need_bgr = true);
  void close();
  bool isOpen() const;
  cv::Size size() const;
  const std::string & lastError() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}

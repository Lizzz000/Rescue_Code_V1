#pragma once

#include <memory>
#include <string>

#include <gst/gst.h>
#include <opencv2/core.hpp>

namespace vision_camera::detail {
// 系统内存帧输出独占 BGR。NVMM 帧只持有描述符，协商尺寸必须与表面一致。
bool readSample(GstSample * sample, cv::Mat & image, cv::Size & size, std::string & error,
  bool require_bgr, std::shared_ptr<void> & nvmm);
}  // namespace vision_camera::detail

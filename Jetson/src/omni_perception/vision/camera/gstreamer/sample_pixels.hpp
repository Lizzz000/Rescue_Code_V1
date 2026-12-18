#pragma once

#include <memory>
#include <string>

#include <gst/gst.h>
#include <opencv2/core.hpp>

namespace vision_camera::detail {
// 按各平面的实际行跨度读取，输出独占 BGR 图像。NVMM 帧额外保留映射供 CUDA 使用。
bool copySamplePixels(GstSample * sample, cv::Mat & image, std::string & error, bool require_bgr,
  std::shared_ptr<void> & nvmm);
}  // namespace vision_camera::detail

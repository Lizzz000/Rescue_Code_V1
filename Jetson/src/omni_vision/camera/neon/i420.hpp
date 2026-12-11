// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0
// 已验证的全范围 I420 平面转 BGR。亮度宽高为偶数，U/V 各为其一半，各平面保留行跨度。
#pragma once

#include <opencv2/core.hpp>

namespace vision_camera {
cv::Mat fullRangeI420ToBgr(const cv::Mat & luma, const cv::Mat & cb, const cv::Mat & cr);
}

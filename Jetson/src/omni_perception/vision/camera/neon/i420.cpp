#include "camera/neon/i420.hpp"

// ---- 相机色转 ----
// 职责：全范围 I420 到 BGR，只读输入、独占输出。
// Original OpenCV 4.10.0 color_yuv.simd.hpp notice (retained verbatim):
// This file is part of OpenCV project.
// It is subject to the license terms in the LICENSE file found in the top-level directory
// of this distribution and at http://opencv.org/license.html
//
// Adapted portions are distributed under Apache-2.0; the complete upstream license
// is retained in camera/neon/LICENSE-OpenCV.txt. Upstream license: camera/neon/LICENSE-OpenCV.txt.
// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0
// 相机私有融合实现：范围映射与 I420 -> BGR 合并遍历，输入只读、输出独占。
// 定点系数/舍入来自 OpenCV 4.10.0 color_yuv.simd.hpp；实际库输出仍是测试判据。
#include <algorithm>
#include <array>
#include <cstdint>
#if defined(__aarch64__)
#include <arm_neon.h>
#else
#include <opencv2/imgproc.hpp>
#endif

namespace {
constexpr int kLumaScale = 219, kLumaRound = 127;
constexpr int kChromaScale = 224, kChromaRound = 4095;

struct RangeTables {
  std::array<std::uint8_t, 256> luma{}, chroma{};
  constexpr RangeTables()
  {
    for (int value = 0; value < 256; ++value) {
      // 按与 CUDA 相同的整数规则，把 JPEG 全范围映射到 I420 视频范围。
      luma[value] = 16 + (kLumaScale * value + kLumaRound) / 255;
      chroma[value] = (kChromaScale * value + kChromaRound) / 255;
    }
  }
};
constexpr RangeTables ranges;

#if defined(__aarch64__)
constexpr int kY = 1220542, kUB = 2116026, kUG = -409993, kVG = -852492, kVR = 1673527;
constexpr int kRound = 1 << 19, kShift = 20;

inline unsigned char channel(int value)
{
  // 负值立即饱和为 0，移位只处理非负数。
  return cv::saturate_cast<unsigned char>(std::max(value, 0) >> kShift);
}

inline void scalarPixel(
  unsigned char y, int red, int green, int blue, unsigned char * destination)
{
  const int scaled = (ranges.luma[y] - 16) * kY;
  destination[0] = channel(scaled + blue);
  destination[1] = channel(scaled + green);
  destination[2] = channel(scaled + red);
}

inline uint16x8_t divide255(uint16x8_t value)
{
  // n 最大 61215，n+1+(n>>8) 不溢出 uint16；该区间严格等于 floor(n/255)。
  return vshrq_n_u16(vaddq_u16(vaddq_u16(value, vdupq_n_u16(1)),
                            vshrq_n_u16(value, 8)), 8);
}

inline uint16x8_t lumaDelta(uint8x8_t value)
{
  return divide255(vaddq_u16(vmull_u8(value, vdup_n_u8(kLumaScale)), vdupq_n_u16(kLumaRound)));
}

inline int16x8_t chromaDelta(uint8x8_t value)
{
  return vsubq_s16(vreinterpretq_s16_u16(
    divide255(vaddq_u16(vmull_u8(value, vdup_n_u8(kChromaScale)), vdupq_n_u16(kChromaRound)))),
    vdupq_n_s16(128));
}

struct ColorTerms {
  std::array<int32x4_t, 4> red, green, blue;
};

inline ColorTerms colorTerms(const unsigned char * u, const unsigned char * v)
{
  const auto uu = chromaDelta(vld1_u8(u));
  const auto vv = chromaDelta(vld1_u8(v));
  const std::array<int32x4_t, 2> us{
    vmovl_s16(vget_low_s16(uu)), vmovl_s16(vget_high_s16(uu))};
  const std::array<int32x4_t, 2> vs{
    vmovl_s16(vget_low_s16(vv)), vmovl_s16(vget_high_s16(vv))};
  ColorTerms result;
  for (int part = 0; part < 2; ++part) {
    const auto red = vmlaq_n_s32(vdupq_n_s32(kRound), vs[part], kVR);
    const auto green = vmlaq_n_s32(
      vmlaq_n_s32(vdupq_n_s32(kRound), vs[part], kVG), us[part], kUG);
    const auto blue = vmlaq_n_s32(vdupq_n_s32(kRound), us[part], kUB);
    // 每个色度值覆盖相邻两列，并在上下两行共享。
    result.red[part * 2] = vzip1q_s32(red, red);
    result.red[part * 2 + 1] = vzip2q_s32(red, red);
    result.green[part * 2] = vzip1q_s32(green, green);
    result.green[part * 2 + 1] = vzip2q_s32(green, green);
    result.blue[part * 2] = vzip1q_s32(blue, blue);
    result.blue[part * 2 + 1] = vzip2q_s32(blue, blue);
  }
  return result;
}

inline uint8x16_t neonChannel(
  const std::array<int32x4_t, 4> & scaled, const std::array<int32x4_t, 4> & terms)
{
  // 舍入偏置已含在色度项中。ADDHN 直接取和的高 16 位，剩余 4 位在饱和到字节时移除。
  const auto first = vaddhn_high_s32(
    vaddhn_s32(scaled[0], terms[0]), scaled[1], terms[1]);
  const auto second = vaddhn_high_s32(
    vaddhn_s32(scaled[2], terms[2]), scaled[3], terms[3]);
  return vqshrun_high_n_s16(vqshrun_n_s16(first, kShift - 16), second, kShift - 16);
}

inline void neonRow(
  const unsigned char * luma, const ColorTerms & terms, unsigned char * destination)
{
  const auto y = vld1q_u8(luma);
  const auto first = lumaDelta(vget_low_u8(y));
  const auto second = lumaDelta(vget_high_u8(y));
  const std::array<int32x4_t, 4> scaled{
    vmulq_n_s32(vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(first))), kY),
    vmulq_n_s32(vreinterpretq_s32_u32(vmovl_u16(vget_high_u16(first))), kY),
    vmulq_n_s32(vreinterpretq_s32_u32(vmovl_u16(vget_low_u16(second))), kY),
    vmulq_n_s32(vreinterpretq_s32_u32(vmovl_u16(vget_high_u16(second))), kY)};
  const uint8x16x3_t bgr{{
    neonChannel(scaled, terms.blue), neonChannel(scaled, terms.green),
    neonChannel(scaled, terms.red)}};
  vst3q_u8(destination, bgr);
}
#endif
}  // namespace

namespace vision_camera {

cv::Mat fullRangeI420ToBgr(const cv::Mat & luma, const cv::Mat & cb, const cv::Mat & cr)
{
  const int width = luma.cols, height = luma.rows;
  if (width <= 0 || height <= 0 || width % 2 != 0 || height % 2 != 0 ||
    luma.type() != CV_8UC1 || cb.type() != CV_8UC1 || cr.type() != CV_8UC1 ||
    cb.size() != cv::Size(width / 2, height / 2) || cr.size() != cb.size())
  {
    return {};
  }
#if defined(__aarch64__)
  cv::Mat output(height, width, CV_8UC3);
  const auto work = [&](const cv::Range & range) {
      for (int pair = range.start; pair < range.end; ++pair) {
        const auto * y0 = luma.ptr<unsigned char>(pair * 2);
        const auto * y1 = luma.ptr<unsigned char>(pair * 2 + 1);
        const auto * u = cb.ptr<unsigned char>(pair);
        const auto * v = cr.ptr<unsigned char>(pair);
        auto * out0 = output.ptr<unsigned char>(pair * 2);
        auto * out1 = output.ptr<unsigned char>(pair * 2 + 1);
        int x = 0;
        for (; x <= width - 16; x += 16) {
          const auto terms = colorTerms(u + x / 2, v + x / 2);
          const auto offset = static_cast<std::size_t>(x) * 3;
          neonRow(y0 + x, terms, out0 + offset);
          neonRow(y1 + x, terms, out1 + offset);
        }
        for (; x < width; x += 2) {
          const int uu = ranges.chroma[u[x / 2]] - 128;
          const int vv = ranges.chroma[v[x / 2]] - 128;
          const int red = kRound + kVR * vv;
          const int green = kRound + kVG * vv + kUG * uu;
          const int blue = kRound + kUB * uu;
          const auto offset = static_cast<std::size_t>(x) * 3;
          scalarPixel(y0[x], red, green, blue, out0 + offset);
          scalarPixel(y0[x + 1], red, green, blue, out0 + offset + 3);
          scalarPixel(y1[x], red, green, blue, out1 + offset);
          scalarPixel(y1[x + 1], red, green, blue, out1 + offset + 3);
        }
      }
    };
  // 与原 OpenCV 色转相同的阈值/行对范围；不建线程、不改变全局线程数。
  if (static_cast<std::size_t>(width) * height >= 320u * 240u) {
    cv::parallel_for_(cv::Range(0, height / 2), work);
  } else {
    work(cv::Range(0, height / 2));
  }
  return output;
#else
  // OpenCV 按视频范围读紧排图，直接把三个源平面查表写入这一个缓冲。
  cv::Mat limited(height + height / 2, width, CV_8UC1);
  const auto luma_bytes = static_cast<std::size_t>(height) * width;
  cv::Mat limited_luma(height, width, CV_8UC1, limited.data);
  cv::Mat limited_cb(cb.size(), CV_8UC1, limited.data + luma_bytes);
  cv::Mat limited_cr(cr.size(), CV_8UC1, limited.data + luma_bytes + luma_bytes / 4);
  const cv::Mat luma_table(1, 256, CV_8UC1, const_cast<std::uint8_t *>(ranges.luma.data()));
  const cv::Mat chroma_table(1, 256, CV_8UC1, const_cast<std::uint8_t *>(ranges.chroma.data()));
  cv::LUT(luma, luma_table, limited_luma);
  cv::LUT(cb, chroma_table, limited_cb);
  cv::LUT(cr, chroma_table, limited_cr);
  cv::Mat bgr;
  cv::cvtColor(limited, bgr, cv::COLOR_YUV2BGR_I420);
  return bgr;
#endif
}

}  // namespace vision_camera

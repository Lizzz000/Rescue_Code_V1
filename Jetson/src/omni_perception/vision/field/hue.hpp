#pragma once

struct FieldConfig;

namespace vision_field::detail {

// OpenCV 八位 Lab 的 a/b 偏移、相对色度定点移位和 NEON 可表示的色度上限。
constexpr int kLabOffset = 128;
constexpr int kChromaShift = 6;
constexpr double kMaxChromaRatio = 4.0;

// 扇区宽度须小于 180°。CPU、NEON 和 CUDA 使用同一个定点阈值。
struct HueSector
{
  HueSector(double hue_lo_deg, double hue_hi_deg, double chroma_ratio_min,
    double light_min, double light_max);
  static HueSector purple(const FieldConfig & cfg);
  static HueSector interior(const FieldConfig & cfg);

#if defined(__CUDACC__)
  __host__ __device__
#endif
  unsigned char classify(const unsigned char * lab) const
  {
    const int a = lab[1] - kLabOffset;
    const int b = lab[2] - kLabOffset;
    const int light = lab[0];
    const int chroma = (a < 0 ? -a : a) + (b < 0 ? -b : b);
    // 像素须在下界逆时针侧、上界顺时针侧，并满足相对色度与亮度门槛。
    const bool inside = chroma != 0 && lo_a * b - lo_b * a >= 0 && a * hi_b - b * hi_a >= 0;
    const bool vivid = (chroma << kChromaShift) >= ratio_q * light;
    return inside && vivid && light >= light_lo && light <= light_hi ? 255 : 0;
  }

  short lo_a, lo_b, hi_a, hi_b;
  unsigned short ratio_q;
  unsigned char light_lo, light_hi;
};

}  // namespace vision_field::detail

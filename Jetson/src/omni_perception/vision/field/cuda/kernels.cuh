#pragma once

#include "field/hue.hpp"

namespace vision_field::detail {

extern "C" __global__ void classifyField(
  const unsigned char * lab, unsigned char * purple, unsigned char * interior,
  int width, int height, HueSector purple_sector, HueSector interior_sector)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= width || y >= height) {return;}
  const int index = y * width + x;
  const auto * pixel = lab + 3 * index;
  purple[index] = purple_sector.classify(pixel);
  interior[index] = interior_sector.classify(pixel);
}

template<bool Erode>
__device__ void filterField(
  const unsigned char * input, unsigned char * output, int width, int height,
  int radius_x, int radius_y)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= width || y >= height) {return;}

  // 和 OpenCV 默认边界一致，图外像素对腐蚀和膨胀均为中性。
  constexpr unsigned char hit = Erode ? 0 : 255;
  const int left = max(0, x - radius_x);
  const int right = min(width - 1, x + radius_x);
  const int top = max(0, y - radius_y);
  const int bottom = min(height - 1, y + radius_y);
  for (int row = top; row <= bottom; ++row) {
    for (int col = left; col <= right; ++col) {
      if (input[row * width + col] == hit) {
        output[y * width + x] = hit;
        return;
      }
    }
  }
  output[y * width + x] = 255 - hit;
}

extern "C" __global__ void erodeField(
  const unsigned char * input, unsigned char * output, int width, int height,
  int radius_x, int radius_y)
{
  filterField<true>(input, output, width, height, radius_x, radius_y);
}

extern "C" __global__ void dilateField(
  const unsigned char * input, unsigned char * output, int width, int height,
  int radius_x, int radius_y)
{
  filterField<false>(input, output, width, height, radius_x, radius_y);
}

}  // namespace vision_field::detail

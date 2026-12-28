#include "frame_input.hpp"
#include <cassert>
#include <cstdio>

int main()
{
  gazebo_vision::FrameInput input;
  // 两行各一个 RGB 像素，首行补齐到 4 字节，末行没有填充。
  std::string pixels{"\x01\x02\x03\x00\x04\x05\x06", 7};
  input.receiveRgb(1, 2, 4, pixels, 10);
  assert(!input.take());
  assert(!input.activate({"field", 1, 0}));
  assert(input.activate({"field", 1, 10}));
  input.receiveRgb(1, 2, 4, pixels, 9);
  assert(!input.take());
  input.receiveRgb(1, 2, 4, pixels, 10);
  pixels[0] = 42;
  input.receiveRgb(0, 2, 4, pixels, 11);
  input.receiveRgb(1, 0, 4, pixels, 11);
  input.receiveRgb(1, 2, 2, pixels, 11);
  input.receiveRgb(1, 2, 4, std::string_view(pixels).substr(0, 6), 11);
  input.receiveRgb(0x55555556U, 1, 3, pixels, 11);  // 32 位 width * 3 会回绕
  input.receiveRgb(1, 0x40000001U, 4, pixels, 11);
  input.receiveRgb(1, UINT32_MAX, UINT32_MAX, pixels, 11);
  assert(!input.activate({"field", 1, 10}));
  assert(!input.activate({"seg", 2, 9}));
  const auto frame = input.take();
  assert(frame && frame->task == "field" && frame->stamp_ns == 10);
  assert(frame->image.size() == cv::Size(1, 2));
  assert(frame->image.at<cv::Vec3b>(0, 0) == cv::Vec3b(3, 2, 1));
  assert(frame->image.at<cv::Vec3b>(1, 0) == cv::Vec3b(6, 5, 4));
  assert(!input.take());

  input.receiveRgb(1, 2, 4, pixels, 11);
  assert(input.activate({"field", 2, 10}));
  assert(!input.take());
  input.receiveRgb(1, 2, 4, pixels, 12);
  assert(input.activate({"field", 2, 13}));
  assert(!input.take());
  input.receiveRgb(1, 2, 4, pixels, 14);
  assert(input.activate({"seg", 0, 15}));
  assert(!input.take());
  input.receiveRgb(1, 2, 4, pixels, 16);
  input.receiveRgb(1, 2, 4, pixels, 17);
  const auto next = input.take();
  assert(next && next->stamp_ns == 17 && next->task == "seg");
  std::puts("test_frame_input PASSED");
}

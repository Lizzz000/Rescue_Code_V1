#include "camera/gstreamer/gstreamer.hpp"

#include <gst/app/gstappsink.h>
#include <nvbufsurface.h>

#include <array>
#include <iostream>

namespace {
int pulls = 0;
int releases = 0;
int maps = 0;
int syncs = 0;
int unmaps = 0;
bool fail_sync = false;
bool wrong_size = false;
bool i420 = false;
int failures = 0;

void check(bool condition, const char * message)
{
  if (condition) {return;}
  ++failures;
  std::cerr << message << '\n';
}

struct Sample
{
  NvBufSurfaceParams params{};
  NvBufSurface surface{1, 1, &params};
  std::array<unsigned char, 40 * 4> pixels{};

  Sample()
  {
    params.width = 8;
    params.height = 4;
    params.colorFormat = NVBUF_COLOR_FORMAT_BGRx;
    auto & layout = params.planeParams;
    if (i420) {
      params.colorFormat = NVBUF_COLOR_FORMAT_YUV420_ER;
      layout.num_planes = 3;
      pixels.fill(128);
      for (unsigned plane = 0; plane < 3; ++plane) {
        layout.width[plane] = plane == 0 ? 8 : 4;
        layout.height[plane] = plane == 0 ? 4 : 2;
        layout.pitch[plane] = plane == 0 ? 12 : 8;
        layout.psize[plane] = layout.pitch[plane] * layout.height[plane];
        layout.bytesPerPix[plane] = 1;
        params.mappedAddr.addr[plane] = pixels.data() + plane * 48;
      }
      pixels[12] = 255;
      pixels[36] = 0;
      return;
    }
    layout.num_planes = 1;
    layout.width[0] = params.width;
    layout.height[0] = params.height;
    layout.pitch[0] = 40;
    layout.psize[0] = pixels.size();
    layout.bytesPerPix[0] = 4;
    pixels[40] = 17;
    pixels[41] = 32;
    pixels[42] = 91;
    params.mappedAddr.addr[0] = pixels.data();
  }
};
}  // namespace

int NvBufSurfaceMap(NvBufSurface *, int, int, NvBufSurfaceMemMapFlags) {++maps; return 0;}
int NvBufSurfaceSyncForCpu(NvBufSurface *, int, int) {++syncs; return fail_sync ? -1 : 0;}
int NvBufSurfaceUnMap(NvBufSurface *, int, int) {++unmaps; return 0;}

// 只替换 appsink 交付和 Jetson SDK 边界，样本引用、描述符映射、首帧缓存和转色都走生产实现。
extern "C" GstSample * __wrap_gst_app_sink_try_pull_sample(GstAppSink *, GstClockTime)
{
  ++pulls;
  auto * frame = new Sample;
  auto * buffer = gst_buffer_new_wrapped_full(GST_MEMORY_FLAG_READONLY, &frame->surface,
    sizeof(frame->surface), 0, sizeof(frame->surface), frame,
    [](gpointer value) {delete static_cast<Sample *>(value); ++releases;});
  std::string format = i420 ? "I420" : "BGRx";
  const auto caps_text = "video/x-raw(memory:NVMM),format=" + format +
    (wrong_size ? ",width=16,height=4" : ",width=8,height=4");
  auto * caps = gst_caps_from_string(caps_text.c_str());
  auto * sample = gst_sample_new(buffer, caps, nullptr, nullptr);
  gst_caps_unref(caps);
  gst_buffer_unref(buffer);
  return sample;
}

int main()
{
  const std::string pipeline = "videotestsrc is-live=true ! appsink sync=false";
  std::atomic<bool> cancelled{false};
  vision_camera::GstreamerCapture capture;
  std::shared_ptr<void> surface;
  cv::Mat image;
  std::chrono::steady_clock::time_point stamp;
  check(capture.open(pipeline, cancelled) && capture.size() == cv::Size(8, 4), "预取 NVMM 首帧尺寸");
  check(capture.read(image, stamp, cancelled, surface, false) && image.empty() && surface &&
    stamp.time_since_epoch().count() != 0, "仅分割时交付 NVMM 和源时间");
  check(pulls == 1 && releases == 0 && maps == 0 && syncs == 0, "首帧只获取一次且不读 CPU 像素");
  check(capture.read(image, stamp, cancelled, surface, true) && surface &&
    image.size() == capture.size() && image.at<cv::Vec3b>(1, 0) == cv::Vec3b(17, 32, 91),
    "切换到场地或预览后按像素跨度转 BGR");
  check(maps == 1 && syncs == 1 && unmaps == 1 && releases == 1, "只映射被消费的 BGR 帧");
  const auto saved = image;
  fail_sync = true;
  check(capture.read(image, stamp, cancelled, surface, false) && image.empty() && surface &&
    syncs == 1 && releases == 2, "切回分割后不再转色，清除上一帧图像");
  check(!saved.empty() && saved.at<cv::Vec3b>(1, 0) == cv::Vec3b(17, 32, 91),
    "已交付 BGR 在旧表面释放后仍独立有效");
  check(!capture.read(image, stamp, cancelled, surface, true) && !surface && image.empty() &&
    stamp.time_since_epoch().count() == 0 && maps == 2 && syncs == 2 && unmaps == 2 &&
    pulls == releases && capture.lastError() == "NvBufSurfaceSyncForCpu failed",
    "需要 BGR 时 CPU 同步失败必须释放并报告原始错误");
  fail_sync = false;
  wrong_size = true;
  check(!capture.open(pipeline, cancelled) && pulls == releases && maps == 2 &&
    capture.lastError() == "NVMM surface size does not match appsink caps",
    "纯 NVMM 帧同样拒绝不一致的尺寸");
  wrong_size = false;
  check(capture.open(pipeline, cancelled) && capture.read(image, stamp, cancelled, surface, true) &&
    !image.empty() && maps == 3, "首帧也能按需要转色");
  surface.reset();
  capture.close();
  i420 = true;
  check(capture.open(pipeline, cancelled) && capture.read(image, stamp, cancelled, surface, false) &&
    image.empty() && surface && maps == 3, "MJPEG 解码后的 I420 纯分割不访问 CPU 像素");
  std::string error;
  check(vision_camera::copyNvmmBgr(surface.get(), image, error) &&
    image.at<cv::Vec3b>(1, 0) == cv::Vec3b(255, 255, 255) &&
    image.at<cv::Vec3b>(3, 0) == cv::Vec3b(0, 0, 0) && maps == 4 && unmaps == 4,
    "推理准入后按需转换三平面 I420，保留亮度范围与行跨度");
  surface.reset();
  capture.close();
  check(pulls == releases, "全部样本归还");
  return failures == 0 ? 0 : 1;
}

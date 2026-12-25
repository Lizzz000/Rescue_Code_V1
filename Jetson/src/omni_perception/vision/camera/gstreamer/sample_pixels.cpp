#include "camera/gstreamer/sample_pixels.hpp"

#include <cstdint>
#include <utility>

#include <gst/video/video.h>
#include <opencv2/imgproc.hpp>

#include "camera/neon/i420.hpp"
#if VISION_ENABLE_NVMM
#include "camera/gstreamer/gstreamer.hpp"
#include "camera/gstreamer/nvmm_pixels.hpp"
#endif

namespace vision_camera {
#if VISION_ENABLE_NVMM
namespace {
struct NvmmSampleMap {
  GstSample * sample;
  GstBuffer * buffer;
  GstMapInfo map{};
  bool mapped{false};

  NvmmSampleMap(GstSample * retained, GstBuffer * source)
  : sample(gst_sample_ref(retained)), buffer(source) {}
  ~NvmmSampleMap()
  {
    if (mapped) {gst_buffer_unmap(buffer, &map);}
    gst_sample_unref(sample);
  }
};

bool retainNvmm(GstSample * sample, GstBuffer * buffer, cv::Size size,
  std::string & error, std::shared_ptr<void> & nvmm)
{
  // NvBufSurface 描述符属于 GstBuffer 映射，最后一个消费者释放帧时才解除映射并归还 sample。
  auto mapped = std::make_shared<NvmmSampleMap>(sample, buffer);
  mapped->mapped = gst_buffer_map(buffer, &mapped->map, GST_MAP_READ);
  if (!mapped->mapped) {error = "cannot map NVMM buffer"; return false;}
  if (!mapped->map.data || mapped->map.size < sizeof(NvBufSurface)) {
    error = "NVMM buffer does not contain a surface descriptor";
    return false;
  }
  auto * surface = reinterpret_cast<NvBufSurface *>(mapped->map.data);
  if (!detail::validNvmmLayout(surface, error)) {return false;}
  const auto & params = surface->surfaceList[0];
  if (static_cast<int>(params.width) != size.width || static_cast<int>(params.height) != size.height) {
    error = "NVMM surface size does not match appsink caps";
    return false;
  }
  nvmm = std::shared_ptr<void>(std::move(mapped), surface);
  return true;
}
}  // namespace

bool copyNvmmBgr(void * nvmm, cv::Mat & image, std::string & error)
{
  return detail::withNvmmCpuPixels(static_cast<NvBufSurface *>(nvmm), error,
    [&](const NvBufSurfaceParams & params) {
      const int width = static_cast<int>(params.width);
      const int height = static_cast<int>(params.height);
      if (params.colorFormat == NVBUF_COLOR_FORMAT_BGRx) {
        const cv::Mat bgrx(height, width, CV_8UC4, params.mappedAddr.addr[0], params.planeParams.pitch[0]);
        cv::cvtColor(bgrx, image, cv::COLOR_BGRA2BGR);
      } else {
        const cv::Mat luma(height, width, CV_8UC1, params.mappedAddr.addr[0], params.planeParams.pitch[0]);
        const cv::Mat cb(height / 2, width / 2, CV_8UC1,
          params.mappedAddr.addr[1], params.planeParams.pitch[1]);
        const cv::Mat cr(height / 2, width / 2, CV_8UC1,
          params.mappedAddr.addr[2], params.planeParams.pitch[2]);
        image = fullRangeI420ToBgr(luma, cb, cr);
      }
    });
}
#endif

bool detail::readSample(GstSample * sample, cv::Mat & image, cv::Size & size, std::string & error,
  bool require_bgr, std::shared_ptr<void> & nvmm)
{
  GstVideoInfo info;
  gst_video_info_init(&info);
  GstCaps * caps = gst_sample_get_caps(sample);
  GstBuffer * buffer = gst_sample_get_buffer(sample);
  if (!caps || !buffer || !gst_video_info_from_caps(&info, caps)) {
    error = "appsink sample has no supported raw video caps/buffer";
    return false;
  }
  const auto format = GST_VIDEO_INFO_FORMAT(&info);
  const auto * features = gst_caps_get_features(caps, 0);
  const bool has_nvmm = features && gst_caps_features_contains(features, "memory:NVMM");
  if (require_bgr && (has_nvmm || format != GST_VIDEO_FORMAT_BGR)) {
    error = "custom camera pipeline must deliver system-memory BGR at appsink; negotiated " +
      std::string(gst_video_format_to_string(format)) + (has_nvmm ? " in NVMM" : "");
    return false;
  }
  size = cv::Size(GST_VIDEO_INFO_WIDTH(&info), GST_VIDEO_INFO_HEIGHT(&info));
  if (has_nvmm) {
#if VISION_ENABLE_NVMM
    return retainNvmm(sample, buffer, size, error, nvmm);
#else
    (void)nvmm;
    error = "NVMM capture is unavailable in this build";
    return false;
#endif
  }
  if (format != GST_VIDEO_FORMAT_BGR && format != GST_VIDEO_FORMAT_I420) {
    error = std::string("unsupported appsink raw format: ") + gst_video_format_to_string(format);
    return false;
  }
  const int width = size.width;
  const int height = size.height;
  if (width <= 0 || height <= 0 ||
    (format == GST_VIDEO_FORMAT_I420 && (width % 2 || height % 2 || height > G_MAXINT / 3 * 2)))
  {
    error = "appsink delivered invalid dimensions for its pixel format";
    return false;
  }

  GstVideoFrame mapped{};
  if (!gst_video_frame_map(&mapped, &info, buffer, GST_MAP_READ)) {
    error = "cannot map appsink video frame";
    return false;
  }
  struct Unmap {GstVideoFrame * frame; ~Unmap() {gst_video_frame_unmap(frame);}} unmap{&mapped};
  auto planeView = [&](int plane, int rows, int cols, int channels) -> cv::Mat {
      auto * pixels = GST_VIDEO_FRAME_PLANE_DATA(&mapped, plane);
      const int stride = GST_VIDEO_FRAME_PLANE_STRIDE(&mapped, plane);
      if (!pixels || stride < static_cast<std::int64_t>(cols) * channels) {return {};}
      return cv::Mat(rows, cols, CV_8UC(channels), pixels, static_cast<std::size_t>(stride));
    };

  if (format == GST_VIDEO_FORMAT_BGR) {
    const auto bgr = planeView(0, height, width, 3);
    if (!bgr.empty()) {bgr.copyTo(image);}
  } else {
    const auto luma = planeView(0, height, width, 1);
    const auto cb = planeView(1, height / 2, width / 2, 1);
    const auto cr = planeView(2, height / 2, width / 2, 1);
    if (!luma.empty() && !cb.empty() && !cr.empty()) {
      // 三个平面各自保留映射步长，转换时直接读，省掉紧排 I420 的整帧复制。
      image = fullRangeI420ToBgr(luma, cb, cr);
    }
  }
  if (image.empty()) {
    error = "appsink plane has no data or its stride is smaller than the visible row";
    return false;
  }
  return true;
}
}  // namespace vision_camera

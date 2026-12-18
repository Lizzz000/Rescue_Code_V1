#include "camera/gstreamer/gstreamer.hpp"

#include <algorithm>
#include <cstdint>
#include <utility>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <gst/app/gstappsink.h>
#include <gst/video/video.h>
#include "camera/neon/i420.hpp"
#if VISION_ENABLE_NVMM
#include "camera/gstreamer/nvmm_pixels.hpp"
#endif

namespace vision_camera {
namespace {
using Clock = std::chrono::steady_clock;
constexpr auto kWaitBudget = std::chrono::seconds(2);
constexpr auto kPollPeriod = std::chrono::milliseconds(100);

// 不运行 GLib main loop：同步丢弃无消费者的通知，只保留第一个终止消息。
// callback 在发消息的插件线程执行，不能在这里等待采集线程或修改其诊断字符串。
struct TerminalMessage {
  std::atomic<GstMessage *> message{nullptr};
  ~TerminalMessage()
  {
    if (auto * retained = message.load(std::memory_order_relaxed)) {gst_message_unref(retained);}
  }
};

GstBusSyncReply captureBusMessage(GstBus *, GstMessage * message, gpointer data)
{
  auto & terminal = *static_cast<TerminalMessage *>(data);
  if (GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR || GST_MESSAGE_TYPE(message) == GST_MESSAGE_EOS) {
    // 单个强引用使 ERROR/EOS 风暴也保持常量内存；首个终止事件确定本次会话的结局。
    GstMessage * retained = gst_message_ref(message);
    GstMessage * expected = nullptr;
    if (!terminal.message.compare_exchange_strong(expected, retained,
        std::memory_order_release, std::memory_order_relaxed))
    {
      gst_message_unref(retained);
    }
  }
  // GstBusSyncHandler 的 DROP 合同要求 handler 释放原始消息引用。
  gst_message_unref(message);
  return GST_BUS_DROP;
}

// GstVideoFrame 可能含行/平面对齐填充，不能直接按总字节数解释成紧密 Mat。
// 每张交付图独立拥有像素，释放 sample 或下一帧到来都不会修改它。
#if VISION_ENABLE_NVMM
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

// CPU 侧从 NVMM 的各平面直接转换为独占的 BGR 图像，CUDA 推理仍读取同一块 NVMM。
bool copyNvmm(GstSample * sample, GstBuffer * buffer, cv::Mat & image,
  std::string & error, std::shared_ptr<void> & nvmm)
{
  // NvBufSurface itself belongs to the GstBuffer mapping. Retain that mapping together
  // with the sample until the last CUDA/CPU consumer releases this frame.
  auto mapped = std::make_shared<NvmmSampleMap>(sample, buffer);
  mapped->mapped = gst_buffer_map(buffer, &mapped->map, GST_MAP_READ);
  if (!mapped->mapped) {error = "cannot map NVMM buffer"; return false;}
  if (!mapped->map.data || mapped->map.size < sizeof(NvBufSurface)) {
    error = "NVMM buffer does not contain a surface descriptor";
    return false;
  }
  auto * surface = reinterpret_cast<NvBufSurface *>(mapped->map.data);
  const bool copied = detail::withNvmmCpuPixels(surface, error,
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
  if (!copied) {return false;}
  nvmm = std::shared_ptr<void>(std::move(mapped), surface);
  return true;
}
#endif

bool copyPixels(GstSample * sample, cv::Mat & image, std::string & error, bool require_bgr,
  std::shared_ptr<void> & nvmm)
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
  if (has_nvmm) {
#if VISION_ENABLE_NVMM
    return copyNvmm(sample, buffer, image, error, nvmm);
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
  const int width = GST_VIDEO_INFO_WIDTH(&info);
  const int height = GST_VIDEO_INFO_HEIGHT(&info);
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
}  // namespace

struct GstreamerCapture::Impl {
  GstElement * pipeline{nullptr};
  GstAppSink * sink{nullptr};
  GstBus * bus{nullptr};
  TerminalMessage * terminal{nullptr};  // 归 bus handler 的 destroy-notify 所有。
  cv::Mat primed;
  std::shared_ptr<void> primed_nvmm;
  Clock::time_point primed_at{};
  cv::Size delivered_size;
  std::string error;
  bool received_sample{false};
  bool require_bgr{false};

  bool terminalError(bool check_eos = false)
  {
    // 引用直到解绑 handler 才释放；open/read/close 由同一采集线程顺序执行。
    GstMessage * message = terminal ? terminal->message.load(std::memory_order_acquire) : nullptr;
    if (message && GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR) {
      GError * detail = nullptr;
      gchar * debug = nullptr;
      gst_message_parse_error(message, &detail, &debug);
      error = std::string("GStreamer capture failed: ") + (detail ? detail->message : "unknown error");
      if (detail) {g_error_free(detail);}
      g_free(debug);
      return true;
    }
    // 尚未启动时 is_eos 也可能为真；首帧前须有真实 bus EOS。
    // 拉取超时后仍可能收到末帧，因此以 appsink 的队列状态确认已排空。
    if (check_eos && (received_sample || message) && gst_app_sink_is_eos(sink)) {
      error = "GStreamer input reached EOS";
      return true;
    }
    return false;
  }

  bool poll(cv::Mat & image, Clock::time_point & at, const std::atomic<bool> & cancelled,
    Clock::time_point deadline, std::shared_ptr<void> & nvmm)
  {
    while (!cancelled.load(std::memory_order_relaxed)) {
      if (terminalError()) {return false;}
      const auto now = Clock::now();
      if (now >= deadline) {error = "GStreamer delivered no frame within 2000 ms"; return false;}
      const auto wait = std::min(std::chrono::duration_cast<std::chrono::nanoseconds>(deadline - now),
        std::chrono::duration_cast<std::chrono::nanoseconds>(kPollPeriod));
      GstSample * sample = gst_app_sink_try_pull_sample(sink, static_cast<GstClockTime>(wait.count()));
      const auto received_at = Clock::now();
      struct Release {GstSample * sample; ~Release() {if (sample) {gst_sample_unref(sample);}}} release{sample};
      if (terminalError(sample == nullptr)) {return false;}
      if (sample) {
        if (cancelled.load(std::memory_order_relaxed)) {break;}
        // 源时间来自 appsink 交付时刻，刻意不采用插件可能重写的 PTS。
        if (!copyPixels(sample, image, error, require_bgr, nvmm)) {return false;}
        if (terminalError()) {image.release(); nvmm.reset(); return false;}
        if (cancelled.load(std::memory_order_relaxed)) {image.release(); nvmm.reset(); break;}
        delivered_size = image.size();
        at = received_at;
        received_sample = true;
        error.clear();
        return true;
      }
    }
    error = "GStreamer capture cancelled";
    return false;
  }

  bool start(GstElement * owned, const std::atomic<bool> & cancelled, const CameraControls & controls)
  {
    pipeline = owned;
    if (!pipeline || !GST_IS_BIN(pipeline)) {
      error = "GStreamer capture requires a pipeline containing one appsink";
      return false;
    }
    if (cancelled.load(std::memory_order_relaxed)) {error = "GStreamer capture cancelled"; return false;}
    GstIterator * iterator = gst_bin_iterate_recurse(GST_BIN(pipeline));
    GValue item = G_VALUE_INIT;
    bool done = false;
    unsigned count = 0;
    while (!done) {
      switch (gst_iterator_next(iterator, &item)) {
        case GST_ITERATOR_OK: {
          auto * element = GST_ELEMENT(g_value_get_object(&item));
          if (GST_IS_APP_SINK(element)) {
            ++count;
            if (!sink) {sink = GST_APP_SINK(gst_object_ref(element));}
          }
          g_value_reset(&item);
          break;
        }
        case GST_ITERATOR_RESYNC:
          if (sink) {gst_object_unref(sink); sink = nullptr;}
          count = 0;
          gst_iterator_resync(iterator);
          break;
        default: done = true; break;
      }
    }
    if (G_VALUE_TYPE(&item)) {g_value_unset(&item);}
    gst_iterator_free(iterator);
    if (count != 1) {error = "GStreamer capture requires exactly one appsink"; return false;}
    bus = gst_element_get_bus(pipeline);
    if (!bus) {error = "GStreamer capture pipeline has no bus"; return false;}
    // 新会话丢弃启动前的通知；PLAYING 前安装 handler，后续消息不进入异步队列。
    gst_bus_set_flushing(bus, true);
    terminal = new TerminalMessage;
    gst_bus_set_sync_handler(bus, captureBusMessage, terminal,
      [](gpointer data) {delete static_cast<TerminalMessage *>(data);});
    gst_bus_set_flushing(bus, false);
    gst_app_sink_set_emit_signals(sink, false);
    gst_app_sink_set_drop(sink, true);
    gst_app_sink_set_max_buffers(sink, 1);
    gst_app_sink_set_wait_on_eos(sink, false);
    // READY opens this v4l2src instance. Its descriptor stays owned by the pipeline.
    gint camera_fd = -1;
    if (!controls.empty()) {
      if (gst_element_set_state(pipeline, GST_STATE_READY) == GST_STATE_CHANGE_FAILURE) {
        error = "cannot open the camera to restore its V4L2 controls";
        return false;
      }
      auto * source = gst_bin_get_by_name(GST_BIN(pipeline), "rescue_camera_source");
      if (source) {
        g_object_get(source, "device-fd", &camera_fd, nullptr);
        gst_object_unref(source);
      }
      if (camera_fd < 0) {error = "camera did not expose an open V4L2 descriptor"; return false;}
      if (!cameraControls(camera_fd, controls, ControlOperation::Apply, error)) {return false;}
    }
    if (cancelled.load(std::memory_order_relaxed)) {error = "GStreamer capture cancelled"; return false;}
    // READY 配置控件时相机无法出帧，从请求 PLAYING 才开始计首帧预算。
    const auto deadline = Clock::now() + kWaitBudget;
    if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
      if (!terminalError()) {
        error = "GStreamer capture cannot enter PLAYING";
      }
      return false;
    }
    if (!poll(primed, primed_at, cancelled, deadline, primed_nvmm)) {return false;}
    if (controls.empty()) {return true;}
    // 协商后回读控件；回读期间发生的终止也使预取帧失效。
    return cameraControls(camera_fd, controls, ControlOperation::Verify, error) && !terminalError();
  }
};

GstreamerCapture::GstreamerCapture() : impl_(std::make_unique<Impl>()) {}
GstreamerCapture::~GstreamerCapture() {close();}

bool GstreamerCapture::open(const std::string & description, const std::atomic<bool> & cancelled,
  bool require_bgr, const CameraControls & controls)
{
  close();
  impl_->error.clear();
  if (cancelled.load(std::memory_order_relaxed)) {impl_->error = "GStreamer capture cancelled"; return false;}
  impl_->require_bgr = require_bgr;
  GError * error = nullptr;
  if (!gst_init_check(nullptr, nullptr, &error)) {
    impl_->error = std::string("GStreamer init failed: ") + (error ? error->message : "unknown error");
    if (error) {g_error_free(error);}
    return false;
  }
  GstElement * pipeline = gst_parse_launch(description.c_str(), &error);
  if (error) {
    impl_->error = std::string("GStreamer pipeline parse failed: ") + error->message;
    g_error_free(error);
    if (pipeline) {gst_object_unref(pipeline);}
    return false;
  }
  if (!impl_->start(pipeline, cancelled, controls)) {close(); return false;}
  return true;
}

bool GstreamerCapture::read(cv::Mat & image, Clock::time_point & at,
  const std::atomic<bool> & cancelled, std::shared_ptr<void> & nvmm)
{
  image.release();
  nvmm.reset();
  at = {};
  if (cancelled.load(std::memory_order_relaxed)) {impl_->error = "GStreamer capture cancelled"; return false;}
  if (!isOpen()) {impl_->error = "GStreamer capture is not open"; return false;}
  if (impl_->terminalError()) {
    impl_->primed.release();
    impl_->primed_nvmm.reset();
    impl_->primed_at = {};
    return false;
  }
  if (!impl_->primed.empty()) {
    image = std::move(impl_->primed);
    nvmm = std::move(impl_->primed_nvmm);
    at = impl_->primed_at;
    impl_->primed_at = {};
    return true;
  }
  return impl_->poll(image, at, cancelled, Clock::now() + kWaitBudget, nvmm);
}

void GstreamerCapture::close()
{
  // 采集线程可在打开失败或重连时自行释放；所有者须先 join，取消线程只置标志，不跨线程释放资源。
  impl_->primed_nvmm.reset();
  if (impl_->pipeline) {gst_element_set_state(impl_->pipeline, GST_STATE_NULL);}
  if (impl_->sink) {gst_object_unref(impl_->sink); impl_->sink = nullptr;}
  if (impl_->bus) {
    // GStreamer 1.16.3+ 的解绑是线程安全的；notify 在 callback 不再使用状态后释放。
    gst_bus_set_sync_handler(impl_->bus, nullptr, nullptr, nullptr);
    impl_->terminal = nullptr;
    gst_object_unref(impl_->bus);
    impl_->bus = nullptr;
  }
  if (impl_->pipeline) {gst_object_unref(impl_->pipeline); impl_->pipeline = nullptr;}
  impl_->primed.release();
  impl_->primed_at = {};
  impl_->delivered_size = {};
  impl_->received_sample = false;
  impl_->require_bgr = false;
}
bool GstreamerCapture::isOpen() const {return impl_->pipeline && impl_->sink;}
cv::Size GstreamerCapture::size() const {return impl_->delivered_size;}
const std::string & GstreamerCapture::lastError() const {return impl_->error;}
}  // namespace vision_camera

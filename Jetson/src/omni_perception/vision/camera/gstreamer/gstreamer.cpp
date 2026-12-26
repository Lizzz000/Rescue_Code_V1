#include "camera/gstreamer/gstreamer.hpp"

#include "camera/gstreamer/sample_pixels.hpp"

#include <algorithm>
#include <utility>

#include <gst/app/gstappsink.h>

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
        cv::Size size;
        if (!detail::readSample(sample, image, size, error, require_bgr, nvmm)) {return false;}
        if (terminalError()) {image.release(); nvmm.reset(); return false;}
        if (cancelled.load(std::memory_order_relaxed)) {image.release(); nvmm.reset(); break;}
        delivered_size = size;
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

    gst_app_sink_set_wait_on_eos(sink, false);
    // READY opens this v4l2src instance. Its descriptor stays owned by the pipeline.
    const auto cameraFd = [this]() {
      gint camera_fd = -1;
      auto * source = gst_bin_get_by_name(GST_BIN(pipeline), "rescue_camera_source");
      if (source) {
        g_object_get(source, "device-fd", &camera_fd, nullptr);
        gst_object_unref(source);
      }
      if (camera_fd < 0) {error = "camera did not expose an open V4L2 descriptor";}
      return camera_fd;
    };
    if (!controls.empty()) {
      if (gst_element_set_state(pipeline, GST_STATE_READY) == GST_STATE_CHANGE_FAILURE) {
        if (!terminalError()) {error = "cannot open the camera to restore its V4L2 controls";}
        return false;
      }
      const gint camera_fd = cameraFd();
      if (camera_fd < 0) {return false;}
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
    if (terminalError()) {return false;}
    if (controls.empty()) {return true;}
    const gint camera_fd = cameraFd();
    if (camera_fd < 0) {return false;}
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
  const std::atomic<bool> & cancelled, std::shared_ptr<void> & nvmm, bool need_bgr)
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
  if (impl_->primed_nvmm || !impl_->primed.empty()) {
    image = std::move(impl_->primed);
    nvmm = std::move(impl_->primed_nvmm);
    at = impl_->primed_at;
    impl_->primed_at = {};
  } else if (!impl_->poll(image, at, cancelled, Clock::now() + kWaitBudget, nvmm)) {
    return false;
  }
#if VISION_ENABLE_NVMM
  // 首帧与后续帧均按本次读取需求转色，open() 不提前访问整帧 CPU 像素。
  if (nvmm && need_bgr && !copyNvmmBgr(nvmm.get(), image, impl_->error)) {
    image.release();
    nvmm.reset();
    at = {};
    return false;
  }
#else
  (void)need_bgr;
#endif
  return true;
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

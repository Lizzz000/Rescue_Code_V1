#include "camera/camera.hpp"
#include "camera/neon/i420.hpp"

#include <gst/gst.h>
#include <linux/videodev2.h>
#include <opencv2/imgproc.hpp>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <iostream>
#include <string>
#include <thread>

namespace {
constexpr int fake_fd = 31234;
int brightness = 0;
int writes = 0;
int reads = 0;
bool drift = false;

// Stand in for v4l2src, keeping its descriptor property and a live source pad.
struct ControlDevice { GstBin parent; };
struct ControlDeviceClass { GstBinClass parent; };
G_DEFINE_TYPE(ControlDevice, control_device, GST_TYPE_BIN)

void get_device_fd(GObject * object, guint id, GValue * value, GParamSpec * spec)
{
  if (id == 1) {g_value_set_int(value, fake_fd);}
  else {G_OBJECT_WARN_INVALID_PROPERTY_ID(object, id, spec);}
}

void control_device_init(ControlDevice * device)
{
  auto * source = gst_element_factory_make("videotestsrc", nullptr);
  if (!source) {return;}
  g_object_set(source, "is-live", TRUE, nullptr);
  gst_bin_add(GST_BIN(device), source);
  auto * pad = gst_element_get_static_pad(source, "src");
  gst_element_add_pad(GST_ELEMENT(device), gst_ghost_pad_new("src", pad));
  gst_object_unref(pad);
}
void control_device_class_init(ControlDeviceClass * klass)
{
  auto * object = G_OBJECT_CLASS(klass);
  object->get_property = get_device_fd;
  g_object_class_install_property(object, 1,
    g_param_spec_int("device-fd", "Device FD", "Test control descriptor", -1, G_MAXINT, -1, G_PARAM_READABLE));
  gst_element_class_set_static_metadata(GST_ELEMENT_CLASS(klass), "Test control device",
    "Generic/Bin", "Supplies a simulated V4L2 descriptor", "GC Rescue");
}

bool strided_color_matches_reference(cv::Size size)
{
  const int width = size.width, height = size.height;
  cv::Mat y_backing(height, width + 7, CV_8UC1);
  cv::Mat u_backing(height / 2, width / 2 + 13, CV_8UC1);
  cv::Mat v_backing(height / 2, width / 2 + 19, CV_8UC1);
  const std::array<cv::Mat, 3> planes{
    y_backing.colRange(1, width + 1),
    u_backing.colRange(3, width / 2 + 3),
    v_backing.colRange(5, width / 2 + 5)};
  cv::RNG rng(1073741827u);
  rng.fill(y_backing, cv::RNG::UNIFORM, 0, 256);
  rng.fill(u_backing, cv::RNG::UNIFORM, 0, 256);
  rng.fill(v_backing, cv::RNG::UNIFORM, 0, 256);
  cv::Mat limited(height + height / 2, width, CV_8UC1);
  auto * destination = limited.data;
  // 以改动前的浮点范围换算及 OpenCV I420 转换作为独立参考。
  for (std::size_t index = 0; index < planes.size(); ++index) {
    const auto & plane = planes[index];
    for (int row = 0; row < plane.rows; ++row) {
      const auto * source = plane.ptr<unsigned char>(row);
      for (int column = 0; column < plane.cols; ++column) {
        const double value = source[column];
        *destination++ = cv::saturate_cast<unsigned char>(index == 0 ?
            16.0 + value * (219.0 / 255.0) : 128.0 + (value - 128) * (224.0 / 255.0));
      }
    }
  }
  cv::Mat expected;
  cv::cvtColor(limited, expected, cv::COLOR_YUV2BGR_I420);
  const auto actual = vision_camera::fullRangeI420ToBgr(planes[0], planes[1], planes[2]);
  return cv::norm(actual, expected, cv::NORM_INF) == 0;
}

bool automatic_caps_allow(CameraConfig config, const char * offered)
{
  const auto pipeline = vision_camera::gstreamerPipeline(config);
  const auto first = pipeline.find(" ! ") + 3;
  const auto last = pipeline.find(" ! ", first);
  auto * requested = gst_caps_from_string(pipeline.substr(first, last - first).c_str());
  auto * supported = gst_caps_from_string(offered);
  const bool compatible = requested && gst_caps_can_intersect(requested, supported);
  if (requested) {gst_caps_unref(requested);}
  gst_caps_unref(supported);
  return compatible;
}
}  // namespace

// Intercepts only ioctl references linked into this executable. The shared
// GStreamer libraries retain their normal system calls.
extern "C" int __wrap_ioctl(int fd, unsigned long request, ...)
{
  if (fd != fake_fd) {errno = EBADF; return -1;}
  va_list args;
  va_start(args, request);
  auto * control = va_arg(args, v4l2_control *);
  va_end(args);
  if (control->id != V4L2_CID_BRIGHTNESS) {errno = EINVAL; return -1;}
  if (request == VIDIOC_S_CTRL) {
    if (++writes == 1) {std::this_thread::sleep_for(std::chrono::milliseconds(2200));}
    brightness = control->value;
  } else if (request == VIDIOC_G_CTRL) {
    ++reads;
    control->value = drift ? brightness - 1 : brightness;
  } else {
    errno = EINVAL;
    return -1;
  }
  return 0;
}

int main(int argc, char ** argv)
{
  // 覆盖独立行跨度、NEON 向量尾部和参考图中 V 平面从半行开始的布局。
  for (const auto size : {cv::Size(2, 2), cv::Size(34, 6), cv::Size(642, 482)}) {
    if (!strided_color_matches_reference(size)) {
      std::cerr << "I420 conversion differs from the reference BGR pixels at " << size << '\n';
      return 1;
    }
  }
  gst_init(&argc, &argv);
  CameraConfig default_caps;
  default_caps.device = "/dev/v4l/by-path/pci-0000:00:14.0-video-index0";
  default_caps.fourcc = "MJPG";
  const auto pipeline = vision_camera::gstreamerPipeline(default_caps);
  if (pipeline.find("device=" + std::string(1, '"') + default_caps.device + '"') == std::string::npos) {
    return 1;
  }
  for (const auto * device : {"", "bad device", R"(bad\device)", R"(bad"device)"}) {
    auto invalid = default_caps;
    invalid.device = device;
    try {
      vision_camera::gstreamerPipeline(invalid);
      return 1;
    } catch (const std::invalid_argument &) {
    }
  }
  default_caps.width = 0;
  default_caps.height = 0;
  default_caps.fps = 0;
  if (!automatic_caps_allow(default_caps, "image/jpeg,width=1920,height=1080,framerate=120/1")) {
    std::cerr << "driver-default MJPG settings must accept advertised fixed caps\n";
    return 1;
  }
  default_caps.fourcc = "YUYV";
  default_caps.height = 480;
  if (!automatic_caps_allow(default_caps, "video/x-raw,width=640,height=480,framerate=30/1,format=YUY2") ||
    automatic_caps_allow(default_caps, "video/x-raw,width=640,height=720,framerate=30/1,format=YUY2"))
  {
    std::cerr << "raw capture must negotiate omitted properties while keeping a requested height\n";
    return 1;
  }
  default_caps.fps = 30;
  if (automatic_caps_allow(default_caps, "video/x-raw,width=640,height=480,framerate=60/1,format=YUY2")) {
    std::cerr << "raw capture must keep a requested frame rate\n";
    return 1;
  }
  if (!gst_element_register(nullptr, "gccontroltestdevice", GST_RANK_NONE, control_device_get_type())) {
    std::cerr << "cannot register the test control device\n";
    return 1;
  }
  const std::string graph = "gccontroltestdevice name=rescue_camera_source "
    "! video/x-raw,format=BGR,width=32,height=24,framerate=30/1 "
    "! appsink max-buffers=1 drop=true sync=false";
  const vision_camera::CameraControls controls{{{"brightness", V4L2_CID_BRIGHTNESS}, 175}};
  const std::atomic<bool> cancelled{false};
  vision_camera::GstreamerCapture capture;
  cv::Mat frame;
  std::chrono::steady_clock::time_point at;
  std::shared_ptr<void> nvmm;
  if (!capture.open(graph, cancelled, true, controls) || reads != 1 || writes != 1 ||
    !capture.read(frame, at, cancelled, nvmm) || frame.size() != cv::Size(32, 24))
  {
    std::cerr << "slow control setup consumed the first-frame budget: " << capture.lastError() << '\n';
    return 1;
  }
  drift = true;
  if (capture.open(graph, cancelled, true, controls) || capture.isOpen() || reads != 2 ||
    writes != 2 || capture.lastError().find("brightness") == std::string::npos)
  {
    std::cerr << "a mismatched control readback must discard the primed frame\n";
    return 1;
  }
  // No data is pushed. The independent first-frame wait must still expire.
  if (capture.open("appsrc is-live=true ! appsink sync=false", cancelled) || capture.isOpen() ||
    capture.lastError().find("no frame") == std::string::npos)
  {
    std::cerr << "unexpected no-frame result: " << capture.lastError() << '\n';
    return 1;
  }

  const std::string i420_graph = "videotestsrc is-live=true pattern=white "
    "! video/x-raw,format=I420,width=34,height=6,framerate=30/1 ! appsink sync=false";
  if (!capture.open(i420_graph, cancelled) || !capture.read(frame, at, cancelled, nvmm) ||
    frame.size() != cv::Size(34, 6) || frame.type() != CV_8UC3 || nvmm)
  {
    std::cerr << "system I420 must yield an owned BGR frame: " << capture.lastError() << '\n';
    return 1;
  }
  if (capture.open(i420_graph, cancelled, true) || capture.isOpen() ||
    capture.lastError().find("system-memory BGR") == std::string::npos)
  {
    std::cerr << "custom pipeline must reject system I420: " << capture.lastError() << '\n';
    return 1;
  }
  const std::string odd_i420 = "videotestsrc is-live=true "
    "! video/x-raw,format=I420,width=33,height=6,framerate=30/1 ! appsink sync=false";
  if (capture.open(odd_i420, cancelled) || capture.isOpen() ||
    capture.lastError().find("invalid dimensions") == std::string::npos)
  {
    std::cerr << "odd I420 dimensions must be rejected before conversion: " << capture.lastError() << '\n';
    return 1;
  }

  CameraConfig camera_config;
  camera_config.backend = "gstreamer";
  camera_config.width = 34;
  camera_config.height = 6;
  camera_config.pipeline = "videotestsrc is-live=true pattern=red "
    "! video/x-raw,format=BGR,width=34,height=6,framerate=30/1 ! appsink sync=false";
  UsbCamera camera(camera_config);
  if (!camera.open()) {
    std::cerr << "cannot open padded BGR pipeline: " << camera.lastError() << '\n';
    return 1;
  }
  const auto opened_at = std::chrono::steady_clock::now();
  CameraFrame primed;
  CameraFrame next;
  if (!camera.read(primed) || primed.at > opened_at || !camera.read(next) ||
    primed.image.size() != cv::Size(34, 6) || primed.image.type() != CV_8UC3 ||
    primed.image.at<cv::Vec3b>(5, 33) != cv::Vec3b(0, 0, 255) ||
    primed.image.data == next.image.data)
  {
    std::cerr << "camera must deliver its primed frame with BGR channel order and separate storage\n";
    return 1;
  }
  const std::string finite_graph = "videotestsrc is-live=true num-buffers=2 pattern=red "
    "! video/x-raw,format=BGR,width=34,height=6,framerate=30/1 ! appsink sync=false";
  if (!capture.open(finite_graph, cancelled, true)) {
    std::cerr << "cannot start the finite BGR pipeline: " << capture.lastError() << '\n';
    return 1;
  }
  // 第二帧与 EOS 到达后，已预取的首帧和 appsink 中的末帧都应交付。
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  for (int i = 0; i < 2; ++i) {
    if (!capture.read(frame, at, cancelled, nvmm) || frame.size() != cv::Size(34, 6) ||
      frame.at<cv::Vec3b>(5, 33) != cv::Vec3b(0, 0, 255))
    {
      std::cerr << "EOS discarded a valid finite BGR frame: " << capture.lastError() << '\n';
      return 1;
    }
  }
  if (capture.read(frame, at, cancelled, nvmm) ||
    capture.lastError().find("EOS") == std::string::npos)
  {
    std::cerr << "the drained finite pipeline must report EOS\n";
    return 1;
  }
  return 0;
}

// 检测节点的静态参数、相机配置和模型路径校验。
#include "node/detect_params.hpp"
#include "node/field_parameters.hpp"
#include <omni_interfaces/common/ros/ros.hpp>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>

namespace {
template<class NodeT>
int checkedInt(const NodeT & node, const char * name, int minimum, int maximum)
{
  const auto value = node.get_parameter(name).as_int();
  if (value < minimum || value > maximum) {
    throw rescue::ConfigurationError(std::string(name) + " must be in [" +
      std::to_string(minimum) + ", " + std::to_string(maximum) + "]");
  }
  return static_cast<int>(value);
}

template<class NodeT>
double checkedDouble(const NodeT & node, const char * name, double minimum, double maximum)
{
  const double value = node.get_parameter(name).as_double();
  if (!std::isfinite(value) || value < minimum || value > maximum) {
    throw rescue::ConfigurationError(std::string(name) + " must be finite and in [" +
      std::to_string(minimum) + ", " + std::to_string(maximum) + "]");
  }
  return value;
}

template<class NodeT>
std::string configuredPath(const NodeT & node, const char * name)
{
  const auto value = node.get_parameter(name).as_string();
  if (!value.empty() && !std::filesystem::path(value).is_absolute()) {
    throw rescue::ConfigurationError(std::string(name) + " must be resolved to an absolute path");
  }
  return value;
}
}  // namespace

namespace omni_perception {
void DetectParams::declareParameters(rclcpp_lifecycle::LifecycleNode & node)
{
  rescue::declareRequired<std::string>(node, "task");
  rescue::declareRequired<std::string>(node, "seg_model_path");
  rescue::declareRequired<std::string>(node, "seg_labels_path");
  rescue::declareRequired<int>(node, "dla_core");

  rescue::declareRequired<double>(node, "conf_threshold_seg");
  rescue::declareRequired<double>(node, "nms_threshold");
  rescue::declareRequired<int>(node, "max_detections");

  rescue::declareRequired<int>(node, "mask_scale");
  rescue::declareRequired<int>(node, "mask_label_offset");
  rescue::declareRequired<int>(node, "max_masks");
  rescue::declareRequired<bool>(node, "publish_masks");
  rescue::declareRequired<bool>(node, "publish_field_results");

  rescue::declareRequired<bool>(node, "publish_raw");
  rescue::declareRequired<bool>(node, "publish_processed");
  rescue::declareRequired<double>(node, "raw_max_fps");

  rescue::declareRequired<std::string>(node, "camera_device");
  rescue::declareRequired<int>(node, "camera_width");
  rescue::declareRequired<int>(node, "camera_height");
  rescue::declareRequired<int>(node, "camera_fps");
  rescue::declareRequired<int>(node, "camera_brightness");
  rescue::declareRequired<std::string>(node, "camera_fourcc");
  rescue::declareRequired<int>(node, "camera_buffer_size");
  rescue::declareRequired<std::string>(node, "camera_backend");
  rescue::declareRequired<std::string>(node, "camera_pipeline");

  rescue::declareRequired<bool>(node, "publish_timing");
  rescue::declareRequired<double>(node, "seg_max_fps");
  rescue::declareRequired<double>(node, "field_max_fps");
  rescue::declareRequired<std::string>(node, "active_task");
  rescue::declareRequired<bool>(node, "publish_status");
  rescue::declareRequired<std::string>(node, "frame_id");
  declareFieldParameters(node);
}

DetectorConfig DetectParams::loadDetectorConfig(const rclcpp_lifecycle::LifecycleNode & node) const
{
  DetectorConfig config;
  const auto task = node.get_parameter("task").as_string();
  if (!parseTask(task, config.task)) {
    throw rescue::ConfigurationError("task must be seg, field or both; got '" + task + "'");
  }
  config.seg_model = configuredPath(node, "seg_model_path");
  config.seg_labels = configuredPath(node, "seg_labels_path");
  if (config.task != DetectTask::Field) {
    std::error_code ec;
    if (config.seg_model.empty()) {
      throw rescue::ConfigurationError("seg_model_path is empty but task=" +
        std::string(toString(config.task)) + " needs a prebuilt .trt/.engine file");
    }
    if (!std::filesystem::is_regular_file(config.seg_model, ec)) {
      throw rescue::ConfigurationError("segmentation model not found: " + config.seg_model +
        " (seg_model_path='" + node.get_parameter("seg_model_path").as_string() + "').");
    }
    if (config.seg_labels.empty() || !std::filesystem::is_regular_file(config.seg_labels, ec)) {
      throw rescue::ConfigurationError(
        "seg_labels_path is required and must exist when task != field; got '" +
        config.seg_labels + "'");
    }
  }
  config.dla_core = checkedInt(node, "dla_core", -1, std::numeric_limits<int>::max());
  config.conf_seg = static_cast<float>(checkedDouble(node, "conf_threshold_seg", 0, 1));
  config.iou = static_cast<float>(checkedDouble(node, "nms_threshold", 0, 1));
  config.max_detections = checkedInt(node, "max_detections", 1, 10000);
  config.mask_scale = checkedInt(node, "mask_scale", 1, 64);
  config.mask_label_offset = checkedInt(node, "mask_label_offset", 1, 255);
  config.max_masks = checkedInt(node, "max_masks", 0, 10000);
  config.field = readFieldParameters(node);
  return config;
}

void DetectParams::loadParameters(rclcpp_lifecycle::LifecycleNode & node)
{
  publish_masks = node.get_parameter("publish_masks").as_bool();
  publish_field_results = node.get_parameter("publish_field_results").as_bool();
  publish_raw = node.get_parameter("publish_raw").as_bool();
  publish_processed = node.get_parameter("publish_processed").as_bool();
  raw_max_fps = checkedDouble(node, "raw_max_fps", 0, std::numeric_limits<double>::max());

  camera_config.device = node.get_parameter("camera_device").as_string();
  camera_config.width = checkedInt(node, "camera_width", 0, 16384);
  camera_config.height = checkedInt(node, "camera_height", 0, 16384);
  camera_config.fps = checkedInt(node, "camera_fps", 0, 1000);
  camera_config.brightness = checkedInt(node, "camera_brightness", -1, 255);
  camera_config.controls.clear();
  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & control : vision_camera::optional_controls) {
    const std::string name = std::string("camera_controls.") + control.name;
    if (overrides.count(name)) {
      if (!node.has_parameter(name)) {rescue::declareRequired<std::int64_t>(node, name.c_str());}
      const int value = checkedInt(node, name.c_str(),
        std::numeric_limits<int>::min(), std::numeric_limits<int>::max());
      camera_config.controls.push_back({control, value});
    }
  }
  camera_config.fourcc = node.get_parameter("camera_fourcc").as_string();
  camera_config.buffer_size = checkedInt(node, "camera_buffer_size", 0, 64);
  camera_config.backend = node.get_parameter("camera_backend").as_string();
  camera_config.pipeline = node.get_parameter("camera_pipeline").as_string();
  if (camera_config.backend != "v4l2" && camera_config.backend != "gstreamer" &&
    camera_config.backend != "file")
  {
    throw rescue::ConfigurationError("camera_backend must be v4l2, gstreamer or file; got '" +
      camera_config.backend + "'");
  }
  if (camera_config.backend == "gstreamer" && camera_config.pipeline.empty()) {
    try {
      vision_camera::gstreamerPipeline(camera_config);
    } catch (const std::invalid_argument & error) {
      throw rescue::ConfigurationError(error.what());
    }
  } else {
    if (camera_config.brightness >= 0) {
      RCLCPP_WARN(node.get_logger(), "camera_brightness only applies to the automatic GStreamer pipeline");
    }
    if (!camera_config.controls.empty()) {
      RCLCPP_WARN(node.get_logger(), "camera_controls only apply to the automatic GStreamer pipeline");
    }
  }
  const bool needs_fourcc = camera_config.backend == "v4l2" && !camera_config.fourcc.empty();
  if (needs_fourcc && (camera_config.fourcc.size() != 4 ||
    !std::all_of(camera_config.fourcc.begin(), camera_config.fourcc.end(),
      [](unsigned char character) {return character >= 0x20 && character <= 0x7e;})))
  {
    throw rescue::ConfigurationError("camera_fourcc must contain four printable ASCII bytes");
  }

  publish_timing = node.get_parameter("publish_timing").as_bool();
  seg_rate = node.get_parameter("seg_max_fps").as_double();
  field_rate = node.get_parameter("field_max_fps").as_double();
  if (!std::isfinite(seg_rate) || seg_rate < 0.0 ||
    !std::isfinite(field_rate) || field_rate < 0.0)
  {
    throw rescue::ConfigurationError("seg_max_fps and field_max_fps must be finite and >= 0");
  }

  publish_status = node.get_parameter("publish_status").as_bool();
  frame_id = node.get_parameter("frame_id").as_string();
  detector_config = loadDetectorConfig(node);
  const auto * replay_image = std::getenv("RESCUE_VALIDATION_NVMM_REPLAY");
  camera_config.validation_replay_nvmm =
    detector_config.task != DetectTask::Field && camera_config.backend == "file" &&
    camera_config.pipeline.empty() && replay_image && camera_config.device == replay_image;
  if (detector_config.task != DetectTask::Field &&
    !camera_config.validation_replay_nvmm &&
    !(camera_config.backend == "gstreamer" && camera_config.pipeline.empty()))
  {
    throw rescue::ConfigurationError(
      "segmentation reads NVMM from the automatic GStreamer pipeline (MJPEG I420 or raw BGRx); "
      "camera_backend must be gstreamer and camera_pipeline must be empty");
  }
}

}  // namespace omni_perception

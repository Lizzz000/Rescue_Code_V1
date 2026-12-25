#include "node/detect_node.hpp"

// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <utility>

#include <omni_interfaces/common/ros/ros.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "node/field_parameters.hpp"
#include "node/image_message.hpp"
#include "node/preview_overlay.hpp"
#include "node/ros_convert.hpp"
#include "node/seg_ros.hpp"
#include "runtime/detect_runtime.hpp"

namespace
{
constexpr double kPreviewFps = 30.0;

void logRuntime(
  DetectRuntime::Log event, const std::string & message,
  rclcpp_lifecycle::LifecycleNode & node)
{
  using Log = DetectRuntime::Log;
  switch (event) {
    case Log::Info:
      RCLCPP_INFO(node.get_logger(), "%s", message.c_str());
      break;
    case Log::Reopening:
      RCLCPP_WARN(node.get_logger(), "%s", message.c_str());
      break;
    case Log::OpenFailed:
    case Log::ReadFailed:
    case Log::InferenceFailed:
    case Log::ResultPublishFailed:
    case Log::RawPublishFailed:
      RCLCPP_ERROR(node.get_logger(), "%s", message.c_str());
      break;
  }
}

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

namespace omni_perception
{

// 视觉检测生命周期节点：管理相机采集、分割推理、安全区检测与结果发布。
DetectNode::DetectNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("detect_node", options)
{
}

DetectNode::~DetectNode()
{
  releaseResources();
}

DetectNode::CallbackReturn DetectNode::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    runtime_ = std::make_unique<DetectRuntime>(DetectRuntime::Ports{
      [this] {return now().nanoseconds();},
      [this] {return raw_pub_ && raw_pub_->is_activated() && raw_pub_->get_subscription_count() > 0;},
      [this] {
        return seg_mask_pub_ && seg_mask_pub_->is_activated() &&
               seg_mask_pub_->get_subscription_count() > 0;
      },
      [this] {
        return processed_pub_ && processed_pub_->is_activated() &&
               processed_pub_->get_subscription_count() > 0;
      },
      [this] {return previewReady();},
      [this](const DetectFrame & frame, const SegRun & run) {return publishSeg(frame, run);},
      [this](const DetectFrame & frame, const FieldResult & run) {return publishField(frame, run);},
      [this](const DetectFrame & frame) {publishRaw(frame);},
      [this](int mask, std::int64_t stamp_ns, std::uint64_t epoch) {
        publishTaskState(mask, stamp_ns, epoch);
      },
      [this](DetectRuntime::Log event, const std::string & message) {
        if (runtime_log_.allow(event)) {logRuntime(event, message, *this);}
      }});

    if (!parameters_declared_) {
      declareParameters();
      parameters_declared_ = true;
    }
    loadParameters();
    if (!rclcpp::ok(get_node_base_interface()->get_context())) {
      releaseResources();
      return CallbackReturn::FAILURE;
    }

    const auto detector_config = initializeDetector();
    if (!detector_config || !rclcpp::ok(get_node_base_interface()->get_context())) {
      releaseResources();
      return CallbackReturn::FAILURE;
    }
    runtime_->setCamera(camera_config_, raw_max_fps_);
    createRosOutputs();
    applyModeParameters();
    createStageService();

    RCLCPP_INFO(get_logger(), "detect_node configured: loaded=%s, active_task=%s, raw=%s, processed=%s",
                toString(detector_config->task),
                get_parameter("active_task").as_string().c_str(),
                raw_pub_ ? "on" : "off",
                processed_pub_ ? "on" : "off");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "detect_node configure failed: %s", error.what());
    releaseResources();
    return CallbackReturn::FAILURE;
  }
}

DetectNode::CallbackReturn DetectNode::on_activate(const rclcpp_lifecycle::State & state)
{
  auto ret = rclcpp_lifecycle::LifecycleNode::on_activate(state);
  if (ret != CallbackReturn::SUCCESS) {
    return ret;
  }
  try {
    runtime_->start(static_cast<bool>(raw_pub_));
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
        runtime_->rethrowIfFailed();
        if (rclcpp::ok(get_node_base_interface()->get_context()) && mode_pub_ &&
          mode_pub_->is_activated())
        {
          runtime_->refreshTask();
        }
        publishStatus();
      });
    runtime_->refreshTask();
    RCLCPP_INFO(get_logger(), "detect_node activated");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "detect_node activate failed: %s", error.what());
    // 基类已启用所有生命周期发布器，启动失败时须和工作线程一起回滚。
    status_timer_.reset();
    if (runtime_) {runtime_->stop();}
    rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
    return CallbackReturn::FAILURE;
  }
}

DetectNode::CallbackReturn DetectNode::on_deactivate(const rclcpp_lifecycle::State & state)
{
  status_timer_.reset();
  if (runtime_) {
    runtime_->stop();
  }
  RCLCPP_INFO(get_logger(), "detect_node deactivated");
  return rclcpp_lifecycle::LifecycleNode::on_deactivate(state);
}

DetectNode::CallbackReturn DetectNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  releaseResources();
  RCLCPP_INFO(get_logger(), "detect_node cleaned up");
  return CallbackReturn::SUCCESS;
}

DetectNode::CallbackReturn DetectNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  releaseResources();
  return CallbackReturn::SUCCESS;
}

void DetectNode::releaseResources()
{
  status_timer_.reset();
  mode_param_cb_.reset();
  if (runtime_) {
    runtime_->stop();
    runtime_.reset();
  }
  set_field_service_.reset();
  raw_pub_.reset();
  processed_pub_.reset();
  preview_pub_.reset();
  seg_det_pub_.reset();
  seg_mask_pub_.reset();
  seg_timing_pub_.reset();
  field_results_pub_.reset();
  field_timing_pub_.reset();
  status_pub_.reset();
  mode_pub_.reset();
}

void DetectNode::declareParameters()
{
  rescue::declareRequired<std::string>(*this, "task");
  rescue::declareRequired<std::string>(*this, "seg_model_path");
  rescue::declareRequired<std::string>(*this, "seg_labels_path");
  rescue::declareRequired<int>(*this, "dla_core");

  rescue::declareRequired<double>(*this, "conf_threshold_seg");
  rescue::declareRequired<double>(*this, "nms_threshold");
  rescue::declareRequired<int>(*this, "max_detections");

  rescue::declareRequired<int>(*this, "mask_scale");
  rescue::declareRequired<int>(*this, "mask_label_offset");
  rescue::declareRequired<int>(*this, "max_masks");
  rescue::declareRequired<bool>(*this, "publish_masks");
  rescue::declareRequired<bool>(*this, "publish_field_results");

  rescue::declareRequired<bool>(*this, "publish_raw");
  rescue::declareRequired<bool>(*this, "publish_processed");
  rescue::declareRequired<double>(*this, "raw_max_fps");

  rescue::declareRequired<std::string>(*this, "camera_device");
  rescue::declareRequired<int>(*this, "camera_width");
  rescue::declareRequired<int>(*this, "camera_height");
  rescue::declareRequired<int>(*this, "camera_fps");
  rescue::declareRequired<int>(*this, "camera_brightness");
  rescue::declareRequired<std::string>(*this, "camera_fourcc");
  rescue::declareRequired<int>(*this, "camera_buffer_size");
  rescue::declareRequired<std::string>(*this, "camera_backend");
  rescue::declareRequired<std::string>(*this, "camera_pipeline");

  rescue::declareRequired<bool>(*this, "publish_timing");
  rescue::declareRequired<double>(*this, "seg_max_fps");
  rescue::declareRequired<double>(*this, "field_max_fps");
  rescue::declareRequired<std::string>(*this, "active_task");
  rescue::declareRequired<bool>(*this, "publish_status");
  rescue::declareRequired<std::string>(*this, "frame_id");
  declareFieldParameters(*this);
}

DetectorConfig DetectNode::loadDetectorConfig() const
{
  DetectorConfig config;
  const auto task = get_parameter("task").as_string();
  if (!parseTask(task, config.task)) {
    throw rescue::ConfigurationError("task must be seg, field or both; got '" + task + "'");
  }
  config.seg_model = configuredPath(*this, "seg_model_path");
  config.seg_labels = configuredPath(*this, "seg_labels_path");
  if (config.task != DetectTask::Field) {
    std::error_code ec;
    if (config.seg_model.empty()) {
      throw rescue::ConfigurationError("seg_model_path is empty but task=" +
        std::string(toString(config.task)) + " needs a prebuilt .trt/.engine file");
    }
    if (!std::filesystem::is_regular_file(config.seg_model, ec)) {
      throw rescue::ConfigurationError("segmentation model not found: " + config.seg_model +
        " (seg_model_path='" + get_parameter("seg_model_path").as_string() + "').");
    }
    if (config.seg_labels.empty() || !std::filesystem::is_regular_file(config.seg_labels, ec)) {
      throw rescue::ConfigurationError(
        "seg_labels_path is required and must exist when task != field; got '" +
        config.seg_labels + "'");
    }
  }
  config.dla_core = checkedInt(*this, "dla_core", -1, std::numeric_limits<int>::max());
  config.conf_seg = static_cast<float>(checkedDouble(*this, "conf_threshold_seg", 0, 1));
  config.iou = static_cast<float>(checkedDouble(*this, "nms_threshold", 0, 1));
  config.max_detections = checkedInt(*this, "max_detections", 1, 10000);
  config.mask_scale = checkedInt(*this, "mask_scale", 1, 64);
  config.mask_label_offset = checkedInt(*this, "mask_label_offset", 1, 255);
  config.max_masks = checkedInt(*this, "max_masks", 0, 10000);
  config.field = readFieldParameters(*this);
  return config;
}

void DetectNode::loadParameters()
{
  publish_masks_ = get_parameter("publish_masks").as_bool();
  publish_field_results_ = get_parameter("publish_field_results").as_bool();
  publish_raw_ = get_parameter("publish_raw").as_bool();
  publish_processed_ = get_parameter("publish_processed").as_bool();
  raw_max_fps_ = checkedDouble(*this, "raw_max_fps", 0, std::numeric_limits<double>::max());

  camera_config_.device = get_parameter("camera_device").as_string();
  camera_config_.width = checkedInt(*this, "camera_width", 0, 16384);
  camera_config_.height = checkedInt(*this, "camera_height", 0, 16384);
  camera_config_.fps = checkedInt(*this, "camera_fps", 0, 1000);
  camera_config_.brightness = checkedInt(*this, "camera_brightness", -1, 255);
  camera_config_.controls.clear();
  const auto & overrides = get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & control : vision_camera::optional_controls) {
    const std::string name = std::string("camera_controls.") + control.name;
    if (overrides.count(name)) {
      rescue::declareRequired<std::int64_t>(*this, name.c_str());
      const int value = checkedInt(*this, name.c_str(),
        std::numeric_limits<int>::min(), std::numeric_limits<int>::max());
      camera_config_.controls.push_back({control, value});
    }
  }
  camera_config_.fourcc = get_parameter("camera_fourcc").as_string();
  camera_config_.buffer_size = checkedInt(*this, "camera_buffer_size", 0, 64);
  camera_config_.backend = get_parameter("camera_backend").as_string();
  camera_config_.pipeline = get_parameter("camera_pipeline").as_string();
  if (camera_config_.backend != "v4l2" && camera_config_.backend != "gstreamer" &&
    camera_config_.backend != "file")
  {
    throw rescue::ConfigurationError("camera_backend must be v4l2, gstreamer or file; got '" +
      camera_config_.backend + "'");
  }
  if (camera_config_.brightness >= 0 &&
    (camera_config_.backend != "gstreamer" || !camera_config_.pipeline.empty()))
  {
    RCLCPP_WARN(get_logger(), "camera_brightness only applies to the automatic GStreamer pipeline");
  }
  if (camera_config_.backend == "gstreamer" && camera_config_.pipeline.empty() &&
    camera_config_.fourcc.empty())
  {
    throw rescue::ConfigurationError("camera_fourcc automatic GStreamer format must be nonempty");
  }
  const bool needs_fourcc = camera_config_.backend == "v4l2" && !camera_config_.fourcc.empty();
  if (needs_fourcc && (camera_config_.fourcc.size() != 4 ||
    !std::all_of(camera_config_.fourcc.begin(), camera_config_.fourcc.end(),
      [](unsigned char character) {return character >= 0x20 && character <= 0x7e;})))
  {
    throw rescue::ConfigurationError("camera_fourcc must contain four printable ASCII bytes");
  }

  publish_timing_ = get_parameter("publish_timing").as_bool();
  const double seg_rate = get_parameter("seg_max_fps").as_double();
  const double field_rate = get_parameter("field_max_fps").as_double();
  if (!std::isfinite(seg_rate) || seg_rate < 0.0 ||
    !std::isfinite(field_rate) || field_rate < 0.0)
  {
    throw rescue::ConfigurationError("seg_max_fps and field_max_fps must be finite and >= 0");
  }
  runtime_->setRates(seg_rate, field_rate);

  mode_param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      return onParameters(parameters);
    });
  publish_status_ = get_parameter("publish_status").as_bool();
  frame_id_ = get_parameter("frame_id").as_string();
}

std::optional<DetectorConfig> DetectNode::initializeDetector()
{
  DetectorConfig detector_config = loadDetectorConfig();
  const auto * replay_image = std::getenv("RESCUE_VALIDATION_NVMM_REPLAY");
  camera_config_.validation_replay_nvmm =
    detector_config.task != DetectTask::Field && camera_config_.backend == "file" &&
    camera_config_.pipeline.empty() && replay_image && camera_config_.device == replay_image;
  if (detector_config.task != DetectTask::Field &&
    !camera_config_.validation_replay_nvmm &&
    !(camera_config_.backend == "gstreamer" && camera_config_.pipeline.empty()))
  {
    throw rescue::ConfigurationError(
      "segmentation reads NVMM from the automatic GStreamer pipeline (MJPEG I420 or raw BGRx); "
      "camera_backend must be gstreamer and camera_pipeline must be empty");
  }
  const auto context = get_node_base_interface()->get_context();
  detector_config.cancel_requested = [context] {return !rclcpp::ok(context);};

  std::string error;
  std::vector<std::string> notes;
  bool cancelled = false;
  auto detector = Detector::create(detector_config, error, notes, &cancelled);
  if (cancelled) {
    RCLCPP_INFO(get_logger(), "detector initialization cancelled before camera workers started");
    return std::nullopt;
  }
  if (!detector) {
    RCLCPP_ERROR(get_logger(), "%s", error.c_str());
    throw std::runtime_error("detect_node: requested detection backend failed to initialize");
  }
  runtime_->setDetector(std::move(detector));
  for (const auto & note : notes) {
    RCLCPP_INFO(get_logger(), "%s", note.c_str());
  }
  return detector_config;
}

void DetectNode::createRosOutputs()
{
  if (runtime_->hasSeg()) {
    seg_det_pub_ = create_publisher<vision_msgs::msg::Detection2DArray>(
      "~/seg/detections", rescue::qos::sensorDataQos(1));
    if (publish_masks_) {
      seg_mask_pub_ = create_publisher<sensor_msgs::msg::Image>(
        "~/seg/masks", rescue::qos::sensorDataQos(1));
    }
    if (publish_timing_) {
      seg_timing_pub_ = create_publisher<omni_interfaces::msg::InferenceTiming>(
        "~/seg/timing", rclcpp::SensorDataQoS());
    }
  }
  if (runtime_->hasField()) {
    if (publish_field_results_) {
      field_results_pub_ = create_publisher<omni_interfaces::msg::FieldObservation>(
        "~/field/results", rescue::qos::sensorDataQos(1));
    }
    if (publish_timing_) {
      field_timing_pub_ = create_publisher<omni_interfaces::msg::InferenceTiming>(
        "~/field/timing", rclcpp::SensorDataQoS());
    }
  }

  if (publish_raw_) {
    raw_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "~/image_raw", rescue::qos::sensorDataQos(1));
  }
  if (publish_processed_) {
    processed_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "~/image_processed", rescue::qos::sensorDataQos(1));
  }
  preview_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
    "~/preview", rescue::qos::sensorDataQos(1));

  if (publish_status_) {
    status_pub_ = create_publisher<omni_interfaces::msg::DetectorStatus>(
      "~/status", rclcpp::SensorDataQoS());
  }

  mode_pub_ = create_publisher<omni_interfaces::msg::VisionTaskState>(
    "~/active_task", rescue::qos::transientLocalQos(1), rescue::qos::noIntraProcessPubOptions());
}

void DetectNode::createStageService()
{
  set_field_service_ = create_service<std_srvs::srv::SetBool>(
    "~/set_field",
    [this](
      const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
      std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
      const std::string task = request->data ? "field" : "seg";
      const auto result = set_parameters_atomically({rclcpp::Parameter("active_task", task)});
      response->success = result.successful;
      response->message = result.successful ? "active_task=" + task : result.reason;
    });
}

rcl_interfaces::msg::SetParametersResult DetectNode::onParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  const rclcpp::Parameter * requested_task = nullptr;
  auto [seg_rate, field_rate] = runtime_->rates();

  for (const auto & parameter : parameters) {
    const std::string & name = parameter.get_name();
    if (name == "active_task") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        result.reason = "active_task must be a string";
        return result;
      }
      requested_task = &parameter;
      continue;
    }
    if (name != "seg_max_fps" && name != "field_max_fps") {
      result.reason = name + " is startup-only; restart the node to change it";
      return result;
    }
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      result.reason = name + " must be a double";
      return result;
    }
    const double value = parameter.as_double();
    if (!std::isfinite(value) || value < 0.0) {
      result.reason = name + " must be finite and >= 0 (0 means no limit)";
      return result;
    }
    if (name == "seg_max_fps") {
      seg_rate = value;
    } else {
      field_rate = value;
    }
  }

  if (requested_task && !applyActiveTask(requested_task->as_string(), result.reason)) {
    return result;
  }
  runtime_->setRates(seg_rate, field_rate);
  result.successful = true;
  return result;
}

bool DetectNode::applyActiveTask(const std::string & value, std::string & reason)
{
  int mask = 0;
  if (value == "seg") {
    mask = 1;
  } else if (value == "field") {
    mask = 2;
  } else {
    reason = "active_task must be seg or field; got '" + value + "'";
    return false;
  }
  if (!runtime_->supportsTask(mask)) {
    reason = "active_task requests an engine that is not loaded";
    return false;
  }
  runtime_->setTask(mask);
  return true;
}

void DetectNode::applyModeParameters()
{
  const std::string requested = get_parameter("active_task").as_string();
  std::string reason;
  if (!applyActiveTask(requested, reason)) {
    throw rescue::ConfigurationError(reason);
  }
}

void DetectNode::publishTaskState(int mask, std::int64_t stamp_ns, std::uint64_t epoch)
{
  if (!mode_pub_ || !mode_pub_->is_activated() || stamp_ns <= 0 ||
    stamp_ns > now().nanoseconds())
  {
    return;
  }
  omni_interfaces::msg::VisionTaskState message;
  message.header.stamp = rclcpp::Time(stamp_ns);
  message.task = mask == 1 ? "seg" : "field";
  message.epoch = epoch;
  mode_pub_->publish(message);
}

std::unique_ptr<sensor_msgs::msg::Image> DetectNode::prepareProcessed(
  const DetectFrame & frame, const std_msgs::msg::Header & header)
{
  // 新订阅可能出现在本帧采集之后，等下一张已生成 BGR 的帧再发图。
  if (frame.image.empty() || !processed_pub_ || !processed_pub_->is_activated() ||
    processed_pub_->get_subscription_count() == 0)
  {
    return nullptr;
  }
  return vision_ros::makeBgrImageMessage(frame.image, header);
}

bool DetectNode::previewReady()
{
  if (!preview_pub_ || !preview_pub_->is_activated() ||
    preview_pub_->get_subscription_count() == 0)
  {
    preview_limiter_.reset();
    return false;
  }
  return preview_limiter_.allow(std::chrono::steady_clock::now(), kPreviewFps);
}

template<class Overlay>
void DetectNode::publishPreview(
  const DetectFrame & frame, const std_msgs::msg::Header & header,
  int task, const Overlay & overlay)
{
  auto message = std::make_unique<sensor_msgs::msg::CompressedImage>();
  try {
    message->data = vision_ros::encodePreview(frame.image, overlay);
  } catch (const cv::Exception & error) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "预览编码失败：%s", error.what());
    return;
  }
  if (message->data.empty()) {return;}
  message->header = header;
  message->format = "jpeg";
  runtime_->publishCurrent(frame, task, [&] {
    if (preview_pub_ && preview_pub_->is_activated()) {
      preview_pub_->publish(std::move(message));
    }
  });
}

bool DetectNode::publishSeg(const DetectFrame & frame, const SegRun & run)
{
  const auto t0 = std::chrono::steady_clock::now();
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(frame.stamp_ns);
  header.frame_id = frame_id_;

  auto processed = prepareProcessed(frame, header);
  std::unique_ptr<vision_msgs::msg::Detection2DArray> detections;
  if (seg_det_pub_ && seg_det_pub_->is_activated() &&
    seg_det_pub_->get_subscription_count() > 0)
  {
    detections = std::make_unique<vision_msgs::msg::Detection2DArray>(
      toDetection2DArray(run.detections, header));
  }
  std::unique_ptr<sensor_msgs::msg::Image> mask;
  if (seg_mask_pub_ && seg_mask_pub_->is_activated() &&
    seg_mask_pub_->get_subscription_count() > 0 && !run.label_mask.empty())
  {
    mask = std::make_unique<sensor_msgs::msg::Image>(toLabelMaskImage(run.label_mask, header));
  }

  const bool published = runtime_->publishCurrent(frame, 1, [&] {
    if (processed) {processed_pub_->publish(std::move(processed));}
    if (detections) {seg_det_pub_->publish(std::move(detections));}
    if (mask) {seg_mask_pub_->publish(std::move(mask));}
    const double publish_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();

    if (seg_timing_pub_ && seg_timing_pub_->is_activated() &&
      seg_timing_pub_->get_subscription_count() > 0)
    {
      omni_interfaces::msg::InferenceTiming timing;
      timing.header = header;
      timing.gpu_ms = run.gpu_ms;
      timing.post_ms = run.post_ms;
      timing.inference_ms = run.inference_ms;
      timing.publish_ms = publish_ms;
      timing.total_ms = run.inference_ms + publish_ms;
      timing.instances = run.detections.size();
      seg_timing_pub_->publish(timing);
    }
  });
  if (published && frame.preview) {publishPreview(frame, header, 1, run.detections);}
  return published;
}

bool DetectNode::publishField(const DetectFrame & frame, const FieldResult & run)
{
  const auto t0 = std::chrono::steady_clock::now();
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(frame.stamp_ns);
  header.frame_id = frame_id_;

  auto processed = prepareProcessed(frame, header);
  const bool want_results = field_results_pub_ && field_results_pub_->is_activated() &&
    field_results_pub_->get_subscription_count() > 0;
  const bool want_preview = frame.preview;
  std::unique_ptr<omni_interfaces::msg::FieldObservation> observation;
  if (want_results || want_preview) {
    observation = std::make_unique<omni_interfaces::msg::FieldObservation>(
      toFieldObservation(run, runtime_->fieldConfig(), frame.image.size(), header));
  }
  const bool published = runtime_->publishCurrent(frame, 2, [&] {
    if (processed) {processed_pub_->publish(std::move(processed));}
    if (want_results && observation) {
      if (want_preview) {
        field_results_pub_->publish(*observation);
      } else {
        field_results_pub_->publish(std::move(observation));
      }
    }
    const double publish_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();
    if (field_timing_pub_ && field_timing_pub_->is_activated() &&
      field_timing_pub_->get_subscription_count() > 0)
    {
      omni_interfaces::msg::InferenceTiming timing;
      timing.header = header;
      timing.gpu_ms = run.ms_color;
      timing.post_ms = run.ms_warp + run.ms_split;
      timing.inference_ms = run.ms_total;
      timing.publish_ms = publish_ms;
      timing.total_ms = run.ms_total + publish_ms;
      timing.instances = run.ok && run.committed ? 1 : 0;
      field_timing_pub_->publish(timing);
    }
  });
  if (published && want_preview && observation) {
    publishPreview(frame, header, 2, *observation);
  }
  return published;
}

void DetectNode::publishRaw(const DetectFrame & frame)
{
  if (!raw_pub_ || !raw_pub_->is_activated()) {return;}
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(frame.stamp_ns);
  header.frame_id = frame_id_;
  auto message = vision_ros::makeBgrImageMessage(frame.image, header);
  runtime_->publishCurrent(frame, 0, [&] {
    raw_pub_->publish(std::move(message));
  });
}

void DetectNode::publishStatus()
{
  if (!rclcpp::ok(get_node_base_interface()->get_context()) ||
    !status_pub_ || !status_pub_->is_activated())
  {
    return;
  }

  const auto sample = runtime_->sampleStatus();
  omni_interfaces::msg::DetectorStatus status;
  status.header.stamp = now();
  status.header.frame_id = frame_id_;
  status.capture_fps = sample.capture_fps;
  status.seg_fps = sample.seg_fps;
  status.field_fps = sample.field_fps;
  status.seg_inference_ms = sample.seg_inference_ms;
  status.field_inference_ms = sample.field_inference_ms;
  status.raw_fps = sample.raw_fps;
  status.raw_subscribers = raw_pub_ ? raw_pub_->get_subscription_count() : 0;
  status.inference_replaced = sample.inference_replaced;
  status.raw_replaced = sample.raw_replaced;
  status.camera_reopens = sample.camera_reopens;
  status.seg_gpu_ms = sample.seg_gpu_ms;
  status.seg_post_ms = sample.seg_post_ms;
  status.field_gpu_ms = sample.field_gpu_ms;
  status.field_post_ms = sample.field_post_ms;
  status.seg_skipped = sample.seg_skipped;
  status.field_skipped = sample.field_skipped;
  status.seg_active = sample.seg_active;
  status.field_active = sample.field_active;
  status.serial_inference = true;
  status_pub_->publish(status);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                       "capture %.1f fps | seg %.1f fps %.1f ms (gpu %.1f post %.1f) | "
                       "field %.1f fps %.1f ms (gpu %.1f post %.1f) | "
                       "raw %.1f fps to %lu | replaced %lu/%lu | result replaced %lu",
                       sample.capture_fps, sample.seg_fps, sample.seg_inference_ms,
                       sample.seg_gpu_ms, sample.seg_post_ms,
                       sample.field_fps, sample.field_inference_ms, sample.field_gpu_ms,
                       sample.field_post_ms, sample.raw_fps,
                       static_cast<unsigned long>(
                         raw_pub_ ? raw_pub_->get_subscription_count() : 0),
                       static_cast<unsigned long>(sample.inference_replaced),
                       static_cast<unsigned long>(sample.raw_replaced),
                       static_cast<unsigned long>(sample.result_replaced));
}

}  // namespace omni_perception

RCLCPP_COMPONENTS_REGISTER_NODE(omni_perception::DetectNode)

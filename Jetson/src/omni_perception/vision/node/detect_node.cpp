#include "node/detect_node.hpp"

// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <stdexcept>
#include <chrono>
#include <utility>

#include <omni_interfaces/common/ros/ros.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "runtime/detect_runtime.hpp"

namespace
{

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
    if (!params_.parameters_declared) {
      params_.declareParameters(*this);
      params_.parameters_declared = true;
    }
    params_.loadParameters(*this);
    runtime_ = std::make_unique<DetectRuntime>(DetectRuntime::Ports{
      [this] {return now().nanoseconds();},
      [this] {
        return rescue::qos::hasSubscribers(raw_pub_) || rescue::qos::hasSubscribers(calibration_pub_);
      },
      [this] {
        return rescue::qos::hasSubscribers(seg_mask_pub_);
      },
      [this] {
        return rescue::qos::hasSubscribers(processed_pub_);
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

    runtime_->setRates(params_.seg_rate, params_.field_rate);
    if (!rclcpp::ok(get_node_base_interface()->get_context())) {
      releaseResources();
      return CallbackReturn::FAILURE;
    }

    const auto detector_config = initializeDetector();
    if (!detector_config || !rclcpp::ok(get_node_base_interface()->get_context())) {
      releaseResources();
      return CallbackReturn::FAILURE;
    }
    runtime_->setCamera(params_.camera_config, params_.raw_max_fps);
    createRosOutputs();
    applyModeParameters();
    createStageService();
    mode_param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        return onParameters(parameters);
      });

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
    failure_handled_ = false;
    runtime_->renewTask();
    runtime_->start(static_cast<bool>(raw_pub_));
    publishStatus();
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
        if (runtime_->hasFailed()) {
          if (!failure_handled_) {
            runtime_->stop();
            RCLCPP_FATAL(get_logger(), "detect_node worker stopped: %s",
              runtime_->failureMessage().c_str());
            failure_handled_ = true;
          }
          publishStatus();
          return;
        }
        if (rclcpp::ok(get_node_base_interface()->get_context()) && mode_pub_ &&
          mode_pub_->is_activated())
        {
          runtime_->refreshTask();
        }
        publishStatus();
      });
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
    runtime_->renewTask();
    publishStatus();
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
  status_timer_.reset();
  if (runtime_) {
    runtime_->stop();
    publishStatus();
  }
  releaseResources();
  return CallbackReturn::SUCCESS;
}

void DetectNode::releaseResources()
{
  failure_handled_ = false;
  set_field_service_.reset();
  status_timer_.reset();
  mode_param_cb_.reset();
  if (runtime_) {
    runtime_->stop();
    runtime_.reset();
  }
  raw_pub_.reset();
  calibration_pub_.reset();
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

std::optional<DetectorConfig> DetectNode::initializeDetector()
{
  auto & detector_config = params_.detector_config;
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
    if (params_.publish_masks) {
      seg_mask_pub_ = create_publisher<sensor_msgs::msg::Image>(
        "~/seg/masks", rescue::qos::sensorDataQos(1));
    }
    if (params_.publish_timing) {
      seg_timing_pub_ = create_publisher<omni_interfaces::msg::InferenceTiming>(
        "~/seg/timing", rclcpp::SensorDataQoS());
    }
  }
  if (runtime_->hasField()) {
    if (params_.publish_field_results) {
      field_results_pub_ = create_publisher<omni_interfaces::msg::FieldObservation>(
        "~/field/results", rescue::qos::sensorDataQos(1));
    }
    if (params_.publish_timing) {
      field_timing_pub_ = create_publisher<omni_interfaces::msg::InferenceTiming>(
        "~/field/timing", rclcpp::SensorDataQoS());
    }
  }

  if (params_.publish_raw) {
    raw_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "~/image_raw", rescue::qos::sensorDataQos(1));
    calibration_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "~/calibration_gray", rescue::qos::sensorDataQos(1));
  }
  if (params_.publish_processed) {
    processed_pub_ = create_publisher<sensor_msgs::msg::Image>(
      "~/image_processed", rescue::qos::sensorDataQos(1));
  }
  preview_pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(
    "~/preview", rescue::qos::sensorDataQos(1));

  if (params_.publish_status) {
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

}  // namespace omni_perception

RCLCPP_COMPONENTS_REGISTER_NODE(omni_perception::DetectNode)

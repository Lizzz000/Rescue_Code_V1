#include "node/detect_node.hpp"

// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <utility>

#include <omni_interfaces/common/ros/ros.hpp>

#include "node/image_message.hpp"
#include "node/preview_overlay.hpp"
#include "node/field_ros_convert.hpp"
#include "node/seg_ros_convert.hpp"
#include "runtime/detect_runtime.hpp"

namespace omni_perception {
namespace {
constexpr double kPreviewFps = 30.0;
}

void DetectNode::publishTaskState(int mask, std::int64_t stamp_ns, std::uint64_t epoch)
{
  if (!rclcpp::ok(get_node_base_interface()->get_context()) ||
    !mode_pub_ || !mode_pub_->is_activated() || stamp_ns <= 0 ||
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
  if (frame.image.empty() || !rescue::qos::hasSubscribers(processed_pub_))
  {
    return nullptr;
  }
  return vision_ros::makeBgrImageMessage(frame.image, header);
}

bool DetectNode::previewReady()
{
  if (!rescue::qos::hasSubscribers(preview_pub_))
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
  if (!rclcpp::ok(get_node_base_interface()->get_context())) {return false;}
  const auto t0 = std::chrono::steady_clock::now();
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(frame.stamp_ns);
  header.frame_id = params_.frame_id;

  auto processed = prepareProcessed(frame, header);
  std::unique_ptr<vision_msgs::msg::Detection2DArray> detections;
  if (rescue::qos::hasSubscribers(seg_det_pub_))
  {
    detections = std::make_unique<vision_msgs::msg::Detection2DArray>(
      toDetection2DArray(run.detections, header));
  }
  std::unique_ptr<sensor_msgs::msg::Image> mask;
  if (rescue::qos::hasSubscribers(seg_mask_pub_) && !run.label_mask.empty())
  {
    mask = std::make_unique<sensor_msgs::msg::Image>(toLabelMaskImage(run.label_mask, header));
  }

  const bool published = runtime_->publishCurrent(frame, 1, [&] {
    if (processed) {processed_pub_->publish(std::move(processed));}
    if (detections) {seg_det_pub_->publish(std::move(detections));}
    if (mask) {seg_mask_pub_->publish(std::move(mask));}
    const double publish_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();

    if (rescue::qos::hasSubscribers(seg_timing_pub_))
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
  if (!rclcpp::ok(get_node_base_interface()->get_context())) {return false;}
  const auto t0 = std::chrono::steady_clock::now();
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(frame.stamp_ns);
  header.frame_id = params_.frame_id;

  auto processed = prepareProcessed(frame, header);
  const bool want_results = rescue::qos::hasSubscribers(field_results_pub_);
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
    if (rescue::qos::hasSubscribers(field_timing_pub_))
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
  if (!rclcpp::ok(get_node_base_interface()->get_context())) {return;}
  const bool raw = rescue::qos::hasSubscribers(raw_pub_);
  const bool calibration = rescue::qos::hasSubscribers(calibration_pub_);
  if (!raw && !calibration) {return;}
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(frame.stamp_ns);
  header.frame_id = params_.frame_id;
  auto gray = calibration ? vision_ros::makeCalibrationImage(frame.image, header) : nullptr;
  auto message = raw ? vision_ros::makeBgrImageMessage(frame.image, header) : nullptr;
  runtime_->publishCurrent(frame, 0, [&] {
    if (gray) {calibration_pub_->publish(std::move(gray));}
    if (message) {raw_pub_->publish(std::move(message));}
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
  status.header.frame_id = params_.frame_id;
  status.capture_fps = sample.capture_fps;
  status.seg_fps = sample.seg_fps;
  status.field_fps = sample.field_fps;
  status.seg_inference_ms = sample.seg_inference_ms;
  status.field_inference_ms = sample.field_inference_ms;
  status.raw_fps = sample.raw_fps;
  status.raw_subscribers = rescue::qos::subscriberCount(raw_pub_) +
    rescue::qos::subscriberCount(calibration_pub_);
  status.inference_replaced = sample.inference_replaced;
  status.raw_replaced = sample.raw_replaced;
  status.camera_reopens = sample.camera_reopens;
  status.seg_gpu_ms = sample.seg_gpu_ms;
  status.seg_post_ms = sample.seg_post_ms;
  status.field_gpu_ms = sample.field_gpu_ms;
  status.field_post_ms = sample.field_post_ms;
  status.seg_skipped = sample.seg_skipped;
  status.field_skipped = sample.field_skipped;
  status.failure_message = runtime_->failureMessage();
  const bool running = runtime_->isRunning() && !runtime_->hasFailed();
  status.seg_active = running && sample.seg_active;
  status.field_active = running && sample.field_active;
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
                       static_cast<unsigned long>(status.raw_subscribers),
                       static_cast<unsigned long>(sample.inference_replaced),
                       static_cast<unsigned long>(sample.raw_replaced),
                       static_cast<unsigned long>(sample.result_replaced));
}

}  // namespace omni_perception

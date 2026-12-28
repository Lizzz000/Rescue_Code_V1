// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0

#include "runtime/detect_runtime.hpp"
#include "yolo/backend_error.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <utility>
#include <vector>

namespace
{
constexpr int kMaxReadFailures = 30;
}

DetectRuntime::DetectRuntime(Ports ports)
: ports_(std::move(ports))
{
}

DetectRuntime::~DetectRuntime()
{
  stop();
}

void DetectRuntime::setCamera(const CameraConfig & config, double raw_max_fps)
{
  camera_ = std::make_unique<UsbCamera>(config);
  raw_max_fps_ = raw_max_fps;
}

void DetectRuntime::setDetector(std::unique_ptr<Detector> detector)
{
  detector_ = std::move(detector);
}

void DetectRuntime::setRates(double seg, double field)
{
  seg_max_fps_.store(seg);
  field_max_fps_.store(field);
}

std::pair<double, double> DetectRuntime::rates() const
{
  return {seg_max_fps_.load(), field_max_fps_.load()};
}

bool DetectRuntime::hasSeg() const
{
  return detector_ && detector_->hasSeg();
}

bool DetectRuntime::hasField() const
{
  return detector_ && detector_->hasField();
}

bool DetectRuntime::segActive() const
{
  return (stage_.active() & 1) != 0 && hasSeg();
}

bool DetectRuntime::fieldActive() const
{
  return (stage_.active() & 2) != 0 && hasField();
}

bool DetectRuntime::supportsTask(int mask) const
{
  return !detector_ || (((mask & 1) == 0 || hasSeg()) && ((mask & 2) == 0 || hasField()));
}

const FieldConfig & DetectRuntime::fieldConfig() const
{
  return detector_->config().field;
}

void DetectRuntime::setTask(int mask)
{
  stage_.transition(mask, [this] {return ports_.source_now();}, [this] {
      clearPendingFrames();
    }, [this, mask](std::int64_t stamp_ns, std::uint64_t epoch) {
      ports_.publish_task(mask, stamp_ns, epoch);
    });
}

void DetectRuntime::refreshTask()
{
  stage_.refresh([this] {return ports_.source_now();}, [this] {
      clearPendingFrames();
    }, [this](int mask, std::int64_t stamp_ns, std::uint64_t epoch) {
      ports_.publish_task(mask, stamp_ns, epoch);
    });
}

void DetectRuntime::renewTask()
{
  invalidate(nullptr, false);
}

std::uint64_t DetectRuntime::invalidate(const DetectFrame * failed, bool camera_changed)
{
  return stage_.renew(camera_changed, [this, failed] {
      return !failed || (workers_.isRunning() &&
        stage_.current(failed->generation, failed->camera_session));
    }, [this] {return ports_.source_now();}, [this] {clearPendingFrames();},
    [this](int mask, std::int64_t stamp_ns, std::uint64_t epoch) {
      ports_.publish_task(mask, stamp_ns, epoch);
    });
}

bool DetectRuntime::frameIsCurrent(const DetectFrame & frame, int task_bit) const
{
  if (!workers_.isRunning() || !stage_.current(frame.generation, frame.camera_session)) {
    return false;
  }
  if (task_bit == 1) {return segActive();}
  if (task_bit == 2) {return fieldActive();}
  return frame.stamp_ns >= stage_.cutoff();
}

DetectRuntime::Status DetectRuntime::sampleStatus()
{
  return {
    capture_window_.rate(captured_frames_.load()), seg_window_.rate(seg_meter_.count()),
    field_window_.rate(field_meter_.count()), raw_window_.rate(raw_published_.load()),
    seg_meter_.latencyMs(), field_meter_.latencyMs(),
    seg_gpu_ms_.load(), seg_post_ms_.load(), field_gpu_ms_.load(), field_post_ms_.load(),
    inference_slot_.overwritten(), raw_slot_.overwritten(), result_slot_.overwritten(),
    camera_reopens_.load(), seg_skipped_.load(), field_skipped_.load(),
    segActive(), fieldActive()};
}

// ---- 工作线程与采集 ----

void DetectRuntime::clearPendingFrames()
{
  inference_slot_.clear();
  raw_slot_.clear();
  result_slot_.clear();
}

void DetectRuntime::start(bool raw_enabled)
{
  workers_.rethrowIfFailed();
  inference_slot_.reopen();
  raw_slot_.reopen();
  result_slot_.reopen();
  if (camera_) {camera_->clearStop();}
  // 启动失败也先唤醒并回收已启动线程，再关闭相机并向上抛出。
  std::vector<WorkerGroup::Task> tasks{
    [this] {captureLoop();}, [this] {inferenceLoop();}, [this] {resultLoop();}};
  if (raw_enabled) {tasks.emplace_back([this] {rawLoop();});}
  try {
    workers_.start(std::move(tasks), [this] {wakeWaiters();});
  } catch (...) {
    stop();
    throw;
  }
}

void DetectRuntime::stop()
{
  workers_.stop([this] {wakeWaiters();});
  // 摄像头由采集线程独占；先回收线程并释放队列里残留的 NVMM 表面，再关闭管线。
  // 已进入的同步 open/read 仍须由后端返回，唤醒邮箱和重试等待不等于能强行中断驱动调用。
  clearPendingFrames();
  nvmm_.waitIdle();
  if (camera_) {camera_->close();}
}

void DetectRuntime::wakeWaiters()
{
  // 停止通知与最后一组发布串行；返回后不再有已通过检查的发布越过停止边界。
  // 这里只取消和唤醒，离开发布锁后 WorkerGroup 才 join，随后所有者关闭相机。
  auto publication = stage_.lockPublication();
  if (camera_) {camera_->requestStop();}
  inference_slot_.stop();
  raw_slot_.stop();
  result_slot_.stop();
}

// ---- Runtime：采集、推理与发布循环 ----

void DetectRuntime::captureLoop()
{
  int consecutive_failures = 0;
  FrameRateLimiter raw_limiter;
  std::uint64_t raw_generation = 0;

  while (workers_.isRunning()) {
    if (!camera_->isOpen()) {
      const bool opened = camera_->open();
      // open() 是同步后端调用；它返回后若已停止，不再发起探测后的下一次读取。
      if (!workers_.isRunning()) {break;}
      if (!opened) {
        const std::string detail = camera_->lastError();
        ports_.log(Log::OpenFailed, "cannot open " + camera_->config().device +
          (detail.empty() ? "" : ": " + detail) + "; retrying");
        workers_.waitFor(std::chrono::seconds(2));
        continue;
      }
      ports_.log(Log::Info, "camera open: " + camera_->description());
      logLetterboxScale();
      consecutive_failures = 0;
      raw_limiter.reset();
    }

    CameraFrame camera_frame;
    if (!workers_.isRunning()) {break;}
    // 原图独立限帧，避免低帧率订阅触发每张 NVMM 的 CPU 读回。
    const auto generation = stage_.generation();
    if (raw_generation != generation) {
      raw_limiter.reset();
      raw_generation = generation;
    }
    const bool raw = ports_.wants_raw() &&
      raw_limiter.allow(std::chrono::steady_clock::now(), raw_max_fps_);
    const bool received = camera_->read(camera_frame, !segActive());
    if (!workers_.isRunning()) {break;}
    if (!received) {
      if (!camera_->lastError().empty()) {
        ports_.log(Log::ReadFailed, camera_->lastError());
      }
      if (++consecutive_failures >= kMaxReadFailures || camera_->reconnectRequired()) {
        ports_.log(Log::Reopening, camera_->config().device + " stopped delivering frames; reopening");
        // 与最终发布共用闸门：重连之后，旧会话中已取走的帧和结果也不能再发布。
        invalidate(nullptr, true);
        // 等推理线程放开全部在途旧表面之后，再把管线拉到 NULL。
        nvmm_.waitIdle();
        camera_->close();
        camera_reopens_.fetch_add(1);
        consecutive_failures = 0;
        workers_.waitFor(std::chrono::seconds(1));
      } else {
        workers_.waitFor(std::chrono::milliseconds(20));
      }
      continue;
    }
    consecutive_failures = 0;

    DetectFrame frame;
    frame.image = std::move(camera_frame.image);
    // 分割只需要 NVMM，调试原图转色失败时仍保留该帧供推理。
    if (raw && frame.image.empty()) {
      readOptionalBgr(camera_frame.nvmm.get(), frame.image);
    }
    // 用 camera_frame.at 的 steady_clock 间隔回推 ROS 源时间；该时刻由各后端定义，不是曝光时间。
    // 只扣除该时刻之后的耗时，GStreamer 管线内解码不计入；无法回推时沿用当前 ROS 时间。
    {
      const auto stamp_now = ports_.source_now();
      const auto decode_delay = std::chrono::steady_clock::now() - camera_frame.at;
      const auto delay_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(decode_delay).count();
      frame.stamp_ns = (camera_frame.at.time_since_epoch().count() != 0 && delay_ns > 0 &&
        delay_ns < stamp_now) ?
        stamp_now - delay_ns : stamp_now;
    }
    frame.sequence = sequence_++;
    frame.camera_session = stage_.cameraSession();
    captured_frames_.fetch_add(1);

    // 两个最新值邮箱共享只读帧；各自覆盖未消费帧，图像、源时间与相机会话始终随帧交接。
    // 阶段检查、赋代次与入槽同持采集锁，防止切阶段清槽后旧帧重新入槽。
    stage_.capture(frame.stamp_ns, [&](std::uint64_t admitted_generation) {
        // read() 和原图转色都可能跨越会话边界。
        if (generation != admitted_generation) {return;}
        // read() 可能跨越 seg → field 切换，纯 NVMM 帧不能交给场地识别。
        const bool segmentation = segActive();
        if (!segmentation && frame.image.empty()) {return;}
        frame.generation = admitted_generation;
        auto surface = segmentation ? std::move(camera_frame.nvmm) : nullptr;
        if (raw && !frame.image.empty()) {
          raw_slot_.set(std::make_shared<DetectFrame>(frame));
        }
        inference_slot_.set(std::make_shared<InferenceFrame>(
          std::move(frame), nvmm_, std::move(surface), raw));
      });
  }
}

void DetectRuntime::readOptionalBgr(void * surface, cv::Mat & image)
{
#if VISION_ENABLE_NVMM
  std::string error;
  try {
    if (vision_camera::copyNvmmBgr(surface, image, error)) {return;}
  } catch (const cv::Exception & e) {
    error = e.what();
  }
#else
  (void)surface;
  const char * error = "cannot read BGR from NVMM in a build without NVMM support";
#endif
  image.release();
  ports_.log(Log::ReadFailed, error);
}

void DetectRuntime::inferenceLoop()
{
  FrameRateLimiter limits[2];
  std::uint64_t seen_generation = 0;
  std::uint64_t seen_camera_session = 0;
  std::uint64_t invalid_generation = 0;
  cv::Size field_frame_size;
  while (workers_.isRunning()) {
    auto item = inference_slot_.take();
    if (!item) {break;}
    CompletedFrame completed{std::move(item->frame), SegRun{}};
    auto & frame = completed.frame;
    const int active = stage_.active();
    if ((active != 1 && active != 2) || !frameIsCurrent(frame, active)) {continue;}

    // 代次变化时标记场地需复位，在下一张场地帧到来时与尺寸变化走同一个入口。
    if (seen_generation != frame.generation || seen_camera_session != frame.camera_session) {
      limits[0].reset();
      limits[1].reset();
      seen_generation = frame.generation;
      seen_camera_session = frame.camera_session;
      field_frame_size = {};
    }

    const bool segmentation = active == 1;
    const int task = segmentation ? 0 : 1;
    const double limit = segmentation ? seg_max_fps_.load() : field_max_fps_.load();
    if (!limits[task].allow(std::chrono::steady_clock::now(), limit)) {
      (segmentation ? seg_skipped_ : field_skipped_).fetch_add(1);
      continue;
    }

    // 预览只消耗已准入推理帧的额度，避免和相机采样、推理节流错相。
    frame.preview = ports_.take_preview();
    if (segmentation && frame.image.empty() && (frame.preview || ports_.wants_processed())) {
      // 采集端已经为原图尝试过读回时，不在同一帧上重复映射。
      if (!item->raw_requested) {readOptionalBgr(item->nvmm.get(), frame.image);}
      // 可选图像读回失败不应吞掉 NVMM 检测框和标签掩膜。
      if (frame.image.empty()) {frame.preview = false;}
    }
    try {
      if (segmentation) {
        if (!frameIsCurrent(frame, active)) {continue;}
        // 返回和异常展开都在这里归还表面，结果发布只持有 BGR。
        const auto input = std::move(item);
        completed.result = detector_->segment(input->nvmm.get(), ports_.wants_mask());
      } else {
        item.reset();
        if (field_frame_size != frame.image.size()) {
          detector_->resetField();
          field_frame_size = frame.image.size();
        }
        completed.result = detector_->field(frame.image);
      }
    } catch (const vision::BackendError &) {
      invalidate(&frame, false);
      throw;  // 后端失败由 WorkerGroup 关闭会话，禁止在损坏的 GPU 状态上继续交付。
    } catch (const std::exception & error) {
      // 异常不能伪造成合法空画面。首次失败撤销旧目标和场地，连续失败不反复打断下游。
      if (invalid_generation != frame.generation) {
        invalid_generation = invalidate(&frame, false);
      }
      field_frame_size = {};
      ports_.log(Log::InferenceFailed, std::string(segmentation ? "seg" : "field") +
        " frame " + std::to_string(frame.sequence) + " failed: " + error.what());
      continue;
    }
    invalid_generation = 0;
    // 后端可能跨越阶段切换；先丢弃过期结果，最终 ROS 发布仍用同一把锁复核。
    if (frameIsCurrent(frame, active)) {
      result_slot_.set(std::make_shared<CompletedFrame>(std::move(completed)));
    }
  }
}

void DetectRuntime::resultLoop()
{
  while (workers_.isRunning()) {
    auto completed = result_slot_.take();
    if (!completed) {break;}
    const auto & frame = completed->frame;
    try {
      if (const auto * seg = std::get_if<SegRun>(&completed->result)) {
        if (frameIsCurrent(frame, 1) && ports_.publish_seg(frame, *seg)) {
          seg_meter_.record(seg->inference_ms);
          seg_gpu_ms_.store(seg->gpu_ms);
          seg_post_ms_.store(seg->post_ms);
        }
      } else {
        const auto & field = std::get<FieldResult>(completed->result);
        if (frameIsCurrent(frame, 2) && ports_.publish_field(frame, field)) {
          field_meter_.record(field.ms_total);
          field_gpu_ms_.store(field.ms_color);
          field_post_ms_.store(field.ms_warp + field.ms_split);
        }
      }
    } catch (const std::exception & error) {
      ports_.log(Log::ResultPublishFailed, std::string("result publication failed: ") + error.what());
    }
  }
}

void DetectRuntime::rawLoop()
{
  while (workers_.isRunning()) {
    auto frame = raw_slot_.take();
    if (!frame) {break;}
    try {
      if (ports_.wants_raw() && frameIsCurrent(*frame, 0)) {
        ports_.publish_raw(*frame);
      }
    } catch (const std::exception & error) {
      ports_.log(Log::RawPublishFailed, std::string("raw image publication failed: ") + error.what());
    }
  }
}

void DetectRuntime::logLetterboxScale()
{
  if (!detector_) {return;}
  const cv::Size frame = camera_->size();
  if (frame.width <= 0 || frame.height <= 0) {return;}
  const cv::Size input = detector_->segInput();
  if (input.width <= 0) {return;}
  const float scale = std::min(static_cast<float>(input.height) / frame.height,
      static_cast<float>(input.width) / frame.width);
  char message[128];
  std::snprintf(message, sizeof(message), "letterbox seg: %dx%d -> %dx%d, scale %.4f%s",
    frame.width, frame.height, input.width, input.height, scale,
    std::abs(scale - 1.0f) < 1e-4 ? " (1:1, no resampling)" : "");
  ports_.log(Log::Info, message);
}

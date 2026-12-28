// 替换设备和推理后端，使用生产采集、推理、发布线程和阶段闸门。
#include "runtime/detect_runtime.hpp"
#include "yolo/backend_error.hpp"

#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
namespace {
std::atomic<int> reads{0}, issued{0}, surfaces{0}, copies{0}, closed{0};
std::atomic<bool> fail_seg{false};
std::atomic<bool> recoverable_seg{false}, recoverable_field{false}, empty_seg{false};
std::atomic<bool> delay_failure{false}, inference_waiting{false};
std::atomic<bool> sync_failed{false}, disconnected{false};

void require(bool ok, const char * message)
{
  if (!ok) {throw std::runtime_error(message);}
}

template<class Ready>
void waitFor(Ready ready, const char * message)
{
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!ready()) {
    require(std::chrono::steady_clock::now() < deadline, message);
    std::this_thread::sleep_for(1ms);
  }
}
}  // namespace

namespace vision_camera {
struct GstreamerCapture::Impl {};
GstreamerCapture::GstreamerCapture() = default;
GstreamerCapture::~GstreamerCapture() = default;
bool GstreamerCapture::isOpen() const {return false;}

bool copyNvmmBgr(void * surface, cv::Mat & image, std::string & error)
{
  ++copies;
  if (sync_failed) {error = "sync failed"; return false;}
  image = cv::Mat(4, 8, CV_8UC3, cv::Scalar::all(*static_cast<int *>(surface)));
  return true;
}
}  // namespace vision_camera

bool UsbCamera::open()
{
  reconnect_required_ = false;
  still_.create(4, 8, CV_8UC3);
  return true;
}
cv::Size UsbCamera::size() const {return still_.size();}
std::string UsbCamera::description() const {return "test camera";}
bool UsbCamera::read(CameraFrame & out, bool need_bgr)
{
  const int index = ++reads;
  waitFor([&] {return issued >= index || cancelRequested();}, "未收到取帧请求");
  if (cancelRequested()) {return false;}
  if (disconnected.exchange(false)) {reconnect_required_ = true; return false;}
  ++surfaces;
  out.nvmm = std::shared_ptr<int>(new int(index), [](int * p) {delete p; --surfaces;});
  out.at = std::chrono::steady_clock::now();
  return !need_bgr || vision_camera::copyNvmmBgr(out.nvmm.get(), out.image, last_error_);
}
void UsbCamera::close()
{
  if (still_.empty()) {return;}
  require(surfaces == 0, "相机关闭时仍有表面未归还");
  still_.release();
  ++closed;
}

class FastSegmentor {};
FieldLocator::FieldLocator(const FieldConfig &, SegmentEvidence) {}
Detector::Detector() = default;
Detector::~Detector() = default;
std::unique_ptr<Detector> Detector::create(
  const DetectorConfig &, std::string &, std::vector<std::string> &, bool *)
{
  auto detector = std::unique_ptr<Detector>(new Detector);
  detector->segmentor_ = std::make_unique<FastSegmentor>();
  detector->field_locator_.emplace();
  return detector;
}
cv::Size Detector::segInput() const {return {};}
SegRun Detector::segment(const void * surface, bool mask) const
{
  if (fail_seg) {throw vision::BackendError("test inference failure");}
  SegRun result;
  const int index = *static_cast<const int *>(surface);
  if (recoverable_seg) {
    waitFor([&] {return reads > index;}, "故障前采集线程未进入下一次读取");
    inference_waiting = true;
    waitFor([] {return !delay_failure.load();}, "未释放模拟故障");
    throw std::runtime_error("bad seg frame");
  }
  if (empty_seg) {return result;}
  result.detections.emplace_back().class_id = index;
  if (mask) {result.label_mask = cv::Mat(1, 1, CV_8U, cv::Scalar(index));}
  return result;
}
void Detector::resetField() {}
FieldResult Detector::field(const cv::Mat & image)
{
  require(!image.empty(), "场地推理收到空图");
  if (recoverable_field) {
    const int index = image.at<cv::Vec3b>(0, 0)[0];
    waitFor([&] {return reads > index;}, "场地故障前采集线程未进入下一次读取");
    throw std::runtime_error("bad field frame");
  }
  return {};
}

int main()
try {
  WorkerGroup workers;
  workers.start({[] {throw 42;}}, [] {});
  waitFor([&] {return workers.hasFailure();}, "未捕获非标准异常");
  workers.stop([] {});
  require(!workers.isRunning() && workers.failureMessage() == "unknown detector worker failure",
    "非标准异常的故障信息丢失");

  std::atomic<bool> raw{true}, preview{false}, processed{false};
  std::atomic<int> preview_checks{0}, published{0}, images{0}, previews{0}, fields{0}, errors{0};
  std::atomic<int> raw_images{0};
  std::atomic<int> failed_frames{0}, empty_frames{0}, publish_errors{0}, task{0};
  std::atomic<std::int64_t> cutoff{0};
  std::atomic<std::uint64_t> epoch{0};
  DetectRuntime runtime({
    [] {return std::chrono::steady_clock::now().time_since_epoch().count();},
    [&] {return raw.load();}, [] {return true;}, [&] {return processed.load();},
    [&] {++preview_checks; return preview.load();},
    [&](const DetectFrame & frame, const SegRun & run) {
      if (run.detections.empty()) {++empty_frames; return true;}
      require(!run.label_mask.empty(), "分割缺少掩膜");
      const int index = run.label_mask.at<unsigned char>(0, 0);
      require(run.detections.size() == 1 && run.detections.front().class_id == index,
        "检测结果和标签掩膜未成对交付");
      if (!frame.image.empty()) {
        require(frame.image.at<cv::Vec3b>(0, 0)[0] == index, "图像与掩膜错帧");
        ++images;
      }
      if (frame.preview) {++previews;}
      published = index;
      return true;
    },
    [&](const DetectFrame & frame, const FieldResult &) {
      require(!frame.image.empty(), "场地切换收到纯 NVMM 帧");
      ++fields;
      return true;
    },
    [&](const DetectFrame & frame) {
      require(!frame.image.empty(), "原图发布收到空图");
      ++raw_images;
    },
    [&](int active_task, std::int64_t stamp, std::uint64_t generation) {
      task = active_task;
      cutoff = stamp;
      epoch = generation;
    },
    [&](DetectRuntime::Log event, const std::string &) {
      if (event == DetectRuntime::Log::ReadFailed) {++errors;}
      if (event == DetectRuntime::Log::InferenceFailed) {++failed_frames;}
      if (event == DetectRuntime::Log::ResultPublishFailed ||
        event == DetectRuntime::Log::RawPublishFailed) {++publish_errors;}
    }});
  std::string error;
  std::vector<std::string> notes;
  runtime.setDetector(Detector::create({}, error, notes));
  runtime.setCamera({}, 0.01);
  runtime.setRates(0.01, 0);
  runtime.setTask(1);
  runtime.start(true);
  auto next = [&] {
      const int index = ++issued;
      waitFor([&] {return reads > index;}, "采集未进入下一帧");
    };
  auto segment = [&] {
      next();
      waitFor([&] {return published == issued;}, "未收到对应帧分割结果");
    };

  // 两帧初始额度耗尽后，限帧应发生在转色和预览取额度之前。
  segment();
  waitFor([&] {return raw_images == 1;}, "未发布原图");
  segment();
  waitFor([&] {return raw_images == 2;}, "原图限帧过早");
  next();
  waitFor([&] {return runtime.sampleStatus().seg_skipped > 0;}, "推理未限帧");
  require(copies == 2 && preview_checks == 2, "被跳过的帧仍转色或消耗预览额度");
  raw = false;
  runtime.setRates(0, 0);
  segment();
  require(images == 2 && copies == 2, "只需掩膜时读回了图像");
  preview = true;
  segment();
  require(images == 3 && previews == 1, "临时订阅预览没有同帧图像");
  processed = true;
  segment();
  require(images == 4 && copies == 4, "预览与处理图没有共享同一次读回");
  sync_failed = true;
  segment();
  require(errors == 1 && images == 4 && previews == 2, "读回失败时未独立交付掩膜");
  sync_failed = false;
  preview = processed = false;

  // 推理异常与合法空帧必须可区分。阻塞中的 read 跨越故障边界，应被丢弃。
  const auto first_epoch = epoch.load();
  const auto first_cutoff = cutoff.load();
  recoverable_seg = true;
  next();
  waitFor([&] {return failed_frames == 1;}, "分割异常未上报");
  require(epoch == first_epoch + 1 && task == 1 && cutoff > first_cutoff,
    "分割异常没有刷新同任务会话");
  next();
  next();
  waitFor([&] {return failed_frames == 2;}, "连续失败没有被处理");
  require(epoch == first_epoch + 1 && empty_frames == 0, "连续错误反复刷新会话或伪造空帧");
  recoverable_seg = false;
  empty_seg = true;
  next();
  waitFor([&] {return empty_frames == 1;}, "恢复后的合法空画面被吞掉");
  empty_seg = false;
  recoverable_seg = true;
  next();
  waitFor([&] {return failed_frames == 3;}, "恢复后的第二次失效未上报");
  require(epoch == first_epoch + 2 && empty_frames == 1, "恢复后未能再次撤销旧结果");
  recoverable_seg = false;
  next();
  segment();

  // 模拟切换到场地后，旧分割任务才返回异常。
  inference_waiting = false;
  delay_failure = recoverable_seg = true;
  next();
  waitFor([] {return inference_waiting.load();}, "未进入延迟分割异常");
  runtime.setTask(2);
  const auto field_epoch = epoch.load();
  delay_failure = recoverable_seg = false;
  waitFor([&] {return failed_frames == 4;}, "迟到异常未处理");
  require(task == 2 && epoch == field_epoch, "旧任务异常越过切换边界");

  // 第一次 read 已按 seg 请求纯表面，跨阶段返回时不得进入场地推理。
  next();
  next();
  waitFor([&] {return fields == 1;}, "切换后场地未收到 BGR");
  recoverable_field = true;
  next();
  waitFor([&] {return failed_frames == 5;}, "场地异常未上报");
  require(epoch == field_epoch + 1 && task == 2 && fields == 1, "场地异常被当作有效空画面");
  recoverable_field = false;
  next();
  next();
  waitFor([&] {return fields == 2;}, "场地正常空画面在恢复后未发布");
  disconnected = true;
  next();
  require(closed == 1 && epoch == field_epoch + 2, "掉线没有关闭旧相机并撤销观测");
  runtime.setTask(1);
  next();
  segment();
  raw = true;
  segment();  // 让下一次 read 在原图订阅生效后开始。
  sync_failed = true;
  segment();
  require(errors == 2 && raw_images == 2 && closed == 1,
    "原图读回失败不应发布空图、丢掉分割结果或重连相机");
  sync_failed = false;
  const auto before_restart = epoch.load();
  runtime.stop();
  require(closed == 2 && surfaces == 0, "停用未回收相机和表面");
  issued = reads.load();  // 停止时取消了阻塞中的那次读取。
  raw = false;
  runtime.renewTask();
  runtime.start(true);
  segment();
  require(epoch == before_restart + 1 && task == 1, "重新激活没有更新相同任务的会话");
  const auto before_fatal = epoch.load();
  fail_seg = true;
  ++issued;
  waitFor([&] {return runtime.hasFailed();}, "未锁存推理故障");
  runtime.stop();
  require(!runtime.isRunning() && runtime.failureMessage() == "test inference failure",
    "停机后丢失故障信息");
  require(epoch == before_fatal + 1 && empty_frames == 1, "后端严重故障没有撤销会话");
  require(closed == 3 && surfaces == 0, "停机没有回收相机和全部表面");
  require(publish_errors == 0, "发布线程出现异常");
  return 0;
} catch (const std::exception & error) {
  std::cerr << error.what() << '\n';
  return 1;
}

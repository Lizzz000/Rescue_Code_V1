#include "runtime/latest_slot.hpp"
#include "runtime/stage_gate.hpp"
#include "runtime/worker_group.hpp"
#include "runtime/nvmm_lifetime.hpp"
#include "runtime/runtime_log.hpp"

#include <array>
#include <atomic>
#include <thread>

#include <chrono>
#include <future>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace
{
using namespace std::chrono_literals;
using Lease = NvmmLifetime::Lease;
static_assert(!std::is_copy_constructible_v<Lease> && !std::is_move_constructible_v<Lease>);

int failed = 0;

void check(bool value, const char * label)
{
  if (!value) {++failed; std::cerr << "FAIL: " << label << '\n';}
}

void checkConcurrentRuntimeLog()
{
  using Event = RuntimeLog::Event;
  RuntimeLog log;
  const auto now = RuntimeLog::Clock::time_point{};
  std::array<std::thread, 4> workers;
  std::atomic<int> winners{0};
  for (auto & worker : workers) {
    worker = std::thread([&] {
        if (log.allow(Event::ReadFailed, now)) {++winners;}
      });
  }
  for (auto & worker : workers) {worker.join();}
  check(winners == 1, "同类错误的并发首报只输出一次");
  for (auto event : {Event::OpenFailed, Event::InferenceFailed,
    Event::ResultPublishFailed, Event::RawPublishFailed})
  {
    check(log.allow(event, now), "不同类别首报独立");
    check(!log.allow(event, now + 4999ms), "五秒内限频");
    check(log.allow(event, now + 5s), "五秒后重新输出");
  }
  check(log.allow(Event::Info, now) && log.allow(Event::Info, now), "普通日志不限频");
  RuntimeLog another;
  check(another.allow(Event::ReadFailed, now), "各节点独立限频");
}

void checkLastRelease()
{
  NvmmLifetime lifetime;
  Lease empty(lifetime, {});
  check(!empty.get() && lifetime.active() == 0, "无表面的帧不计入在途数");

  int surface = 0;
  int released = 0;
  std::shared_ptr<void> sample(&surface, [&](void *) {
      check(lifetime.active() == 1, "归还样本时仍在途，且未持计数锁");
      ++released;
    });
  auto frame = std::make_shared<Lease>(lifetime, std::move(sample));
  check(frame->get() == &surface && lifetime.active() == 1, "构造完成后仍持有并登记原表面");
  auto consumer = frame;
  frame.reset();
  check(released == 0 && lifetime.active() == 1, "共享帧只登记一次，最后一个消费者仍在处理");
  consumer.reset();
  check(released == 1 && lifetime.active() == 0, "最后一个消费者归还一次样本并清除登记");
}

void checkReconnect()
{
  NvmmLifetime lifetime;
  LatestSlot<const Lease> slot;
  StageGate stage;
  const auto session = stage.cameraSession();
  auto sample = std::make_shared<int>(1);
  std::weak_ptr<int> first = sample;
  slot.set(std::make_shared<Lease>(lifetime, std::move(sample)));
  auto processing = slot.take();
  slot.set(std::make_shared<Lease>(lifetime, std::make_shared<int>(2)));
  slot.set(std::make_shared<Lease>(lifetime, std::make_shared<int>(3)));
  check(slot.overwritten() == 1 && lifetime.active() == 2, "覆盖只释放旧的待推理帧");

  std::promise<void> cleared;
  auto reconnect = std::async(std::launch::async, [&] {
      stage.resetCamera([&] {slot.clear();});
      cleared.set_value();
      lifetime.waitIdle();
      return first.expired();
    });
  cleared.get_future().wait();
  check(stage.cameraSession() != session && lifetime.active() == 1 && !first.expired(),
    "重连先切换会话并清槽，保留已取走的表面");
  check(reconnect.wait_for(30ms) == std::future_status::timeout, "推理未结束时不能关闭旧管线");
  processing.reset();
  check(reconnect.get() && lifetime.active() == 0, "最后一帧释放后唤醒重连线程");
}

void checkStopDuringReconnect()
{
  NvmmLifetime lifetime;
  LatestSlot<const Lease> slot;
  WorkerGroup workers;
  std::promise<void> processing, waiting;
  auto wake = [&] {slot.stop();};
  slot.set(std::make_shared<Lease>(lifetime, std::make_shared<int>(1)));
  workers.start({
      [&] {
        auto input = slot.take();
        processing.set_value();
        workers.waitFor(30s);
        throw std::runtime_error("inference failed");
      },
      [&] {
        processing.get_future().wait();
        slot.clear();
        waiting.set_value();
        lifetime.waitIdle();
      }}, wake);
  waiting.get_future().wait();
  // 与 DetectRuntime 一样，停止通知先唤醒工作线程，再 join 正等待重连的采集线程。
  workers.stop(wake);
  check(workers.hasFailure() && lifetime.active() == 0, "异常展开释放在途帧，停机可回收两个线程");
  slot.set(std::make_shared<Lease>(lifetime, std::make_shared<int>(2)));
  check(!slot.take() && lifetime.active() == 0, "停止后拒收的表面立即归还");
  slot.reopen();
  slot.set(std::make_shared<Lease>(lifetime, std::make_shared<int>(3)));
  slot.stop();
  check(lifetime.active() == 0, "重开后停止仍能释放待推理帧");
}
}  // namespace

int main()
{
  checkConcurrentRuntimeLog();
  checkLastRelease();
  checkReconnect();
  checkStopDuringReconnect();
  std::cout << "NVMM lifetime: " << failed << " failed\n";
  return failed != 0;
}

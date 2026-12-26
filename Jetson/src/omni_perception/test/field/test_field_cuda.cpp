#include "check.hpp"
#include "harness.hpp"

#include "field/cuda/evidence.hpp"
#include "field/opencv/algorithm.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstring>
#include <future>
#include <stdexcept>

namespace {

void checkMasks(
  const FieldLocator::SegmentEvidence & cuda, const cv::Mat & lab, FieldConfig config)
{
  cv::Mat expected_purple, expected_interior;
  cv::Mat purple_storage(lab.rows, lab.cols + 4, CV_8U);
  cv::Mat interior_storage(purple_storage.size(), CV_8U);
  const cv::Rect output(2, 0, lab.cols, lab.rows);
  auto purple = purple_storage(output);
  auto interior = interior_storage(output);
  for (bool blue : {false, true}) {
    config.use_blue_interior = blue;
    for (int opening : {1, 3, 5, 15}) {
      config.interior_open_ksize = opening;
      vision_field::detail::segmentEvidenceLab(lab, config, expected_purple, expected_interior);
      cuda(lab, config, purple, interior);
      CHECK(cv::norm(purple, expected_purple, cv::NORM_INF) == 0);
      CHECK(cv::norm(interior, expected_interior, cv::NORM_INF) == 0);
    }
  }
}

FieldResult checkGeometry(FieldLocator & cpu, FieldLocator & gpu, const cv::Mat & image)
{
  const auto expected = cpu.update(image);
  auto result = gpu.update(image);
  CHECK(result.ok == expected.ok && result.committed == expected.committed);
  CHECK(result.corners == expected.corners && result.outline == expected.outline);
  CHECK(result.left_region == expected.left_region && result.right_region == expected.right_region);
  CHECK(result.split_valid == expected.split_valid && result.split_line == expected.split_line);
  CHECK(result.bev.size() == expected.bev.size());
  if (!result.bev.empty() && result.bev.size() == expected.bev.size()) {
    CHECK(cv::norm(result.bev, expected.bev, cv::NORM_INF) == 0);
  }
  return result;
}

template<typename Step>
void reportTime(const char * name, int samples, Step step)
{
  std::vector<double> times;
  for (int i = 0; i < 5; ++i) {step();}
  for (int i = 0; i < samples; ++i) {
    const auto started = cv::getTickCount();
    step();
    times.push_back((cv::getTickCount() - started) * 1000.0 / cv::getTickFrequency());
  }
  std::sort(times.begin(), times.end());
  std::printf("%s p50 %.3f ms, p95 %.3f ms\n", name, times[samples / 2], times[samples * 95 / 100]);
}

}  // namespace

int main(int argc, char ** argv)
{
  const auto config = field_test::productionConfig();
  const auto cuda = vision_field::detail::makeCudaEvidence();
  cv::Mat purple(1, 1, CV_8U), interior(1, 1, CV_8U);
  cuda({}, config, purple, interior);
  CHECK(purple.empty() && interior.empty());
  try {
    cuda(cv::Mat(2, 2, CV_8UC1), config, purple, interior);
    CHECK(false);
  } catch (const std::invalid_argument &) {
  }
  for (int opening : {0, 2}) {
    auto invalid = config;
    invalid.interior_open_ksize = opening;
    try {
      cuda(cv::Mat(2, 2, CV_8UC3), invalid, purple, interior);
      CHECK(false);
    } catch (const std::invalid_argument &) {
    }
  }
  const auto image = cv::imread(FIELD_DATA_DIR "/site-20261123-wall-divider.png");
  CHECK(!image.empty());
  if (image.empty()) {return finishTests("field CUDA");}

  cv::Mat lab;
  cv::cvtColor(image, lab, cv::COLOR_BGR2Lab);
  cv::Mat random(27, 69, CV_8UC3);
  cv::RNG(43).fill(random, cv::RNG::UNIFORM, 0, 256);
  checkMasks(cuda, random(cv::Rect(2, 1, 65, 25)), config);
  checkMasks(cuda, random(cv::Rect(4, 3, 1, 1)), config);
  checkMasks(cuda, lab, config);
  // 全色块跨越所有图像边界，验证腐蚀和膨胀的中性边界值。
  cv::Mat floor(31, 65, CV_8UC3, cv::Scalar(40, 45, 170));
  cv::cvtColor(floor, floor, cv::COLOR_BGR2Lab);
  checkMasks(cuda, floor, config);

  FieldLocator cpu(config), gpu(config, cuda);
  for (const auto & frame : {image, image, image, image,
      image(cv::Rect(0, 0, 2 * image.cols / 3, image.rows)),
      image(cv::Rect(image.cols / 3, 0, image.cols - image.cols / 3, image.rows)), image}) {
    checkGeometry(cpu, gpu, frame);
  }

  // 生产会话在节点线程创建 CUDA 流，之后交给推理线程使用。
  std::async(std::launch::async, [&] {
    FieldLocator cpu_worker(config), gpu_worker(config, cuda);
    field_scene::Scene scene;
    scene.floor = field_scene::Floor::GRAY;
    field_scene::Truth truth;
    const auto full = render(scene, cv::Size(1280, 720), truth);
    const int left_end = cvRound(std::max(truth.split_far.x, truth.split_near.x) + 0.09 * full.cols);
    const int right_start = cvRound(std::min(truth.split_far.x, truth.split_near.x) - 0.09 * full.cols);
    const auto whole = checkGeometry(cpu_worker, gpu_worker, full);
    CHECK(whole.corners.size() == 4 && whole.left_region.size() == 4 && whole.right_region.size() == 4);
    CHECK(whole.ms_color > 0.0);
    const auto left = checkGeometry(cpu_worker, gpu_worker, full(cv::Rect(0, 0, left_end, full.rows)));
    CHECK(left.corners.empty() && left.left_region.size() == 4 && left.right_region.empty());
    const auto right = checkGeometry(cpu_worker, gpu_worker,
        full(cv::Rect(right_start, 0, full.cols - right_start, full.rows)));
    CHECK(right.corners.empty() && right.left_region.empty() && right.right_region.size() == 4);
  }).get();

  if (argc == 2 && std::strcmp(argv[1], "--benchmark") == 0) {
    cv::Mat processing_lab, purple, interior;
    cv::resize(lab, processing_lab, {config.proc_width, config.proc_height});
    reportTime("CPU masks", 100, [&] {
      vision_field::detail::segmentEvidenceLab(processing_lab, config, purple, interior);
    });
    reportTime("CUDA masks incl. transfers", 100, [&] {
      cuda(processing_lab, config, purple, interior);
    });
    reportTime("CPU field update", 40, [&] {cpu.update(image);});
    reportTime("CUDA field update", 40, [&] {gpu.update(image);});
  }
  return finishTests("field CUDA");
}

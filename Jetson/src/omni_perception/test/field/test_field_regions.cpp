#include "check.hpp"
#include "harness.hpp"

#include "../../../omni_interfaces/common/core/projective_center.hpp"

#include <opencv2/imgcodecs.hpp>

namespace {

using field_scene::Scene;
using field_scene::Truth;

cv::Mat cropHalf(const cv::Mat & image, const Truth & truth, bool left)
{
  const auto minimum = std::min(truth.split_far.x, truth.split_near.x);
  const auto maximum = std::max(truth.split_far.x, truth.split_near.x);
  const int cut = cvRound(left ? maximum + 0.09 * image.cols : minimum - 0.09 * image.cols);
  const int x = left ? 0 : cut;
  const int width = left ? cut : image.cols - cut;
  return image(cv::Rect(x, 0, width, image.rows));
}

void coverFloorStrip(cv::Mat & image, const Scene & scene, bool left)
{
  // 局部反光褪色只影响近黑带的一条红底，黑带、紫墙和其余地面仍可见。
  const double low_x = left ? -0.070 : 0.042;
  const double high_x = left ? -0.042 : 0.070;
  field_scene::fill(image, field_scene::Camera(scene, image.size()),
    {{low_x, 0.07, 0}, {high_x, 0.07, 0}, {high_x, 0.26, 0}, {low_x, 0.26, 0}},
    {95, 101, 108});
}

void checkHalf(const FieldResult & result, bool left)
{
  if (!result.split_valid || !result.corners.empty()) {
    std::fprintf(stderr, "%s half, full=%zu, inner=%d, measured=%d, quality=%s, reason=%s\n",
      left ? "left" : "right", result.corners.size(), result.inner_measured_edges,
      result.measured_edges, result.quality.c_str(), result.reason.c_str());
  }
  CHECK(result.ok && result.committed && result.split_valid);
  CHECK(result.corners.empty());
  const auto & present = left ? result.left_region : result.right_region;
  const auto & missing = left ? result.right_region : result.left_region;
  CHECK(missing.empty());
  CHECK(present.size() == 4 && result.split_line.size() == 2);
  if (present.size() != 4 || result.split_line.size() != 2) {return;}
  CHECK(present[left ? 1 : 0] == result.split_line[0]);
  CHECK(present[left ? 2 : 3] == result.split_line[1]);
}

void checkApproach(FieldConfig config, bool blue, double yaw)
{
  config.use_blue_interior = blue;
  FieldLocator field(config);
  Scene scene;
  scene.floor = field_scene::Floor::GRAY;
  scene.cam_h = 0.25;
  scene.yaw_deg = yaw;
  if (blue) {scene.interior_bgr = cv::Scalar(170, 110, 30);}
  scene.blocks = {{-0.15, 0.165, 0.05, 0.05, {20, 210, 40}},
                  {0.15, 0.175, 0.05, 0.05, {12, 130, 220}}};
  const cv::Size size(config.proc_width, config.proc_height);
  Truth truth;
  // 40 mm 高围边在远处遮住大部分地面。首次搜索尚无可保持的几何。
  scene.cam_d = 1.14;
  const auto distant = field.update(render(scene, size, truth));
  CHECK(!distant.committed && distant.quality != "hold");
  CHECK(distant.reason.find(blue ? "内部蓝色不足" : "内部红色不足") != std::string::npos);

  scene.cam_d = 1.0;
  const auto frame = render(scene, size, truth);
  const auto result = field.update(frame);
  CHECK(result.committed && result.split_valid && result.edge_state[0] == EdgeState::MEASURED);
  const field_scene::Camera camera(scene, size);
  for (bool left : {false, true}) {
    const auto & region = left ? result.left_region : result.right_region;
    double x = 0, y = 0;
    CHECK(field_geometry::projectiveCenter(region, x, y));
    const auto center = camera.project({left ? -0.15 : 0.15, field_scene::kH / 2, 0});
    CHECK(std::hypot(x - center.x, y - center.y) <= field_test::kCenterTolPx);
  }
  config.use_blue_interior = !blue;
  CHECK(!FieldLocator(config).update(frame).committed);
}

// 实车俯角固定，接近时近墙会出画。测得的中心应仍指向地面半区中心。
void checkRelease(FieldConfig config, bool blue, bool left, double yaw)
{
  config.use_blue_interior = blue;
  auto & camera = config.camera.emplace();
  camera.x_m = camera.y_m = 0;
  FieldLocator field(config);
  const cv::Size size(960, 540);
  Scene scene;
  scene.fixed_camera = true;
  scene.cam_h = camera.z_m;
  scene.cam_x = left ? -0.15 : 0.15;
  scene.yaw_deg = yaw;
  if (blue) {scene.interior_bgr = cv::Scalar(170, 110, 30);}
  Truth truth;
  for (const double distance : {0.29, 0.20, 0.12, 0.09, 0.08, 0.06, 0.04, 0.025}) {
    scene.cam_d = distance;
    const auto result = field.update(render(scene, size, truth));
    const auto & region = left ? result.left_region : result.right_region;
    double x = 0, y = 0;
    const bool valid = result.committed && result.split_valid &&
      field_geometry::projectiveCenter(region, x, y);
    const auto target = field_scene::Camera(scene, size).project({scene.cam_x, field_scene::kH / 2, 0});
    const double dx = x / config.proc_width - target.x / size.width;
    const double dy = y / config.proc_height - target.y / size.height;
    if (!valid || std::abs(dx) >= 0.02 || std::abs(dy) >= 0.012) {
      std::fprintf(stderr, "release blue=%d left=%d d=%.3f yaw=%.1f err=%.4f %.4f %s\n",
        blue, left, distance, yaw, dx, dy, result.reason.c_str());
    }
    CHECK(valid);
    CHECK(std::abs(dx) < 0.02 && std::abs(dy) < 0.012);
  }
  scene.divider = false;
  CHECK(!field.update(render(scene, size, truth)).split_valid);
}

}  // namespace

int main()
{
  const cv::Size size(1280, 720);
  const auto config = field_test::productionConfig();
  for (bool blue : {false, true}) {
    for (double yaw : {-12.0, 12.0}) {checkApproach(config, blue, yaw);}
    for (bool left : {false, true}) {
      for (double yaw : {-2.0, 0.0, 2.0}) {checkRelease(config, blue, left, yaw);}
    }
  }
  Scene scene;
  scene.floor = field_scene::Floor::GRAY;
  // 先发布完整几何，再裁去另一侧，验证不会复用旧整框或另一半。
  for (double offset : {-0.10, 0.0, 0.10}) {
    scene.cam_x = offset;
    Truth truth;
    const auto full = render(scene, size, truth);
    for (bool left : {false, true}) {
      FieldLocator field(config);
      const auto whole = field.update(full);
      CHECK(whole.corners.size() == 4 && whole.left_region.size() == 4 && whole.right_region.size() == 4);
      const auto crop = cropHalf(full, truth, left);
      const auto part = field.update(crop);
      checkHalf(part, left);
      CHECK(part.inner_measured_edges == 0 && part.approx_field_h_px == 0.0);
      CHECK(part.candidate_corners.empty());
      const auto restored = field.update(full);
      CHECK(restored.corners.size() == 4 && !restored.switched);
      if (restored.split_line.size() == 2 && !restored.homography.empty()) {
        std::vector<cv::Point2f> ends;
        cv::perspectiveTransform(restored.split_line, ends, restored.homography);
        const double slope = (ends[1].x - ends[0].x) / (ends[1].y - ends[0].y);
        CHECK(std::abs(restored.split_top_x - (ends[0].x - slope * ends[0].y)) < 0.001);
        CHECK(std::abs(restored.split_bottom_x -
          (ends[0].x + slope * (restored.bev.rows - 1 - ends[0].y))) < 0.001);
      }
      const auto & region = left ? part.left_region : part.right_region;
      if (region.size() != 4) {continue;}
      auto expected = left ? std::vector<cv::Point2f>{truth.inner[0], truth.split_far,
        truth.split_near, truth.inner[3]} : std::vector<cv::Point2f>{truth.split_far,
        truth.inner[1], truth.inner[2], truth.split_near};
      double x = 0, y = 0, ref_x = 0, ref_y = 0;
      CHECK(field_geometry::projectiveCenter(region, x, y));
      CHECK(field_geometry::projectiveCenter(expected, ref_x, ref_y));
      const int origin = left ? 0 : size.width - crop.cols;
      const double sx = double(config.proc_width) / crop.cols;
      const double sy = double(config.proc_height) / crop.rows;
      CHECK(std::hypot(x - (ref_x - origin) * sx, y - ref_y * sy) < 12.0);
    }
  }

  scene.cam_x = 0.0;
  Scene blue_scene = scene;
  blue_scene.interior_bgr = cv::Scalar(170, 110, 30);
  auto blue_config = config;
  blue_config.use_blue_interior = true;
  Truth blue_truth;
  const auto blue = render(blue_scene, size, blue_truth);
  for (bool left : {false, true}) {
    checkHalf(FieldLocator(blue_config).update(cropHalf(blue, blue_truth, left)), left);
  }

  Truth occlusion_truth;
  const auto red = render(scene, size, occlusion_truth);
  for (bool left : {false, true}) {
    auto occluded = red.clone();
    const auto visible = cropHalf(red, occlusion_truth, left);
    const int cut = left ? visible.cols : size.width - visible.cols;
    const auto blocked = left ? cv::Rect(cut, 0, size.width - cut, size.height) :
      cv::Rect(0, 0, cut, size.height);
    occluded(blocked).setTo(cv::Scalar(130, 130, 130));
    checkHalf(FieldLocator(config).update(occluded), left);

    auto faded = red.clone();
    coverFloorStrip(faded, scene, left);
    const auto affected = FieldLocator(config).update(cropHalf(faded, occlusion_truth, left));
    checkHalf(affected, left);
    const auto clear = FieldLocator(config).update(visible);
    CHECK(affected.split_line.size() == 2 && clear.split_line.size() == 2);
    if (affected.split_line.size() == 2 && clear.split_line.size() == 2) {
      CHECK(cv::norm(affected.split_line[0] - clear.split_line[0]) < 8.0);
      CHECK(cv::norm(affected.split_line[1] - clear.split_line[1]) < 8.0);
    }
  }

  // 斜视时保留半区测出的分界，检查延长线而非原始端点坐标。
  Scene angled = scene;
  angled.yaw_deg = 5.0;
  angled.cam_d = 0.70;
  Truth angled_truth;
  const auto angled_image = render(angled, size, angled_truth);
  auto fallback = config;
  fallback.black_search_lo = 0.10;
  fallback.black_search_hi = 0.30;
  const auto tilted = FieldLocator(fallback).update(angled_image);
  CHECK(tilted.corners.size() == 4 && tilted.split_line.size() == 2);
  CHECK(tilted.split_line.size() == 2 && tilted.split_line.front().y > 0);
  if (tilted.split_line.size() == 2 && !tilted.homography.empty()) {
    std::vector<cv::Point2f> ends;
    cv::perspectiveTransform(tilted.split_line, ends, tilted.homography);
    CHECK(ends[1].y - ends[0].y > 1);
    const double slope = (ends[1].x - ends[0].x) / (ends[1].y - ends[0].y);
    CHECK(std::abs(tilted.split_top_x - (ends[0].x - slope * ends[0].y)) < 0.001);
    CHECK(std::abs(tilted.split_bottom_x - (ends[0].x + slope * (tilted.bev.rows - 1 - ends[0].y))) < 0.001);
  }

  scene.divider = false;
  Truth truth;
  const auto no_band = render(scene, size, truth);
  const auto whole = FieldLocator(config).update(no_band);
  CHECK(whole.ok && whole.committed && whole.corners.size() == 4);
  CHECK(whole.left_region.empty() && whole.right_region.empty() && whole.split_line.empty());
  for (bool left : {false, true}) {
    const auto part = FieldLocator(config).update(cropHalf(no_band, truth, left));
    CHECK(!part.ok && !part.committed && part.corners.empty());
    CHECK(part.left_region.empty() && part.right_region.empty());
    auto faded = no_band.clone();
    coverFloorStrip(faded, scene, left);
    const auto decoy = FieldLocator(config).update(cropHalf(faded, truth, left));
    CHECK(!decoy.ok && !decoy.committed && decoy.corners.empty());
    CHECK(decoy.left_region.empty() && decoy.right_region.empty() && decoy.split_line.empty());
  }
  auto wide_band = no_band.clone();
  const field_scene::Camera camera(scene, size);
  field_scene::fill(wide_band, camera, {{-0.045, field_scene::kWall, 0},
    {0.045, field_scene::kWall, 0}, {0.045, field_scene::kH - field_scene::kWall, 0},
    {-0.045, field_scene::kH - field_scene::kWall, 0}}, {25, 25, 25});
  for (bool left : {false, true}) {
    const auto part = FieldLocator(config).update(cropHalf(wide_band, truth, left));
    CHECK(!part.ok && !part.committed);
    CHECK(part.left_region.empty() && part.right_region.empty());
  }

  const auto real = cv::imread(FIELD_DATA_DIR "/site-20261123-occluded-left.jpg");
  CHECK(!real.empty());
  if (!real.empty()) {
    auto site = config;
    site.wall_thickness_m = 0.015;
    site.neutral_reference_luma = 132;
    site.red_inside_min = 0.15;
    for (bool left : {false, true}) {
      const int origin = left ? 0 : 470;
      const int width = left ? 850 : real.cols - origin;
      const auto part = FieldLocator(site).update(real(cv::Rect(origin, 0, width, real.rows)));
      checkHalf(part, left);
      if (part.split_line.size() != 2) {continue;}
      for (const cv::Point reference : {cv::Point(649, 195), cv::Point(678, 290)}) {
        const auto & a = part.split_line[0];
        const auto & b = part.split_line[1];
        const double y = double(reference.y) * site.proc_height / real.rows;
        const double x = a.x + (b.x - a.x) * (y - a.y) / (b.y - a.y);
        CHECK(std::abs(origin + x * width / site.proc_width - reference.x) < 7.0);
      }
    }
  }
  return finishTests("field zone availability");
}

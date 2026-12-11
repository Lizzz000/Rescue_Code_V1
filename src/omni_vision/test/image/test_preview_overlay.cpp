#include "check.hpp"
#include "node/preview_overlay.hpp"

namespace {

geometry_msgs::msg::Point32 point(float x, float y)
{
  geometry_msgs::msg::Point32 value;
  value.x = x;
  value.y = y;
  return value;
}

void detectionBoxes()
{
  Group group("preview preserves aspect ratio and paints the detection box at its scaled position");
  const cv::Mat source(1080, 1920, CV_8UC3, cv::Scalar::all(16));
  SegDetection detection;
  detection.bbox = {200, 240, 180, 120};
  detection.class_name = "green";
  detection.confidence = 0.92f;
  const auto bytes = vision_ros::encodePreview(source, std::vector<SegDetection>{detection});
  const auto image = cv::imdecode(bytes, cv::IMREAD_COLOR);
  CHECK(image.size() == cv::Size(960, 540));
  if (image.size() != cv::Size(960, 540)) {return;}
  CHECK(image.at<cv::Vec3b>(145, 100)[1] > 130);
  CHECK(image.at<cv::Vec3b>(145, 145)[1] < 40);
  CHECK(source.at<cv::Vec3b>(290, 200)[1] == 16);
}

void fieldRegions()
{
  Group group("preview draws only committed regions and permits an independent half center");
  const cv::Mat source(360, 640, CV_8UC3, cv::Scalar::all(16));
  omni_interfaces::msg::FieldObservation field;
  field.valid = true;
  field.left_region = {point(0.1f, 0.2f), point(0.5f, 0.2f),
    point(0.5f, 0.8f), point(0.1f, 0.8f)};
  field.left_center.valid = true;
  field.left_center.x = 0.30;
  field.left_center.y = 0.50;
  field.split_line = {point(0.5f, 0.2f), point(0.5f, 0.8f)};

  const auto candidate = cv::imdecode(vision_ros::encodePreview(source, field), cv::IMREAD_COLOR);
  CHECK(candidate.size() == source.size());
  if (candidate.size() != source.size()) {return;}
  CHECK(candidate.at<cv::Vec3b>(180, 192)[1] < 40);

  field.committed = true;
  const auto measured = cv::imdecode(vision_ros::encodePreview(source, field), cv::IMREAD_COLOR);
  CHECK(measured.size() == source.size());
  if (measured.size() != source.size()) {return;}
  CHECK(measured.at<cv::Vec3b>(180, 192)[1] > 150);
  CHECK(measured.at<cv::Vec3b>(225, 320)[1] > 150);
  CHECK(measured.at<cv::Vec3b>(180, 480)[1] < 40);
}

}  // namespace

int main()
{
  detectionBoxes();
  fieldRegions();
  return finishTests("vision preview overlay");
}

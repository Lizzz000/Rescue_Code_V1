#include "check.hpp"
#include "node/image_message.hpp"

#include <stdexcept>
#include <vector>

namespace
{
void imagePacking()
{
  Group group("BGR publisher layout and padded ROI");
  std_msgs::msg::Header header;
  header.frame_id = "camera_optical";
  header.stamp.sec = 42;

  cv::Mat padded(2, 2, CV_8UC3, cv::Scalar(99, 0, 99));
  padded.at<cv::Vec3b>(0, 0) = {10, 20, 30};
  padded.at<cv::Vec3b>(1, 0) = {40, 50, 60};
  const cv::Mat roi = padded.col(0);
  const std::vector<std::uint8_t> expected{10, 20, 30, 40, 50, 60};
  const auto packed = vision_ros::makeBgrImageMessage(roi, header);
  CHECK(!roi.isContinuous());
  CHECK(packed->height == 2 && packed->width == 1 && packed->step == 3);
  CHECK(packed->encoding == "bgr8" && packed->is_bigendian == 0);
  CHECK(packed->data == expected);
  CHECK(packed->header.frame_id == "camera_optical" && packed->header.stamp.sec == 42);
  CHECK(vision_ros::makeBgrImageMessage(roi.clone(), header)->data == expected);
}

void labelPacking()
{
  Group group("mono8 publisher retains label bytes");
  cv::Mat source(2, 3, CV_8UC1, cv::Scalar(99));
  source.at<std::uint8_t>(0, 0) = 0;
  source.at<std::uint8_t>(0, 1) = 1;
  source.at<std::uint8_t>(1, 0) = 128;
  source.at<std::uint8_t>(1, 1) = 255;
  sensor_msgs::msg::Image packed;
  vision_ros::detail::packPixels(source.colRange(0, 2), packed);
  CHECK(packed.height == 2 && packed.width == 2 && packed.step == 2);
  CHECK((packed.data == std::vector<std::uint8_t>{0, 1, 128, 255}));
}

void invalidImage()
{
  Group group("invalid BGR publisher input");
  for (const cv::Mat & input : {cv::Mat{}, cv::Mat(1, 1, CV_8UC1)}) {
    bool rejected = false;
    try {
      vision_ros::makeBgrImageMessage(input, std_msgs::msg::Header{});
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    CHECK(rejected);
  }
}
}  // namespace

int main()
{
  imagePacking();
  labelPacking();
  invalidImage();
  return finishTests("ROS image publisher layout");
}

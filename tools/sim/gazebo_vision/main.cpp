// 仿真只替换图像来源和推理后端。检测框、场地识别和 ROS 转换复用实车源码。
#include "node/field_parameters.hpp"
#include "node/field_ros_convert.hpp"
#include "node/seg_ros_convert.hpp"
#include "yolo/postprocess.hpp"
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <omni_interfaces/msg/vision_task_state.hpp>
#include <onnxruntime_cxx_api.h>
#include <opencv2/dnn.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <fstream>
#include <iomanip>
#include <mutex>

using Task = omni_interfaces::msg::VisionTaskState;
using Image = gz::msgs::Image;
using Field = omni_interfaces::msg::FieldObservation;
using Detections = vision_msgs::msg::Detection2DArray;

class CargoModel
{
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "rescue"};
  Ort::Session session_{nullptr};
  SegPostprocessor decoder_;
  SegOptions options_;
  cv::Size size_;
  std::vector<int64_t> shape_;
  std::string input_name_, output_name_;

public:
  CargoModel(const char * path, rclcpp::Node & node)
  {
    Ort::SessionOptions settings;
    settings.SetIntraOpNumThreads(6);
    settings.AddConfigEntry("session.intra_op.allow_spinning", "0");
    session_ = Ort::Session(env_, path, settings);
    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_.GetInputNameAllocated(0, allocator).get();
    output_name_ = session_.GetOutputNameAllocated(0, allocator).get();
    shape_ = session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    const auto out = session_.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (shape_.size()!=4 || shape_[0]!=1 || shape_[1]!=3 || shape_[2]<=0 || shape_[3]<=0 ||
      out.size()!=3 || out[0]!=1 || out[1]!=300 || out[2]!=38) {
      throw std::runtime_error("需要静态输入的 YOLO26-seg 端到端模型 [1,300,38]");
    }
    size_ = cv::Size(shape_[3], shape_[2]);
    options_.conf_threshold = node.declare_parameter("conf_threshold_seg", 0.25);
    options_.iou_threshold = node.declare_parameter("nms_threshold", 0.7);
    options_.want_label_mask = false;
  }

  std::vector<SegDetection> detect(const cv::Mat & frame)
  {
    const auto lb = letterboxFor(frame.size(), size_);
    cv::Mat padded(size_, CV_8UC3, cv::Scalar::all(114));
    cv::resize(frame, padded(cv::Rect(lb.pad_left, lb.pad_top, lb.new_w, lb.new_h)),
      cv::Size(lb.new_w, lb.new_h));
    auto blob = cv::dnn::blobFromImage(padded, 1.0 / 255, size_, {}, true);
    auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto input = Ort::Value::CreateTensor<float>(memory, blob.ptr<float>(), blob.total(),
      shape_.data(), shape_.size());
    const char * name = input_name_.c_str();
    const char * output = output_name_.c_str();
    auto tensors = session_.Run(Ort::RunOptions{nullptr}, &name, &input, 1, &output, 1);
    SegOutputView view;
    view.detections = tensors[0].GetTensorData<float>();
    view.rows = 300;
    view.features = 38;
    view.end_to_end = true;
    view.image_size = frame.size();
    view.input_size = size_;
    view.gain = lb.scale;
    view.pad_x = lb.pad_left;
    view.pad_y = lb.pad_top;
    cv::Mat unused;
    return decoder_.run(view, options_, {}, unused);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  if (argc < 3) {throw std::runtime_error("gazebo_vision MODEL.onnx LOG_DIR");}
  cv::setNumThreads(2);
  auto node = std::make_shared<rclcpp::Node>("detect_node");
  rescue::declareRequired<int>(*node, "camera_width");
  rescue::declareRequired<int>(*node, "camera_height");
  declareFieldParameters(*node);
  const auto config = readFieldParameters(*node);
  FieldLocator field(config);
  CargoModel model(argv[1], *node);
  const std::string dir = std::string(argv[2]) + "/";
  std::ofstream log(dir + "camera.csv");
  log << "frame,stamp,task,result,ms\n";
  auto seg_pub = node->create_publisher<Detections>("~/seg/detections", rclcpp::SensorDataQoS());
  auto field_pub = node->create_publisher<Field>("~/field/results", rclcpp::SensorDataQoS());
  std::string task;
  std::mutex mutex;
  cv::Mat latest;
  rclcpp::Time stamp;
  auto mode = node->create_subscription<Task>("~/active_task",
    rclcpp::QoS(1).reliable().transient_local(), [&](Task::ConstSharedPtr msg) {
      if (task == msg->task) {return;}
      task = msg->task;
      field.reset();
      std::lock_guard<std::mutex> lock(mutex);
      latest.release();
    });

  gz::transport::Node camera;
  std::function<void(const Image &)> receive = [&](const Image & image) {
    if (image.pixel_format_type()!=gz::msgs::PixelFormatType::RGB_INT8) {return;}
    cv::Mat rgb(image.height(), image.width(), CV_8UC3,
      const_cast<char *>(image.data().data()), image.step());
    std::lock_guard<std::mutex> lock(mutex);
    cv::cvtColor(rgb, latest, cv::COLOR_RGB2BGR);
    stamp = node->now();
  };
  if (!camera.Subscribe("/rescue/camera", receive)) {return 1;}
  int count = 0;
  auto timer = node->create_wall_timer(std::chrono::milliseconds(3), [&]() {
    if (task.empty()) {return;}
    cv::Mat frame;
    std_msgs::msg::Header header;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (latest.empty()) {return;}
      frame = std::move(latest);
      header.stamp = stamp;
    }
    header.frame_id = "camera_optical_frame";
    const auto start = node->now();
    const bool save = (++count % 10 == 1);
    log << count << ',' << rclcpp::Time(header.stamp).nanoseconds() << ',' << task << ',';
    if (task == Task::TASK_FIELD) {
      const auto result = field.update(frame);
      auto msg = toFieldObservation(result, config, frame.size(), header);
      field_pub->publish(msg);
      log << std::quoted(std::to_string(msg.valid) + ':' + std::to_string(msg.left_center.valid)
          + ':' + std::to_string(msg.right_center.valid) + ':' + msg.reason);
    } else {
      auto detections = model.detect(frame);
      seg_pub->publish(toDetection2DArray(detections, header));
      for (const auto & d : detections) {
        log << d.class_id << ':' << d.confidence << ':' << d.bbox.x << ':' << d.bbox.y
            << ':' << d.bbox.width << ':' << d.bbox.height << ' ';
      }
    }
    log << ',' << (node->now() - start).seconds()*1000 << std::endl;
    if (save) {cv::imwrite(dir + task + "_" + std::to_string(count) + ".jpg", frame);}
  });
  rclcpp::spin(node);
  camera.Unsubscribe("/rescue/camera");
  rclcpp::shutdown();
}

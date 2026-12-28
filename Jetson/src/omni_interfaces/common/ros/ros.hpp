#pragma once
#include <omni_interfaces/common/core/cargo.hpp>
#include <omni_interfaces/common/core/recognition.hpp>
#include <omni_interfaces/common/core/frame_gate.hpp>
#include <omni_interfaces/common/core/polygon.hpp>
#include <omni_interfaces/common/core/camera_projection.hpp>
// ---- 识别 ROS 边界 ----
// 职责：把 ROS 消息转成纯值，不代替业务准入。
// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <builtin_interfaces/msg/time.hpp>
#include <omni_interfaces/msg/mission_status.hpp>
#include <vision_msgs/msg/bounding_box2_d.hpp>
#include <vision_msgs/msg/object_hypothesis.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

// 接收端共用的 ROS 无状态校验；框与类别委托纯值层，阶段截止和超时历史由各节点持有。
struct RecognitionValidation
{
  // 状态 13 已停用，保留既有故障状态编号。
  // 接收者必须在推进自己的状态水位前调用，避免非法新状态挡住合法旧状态。
  static bool missionStatusEnums(const omni_interfaces::msg::MissionStatus & value) noexcept
  {
    using MissionStatus = omni_interfaces::msg::MissionStatus;
    return (value.state <= MissionStatus::STATE_RETURN_TO_CENTER ||
           value.state == MissionStatus::STATE_FAULT_RECOVERY) &&
           value.trip_phase <= MissionStatus::TRIP_SUBSEQUENT &&
           value.drop_side <= MissionStatus::DROP_RIGHT;
  }

  static bool sourceTime(
    const builtin_interfaces::msg::Time & value, std::int64_t now_ns, std::int64_t & ns)
  {
    // ns 是源端 ROS 时间的纳秒值；这里只拒绝零、未来和畸形时间，不判断节点自己的超时。
    // 仅在返回 true 时使用 ns；now_ns 必须来自同一 ROS 时钟，不能传 steady_clock 的绝对时间。
    if (value.sec < 0 || value.nanosec >= 1000000000u) {return false;}
    ns = static_cast<std::int64_t>(value.sec) * 1000000000LL + value.nanosec;
    return ns > 0 && ns <= now_ns;
  }

  static bool axisAlignedBox(const vision_msgs::msg::BoundingBox2D & box)
  {
    return RecognitionValueValidation::axisAlignedBox(
      {box.center.position.x, box.center.position.y, box.size_x, box.size_y, box.center.theta});
  }
};

// 将 ROS 识别输入逐项转换为纯值；保留输入顺序，转换不代替业务准入。
struct RecognitionRosConversion
{
  // 只提取核心需要的字段，保留缺失假设和输入位置，由具体算法判断有效性。
  static RecognitionDetection detection(
    const vision_msgs::msg::Detection2D & input, std::size_t index = 0)
  {
    RecognitionDetection result;
    result.id = input.id;
    result.input_index = index;
    const auto & box = input.bbox;
    result.box = {box.center.position.x, box.center.position.y,
      box.size_x, box.size_y, box.center.theta};
    // 核心只使用第一条假设；完整 results 和 pose 仍留在原 ROS 消息，选择转发时不会丢失。
    if (!input.results.empty()) {
      const auto & first = input.results.front().hypothesis;
      result.hypothesis = RecognitionHypothesis{first.class_id, first.score};
    }
    return result;
  }

  // 不校验整帧或去重 ID；每项保留原始索引，包括非法框，由 ROI、跟踪、选择核心处理。
  static RecognitionDetections detections(const vision_msgs::msg::Detection2DArray & input)
  {
    RecognitionDetections result;
    result.reserve(input.detections.size());
    for (std::size_t i = 0; i < input.detections.size(); ++i) {
      result.push_back(detection(input.detections[i], i));
    }
    return result;
  }
};

// ---- 运行参数 ----
// 职责：缺参即配置错误，不在节点里另存默认值。
// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0

#include <stdexcept>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace rescue
{
// 配置错误与设备/运行故障分开报告，入口在创建业务资源前拒绝不完整参数。
class ConfigurationError : public std::invalid_argument
{
public:
  using std::invalid_argument::invalid_argument;
};

// 生产值只能由统一配置提供；不在节点声明中维护另一套数字默认值。
template<class T, class NodeT>
T declareRequired(
  NodeT & node, const char * name,
  const rcl_interfaces::msg::ParameterDescriptor & descriptor =
    rcl_interfaces::msg::ParameterDescriptor{})
{
  // 类型由模板固定，值取 ROS override；未提供值或类型不符均转为可定位的配置错误。
  // 这里只声明单项参数，不代替统一装配层的范围、路径与跨节点连接校验。
  try {
    if (node.has_parameter(name)) {
      T value{};
      if (node.get_parameter(name, value)) {
        return value;
      }
      throw std::runtime_error("parameter exists with incompatible type");
    }
    return node.template declare_parameter<T>(name, descriptor);
  } catch (const std::exception & error) {
    throw ConfigurationError(std::string("required parameter '") + name + "': " + error.what());
  }
}

// 选块器与任务控制器必须使用同一组内外参和夹口尺寸。
template<class NodeT>
void declarePickupGeometry(
  NodeT & node, CameraProjection & camera, GripperRegion & gripper, NormalizedRoi & roi,
  const rcl_interfaces::msg::ParameterDescriptor & descriptor =
    rcl_interfaces::msg::ParameterDescriptor{})
{
  roi.x = declareRequired<double>(node, "roi_x", descriptor);
  roi.y = declareRequired<double>(node, "roi_y", descriptor);
  roi.width = declareRequired<double>(node, "roi_w", descriptor);
  roi.height = declareRequired<double>(node, "roi_h", descriptor);
  camera.fx_px = declareRequired<double>(node, "camera_fx_px", descriptor);
  camera.fy_px = declareRequired<double>(node, "camera_fy_px", descriptor);
  camera.cx_px = declareRequired<double>(node, "camera_cx_px", descriptor);
  camera.cy_px = declareRequired<double>(node, "camera_cy_px", descriptor);
  camera.x_m = declareRequired<double>(node, "camera_x_m", descriptor);
  camera.y_m = declareRequired<double>(node, "camera_y_m", descriptor);
  camera.z_m = declareRequired<double>(node, "camera_z_m", descriptor);
  camera.pitch_rad = declareRequired<double>(node, "camera_pitch_rad", descriptor);
  camera.plane_z_m = declareRequired<double>(node, "cargo_center_height_m", descriptor);
  gripper.x_min_m = declareRequired<double>(node, "gripper_roi_x_min_m", descriptor);
  gripper.x_max_m = declareRequired<double>(node, "gripper_roi_x_max_m", descriptor);
  gripper.half_width_m = declareRequired<double>(node, "gripper_roi_half_width_m", descriptor);
}

namespace qos
{
// 进程内订阅可能也已被 DDS 发现，取较大值避免重复计数。
template<class Publisher>
std::size_t subscriberCount(const Publisher & publisher)
{
  return publisher ? std::max(publisher->get_subscription_count(),
    publisher->get_intra_process_subscription_count()) : 0;
}

template<class Publisher>
bool hasSubscribers(const Publisher & publisher)
{
  return publisher && publisher->is_activated() && subscriberCount(publisher) > 0;
}

inline rclcpp::QoS transientLocalQos(std::size_t depth = 1)
{
  return rclcpp::QoS(depth).reliable().transient_local();
}

inline rclcpp::QoS sensorDataQos(std::size_t depth = 1)
{
  return rclcpp::SensorDataQoS().keep_last(depth);
}

inline rclcpp::PublisherOptions noIntraProcessPubOptions()
{
  rclcpp::PublisherOptions opts;
  opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  return opts;
}

inline rclcpp::SubscriptionOptions noIntraProcessSubOptions()
{
  rclcpp::SubscriptionOptions opts;
  opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
  return opts;
}
}  // namespace qos
}  // namespace rescue

// ---- 运行入口 ----
// 职责：按角色启动单个节点，不创建业务线程。
// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0

#include <csignal>
#include <exception>
#include <initializer_list>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/exceptions/exceptions.hpp>
#include <rclcpp/contexts/default_context.hpp>

namespace rescue
{
// 角色表只保存名称和真实入口函数；分发本身不创建 ROS 节点或业务线程。
struct RuntimeRole
{
  const char * name;
  int (*run)(int, char **);
};

struct LifecycleRole
{
  const char * name;
  int (*run)(int, char **, bool managed);
};

// SIGINT 可在节点已加入 ROS 图、但仍创建服务时关闭 context。
// context 已停止时接受 NOT_INIT，其他 ROS 故障仍失败。
inline bool isShutdownContextError(const rclcpp::exceptions::RCLError & error)
{
  if (rclcpp::ok()) {return false;}
  return error.ret == RCL_RET_NOT_INIT;
}

// 独立角色沿用一个单线程执行器；节点先析构，再最终关闭ROS上下文。
template<class Node>
int runNodeRole(int argc, char ** argv)
{
  // 退出码：0 正常/认可的信号停止，2 配置错误，1 其他运行异常。
  int result = 0;
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Node>();
    if (rclcpp::ok()) {rclcpp::spin(node);}
  } catch (const ConfigurationError & error) {
    std::cerr << "configuration: " << error.what() << '\n';
    result = 2;
  } catch (const rclcpp::exceptions::RCLError & error) {
    if (!isShutdownContextError(error)) {
      std::cerr << "runtime ROS failure: " << error.what() << '\n';
      result = 1;
    }
  } catch (const std::exception & error) {
    std::cerr << "runtime failure: " << error.what() << '\n';
    result = 1;
  } catch (...) {
    std::cerr << "runtime failure\n";
    result = 1;
  }
  // 信号可先关闭上下文。仍需调用全局 shutdown，等待 ROS 信号线程退出。
  rclcpp::shutdown();
  return result;
}

// Jazzy LifecycleNode 独立入口：--managed 保持 unconfigured 由 lifecycle_manager 编排；
// 否则自动 configure + activate，退出前自动 deactivate + cleanup。
template<class LifecycleNodeT>
int runLifecycleRole(int argc, char ** argv, bool managed = false)
{
  int result = 0;
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LifecycleNodeT>();
    if (!managed) {
      const auto configured = node->configure();
      if (configured.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
        std::cerr << "configuration: lifecycle configure failed for " << node->get_name() << '\n';
        result = 2;
      } else if (node->activate().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        std::cerr << "runtime: lifecycle activate failed for " << node->get_name() << '\n';
        result = 1;
      }
    }
    // 失败和正常退出共用下方的状态检查，离开 try 后先析构节点再关闭 ROS。
    if (result == 0 && rclcpp::ok()) {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(node->get_node_base_interface());
      executor.spin();
    }
    // SIGINT 会先使 ROS 上下文失效，此时由析构函数停车和释放资源，不能再发布状态转换。
    if (rclcpp::ok() &&
      node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
    {
      node->deactivate();
    }
    if (rclcpp::ok() &&
      node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
    {
      node->cleanup();
    }
  } catch (const ConfigurationError & error) {
    std::cerr << "configuration: " << error.what() << '\n';
    result = 2;
  } catch (const rclcpp::exceptions::RCLError & error) {
    if (!isShutdownContextError(error)) {
      std::cerr << "runtime ROS failure: " << error.what() << '\n';
      result = 1;
    }
  } catch (const std::exception & error) {
    std::cerr << "runtime failure: " << error.what() << '\n';
    result = 1;
  } catch (...) {
    std::cerr << "runtime failure\n";
    result = 1;
  }
  // SIGTERM 后 ok() 已为 false，不能跳过全局信号线程的回收。
  rclcpp::shutdown();
  return result;
}

// 独立 LifecycleNode 可执行文件入口：在 --ros-args 之前剥离 --managed 并恢复信号默认行为。
template<class LifecycleNodeT>
int runStandaloneLifecycleNode(int argc, char ** argv)
{
  bool managed = false;
  bool ros_section = false;
  std::vector<char *> ros_arguments;
  if (argc > 0) {ros_arguments.push_back(argv[0]);}
  for (int i = 1; i < argc; ++i) {
    const std::string argument(argv[i]);
    if (argument == "--ros-args") {ros_section = true;}
    if (!ros_section && (argument == "-h" || argument == "--help")) {
      std::cout << "Usage: " << argv[0] << " [--managed] [--ros-args ...]\n";
      return 0;
    }
    if (!ros_section && argument == "--managed") {
      managed = true;
    } else if (ros_section) {
      ros_arguments.push_back(argv[i]);
    } else {
      std::cerr << "Unknown argument: " << argument << '\n';
      return 2;
    }
  }
  std::signal(SIGINT, SIG_DFL);
  std::signal(SIGTERM, SIG_DFL);
  ros_arguments.push_back(nullptr);
  return runLifecycleRole<LifecycleNodeT>(
    static_cast<int>(ros_arguments.size() - 1), ros_arguments.data(), managed);
}

// --role属于程序，--ros-args之后完整交给ROS；不提供旧可执行名称或隐式角色。
inline int dispatchRuntime(int argc, char ** argv, std::initializer_list<RuntimeRole> roles)
{
  std::string selected;
  // 借用 argv 指针，仅删除程序自己的 --role 参数；调用真实入口期间原 argv 仍有效。
  std::vector<char *> ros_arguments;
  if (argc > 0) {ros_arguments.push_back(argv[0]);}
  bool ros_section = false;
  bool seen_role = false;
  for (int i = 1; i < argc; ++i) {
    const std::string argument(argv[i]);
    if (argument == "--ros-args") {ros_section = true;}
    if (!ros_section && argument == "--role") {
      if (seen_role || i + 1 >= argc) {
        std::cerr << "configuration: --role must occur once with a value\n";
        return 2;
      }
      seen_role = true;
      selected = argv[++i];
    } else if (!ros_section && argument == "--help") {
      std::cout << "Required: --role <";
      const char * separator = "";
      for (const auto & role : roles) {
        std::cout << separator << role.name;
        separator = "|";
      }
      std::cout << "> [--ros-args ...]\n";
      return 0;
    } else if (!ros_section) {
      std::cerr << "configuration: unknown runtime argument '" << argument << "'\n";
      return 2;
    } else {
      ros_arguments.push_back(argv[i]);
    }
  }
  if (selected.empty()) {
    std::cerr << "configuration: --role is required\n";
    return 2;
  }
  for (const auto & role : roles) {
    if (selected == role.name) {
      // nohup等父级可能忽略SIGINT；进入ROS前恢复，随后由ROS登记自己的停止处理。
      std::signal(SIGINT, SIG_DFL);
      std::signal(SIGTERM, SIG_DFL);
      // 保留 argv[argc] 的空指针约定；角色拒绝发生在这一初始化边界之前。
      ros_arguments.push_back(nullptr);
      return role.run(static_cast<int>(ros_arguments.size() - 1), ros_arguments.data());
    }
  }
  std::cerr << "configuration: unsupported --role '" << selected << "'\n";
  return 2;
}

// 支持 --role <name> [--managed] [--ros-args ...] 的生命周期入口分发。
inline int dispatchLifecycleRuntime(
  int argc, char ** argv, std::initializer_list<LifecycleRole> roles)
{
  std::string selected;
  bool managed = false;
  std::vector<char *> ros_arguments;
  if (argc > 0) {ros_arguments.push_back(argv[0]);}
  bool ros_section = false;
  bool seen_role = false;
  for (int i = 1; i < argc; ++i) {
    const std::string argument(argv[i]);
    if (argument == "--ros-args") {ros_section = true;}
    if (!ros_section && argument == "--role") {
      if (seen_role || i + 1 >= argc) {
        std::cerr << "configuration: --role must occur once with a value\n";
        return 2;
      }
      seen_role = true;
      selected = argv[++i];
    } else if (!ros_section && argument == "--managed") {
      managed = true;
    } else if (!ros_section && argument == "--help") {
      std::cout << "Required: --role <";
      const char * separator = "";
      for (const auto & role : roles) {
        std::cout << separator << role.name;
        separator = "|";
      }
      std::cout << "> [--managed] [--ros-args ...]\n";
      return 0;
    } else if (!ros_section) {
      std::cerr << "configuration: unknown runtime argument '" << argument << "'\n";
      return 2;
    } else {
      ros_arguments.push_back(argv[i]);
    }
  }
  if (selected.empty()) {
    std::cerr << "configuration: --role is required\n";
    return 2;
  }
  for (const auto & role : roles) {
    if (selected == role.name) {
      std::signal(SIGINT, SIG_DFL);
      std::signal(SIGTERM, SIG_DFL);
      ros_arguments.push_back(nullptr);
      return role.run(static_cast<int>(ros_arguments.size() - 1), ros_arguments.data(), managed);
    }
  }
  std::cerr << "configuration: unsupported --role '" << selected << "'\n";
  return 2;
}
}  // namespace rescue

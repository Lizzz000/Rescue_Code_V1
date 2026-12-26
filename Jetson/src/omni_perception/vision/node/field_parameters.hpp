#pragma once
// 检测节点读取场地参数。纯几何仍在 field/，不在这里。

#include "field/field.hpp"

// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0
// ROS 适配只维护字段名和类型；默认值来自统一配置，纯场地核心不读取配置文件。
#include <omni_interfaces/common/ros/ros.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

// 字段清单在 field/field.hpp 的 VISION_FIELD_PARAMETERS；这里只定义声明和读取。

template<class NodeT>
inline void declareFieldParameters(NodeT & node)
{
#define DECLARE_FIELD(kind, name) rescue::declareRequired<kind>(node, "field." #name);
  VISION_FIELD_PARAMETERS(DECLARE_FIELD)
#undef DECLARE_FIELD
  for (const char * key : {"camera_fx_px", "camera_fy_px", "camera_cx_px", "camera_cy_px",
    "camera_z_m", "camera_pitch_rad"}) {rescue::declareRequired<double>(node, key);}
}

// 先检查 ROS int64 的表示范围，再收窄到纯值核心的 int。
template<class NodeT>
inline int fieldInteger(const NodeT & node, const char * key)
{
  const auto value = node.get_parameter(key).as_int();
  if (value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max()) {
    throw rescue::ConfigurationError(std::string(key) + " exceeds the field integer range");
  }
  return static_cast<int>(value);
}

template<class NodeT>
inline int fieldValue(const NodeT & node, const char * key, int *)
{return fieldInteger(node, key);}

template<class NodeT>
inline double fieldValue(const NodeT & node, const char * key, double *)
{return node.get_parameter(key).as_double();}

template<class NodeT>
inline bool fieldValue(const NodeT & node, const char * key, bool *)
{return node.get_parameter(key).as_bool();}

// 先完成所有有类型的赋值，再统一校验跨字段关系；错误转换为配置异常，阻止资源启动。
template<class NodeT>
inline FieldConfig readFieldParameters(const NodeT & node)
{
  FieldConfig config;
#define READ_FIELD(kind, name) config.name = fieldValue(node, "field." #name, static_cast<kind *>(nullptr));
  VISION_FIELD_PARAMETERS(READ_FIELD)
#undef READ_FIELD
  auto & camera = config.camera.emplace();
  camera.image_width_px = fieldInteger(node, "camera_width");
  camera.image_height_px = fieldInteger(node, "camera_height");
  camera.fx_px = node.get_parameter("camera_fx_px").as_double();
  camera.fy_px = node.get_parameter("camera_fy_px").as_double();
  camera.cx_px = node.get_parameter("camera_cx_px").as_double();
  camera.cy_px = node.get_parameter("camera_cy_px").as_double();
  camera.z_m = node.get_parameter("camera_z_m").as_double();
  camera.pitch_rad = node.get_parameter("camera_pitch_rad").as_double();
  // 地面向量仅用相对位置，原点取相机正下方。
  camera.x_m = camera.y_m = 0.0;
  if (camera.image_width_px <= 0 || camera.image_height_px <= 0 ||
    !std::isfinite(camera.fx_px) || !std::isfinite(camera.fy_px) ||
    !std::isfinite(camera.cx_px) || !std::isfinite(camera.cy_px) ||
    !std::isfinite(camera.z_m) || !std::isfinite(camera.pitch_rad) ||
    !(camera.fx_px > 0 && camera.fy_px > 0 && camera.z_m > 0))
  {
    throw rescue::ConfigurationError("field projection requires image dimensions, focal lengths and height");
  }
  try {
    validateFieldConfig(config);
  } catch (const std::invalid_argument & error) {
    throw rescue::ConfigurationError(std::string("invalid field parameters: ") + error.what());
  }
  return config;
}

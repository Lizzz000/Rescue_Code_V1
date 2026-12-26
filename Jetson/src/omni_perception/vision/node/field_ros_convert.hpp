#pragma once
// 把场地结果收成 ROS 消息。

#include "field/field.hpp"

// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0
// 场地定位结果到对外 ROS 消息的转换边界：FieldResult -> FieldObservation 的映射与坐标换算。
// 原始输入尺寸用于确定自动处理高度，header 由调用者原样提供。


#include <omni_interfaces/msg/field_observation.hpp>
#include <omni_interfaces/common/core/polygon.hpp>
#include <omni_interfaces/common/core/projective_center.hpp>
#include <std_msgs/msg/header.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/core.hpp>

// 定位器给出本帧独立确认的区域；适配层统一换成与画面分辨率无关的坐标。
inline omni_interfaces::msg::FieldObservation toFieldObservation(
  const FieldResult & r, const FieldConfig & c,
  const cv::Size & original, const std_msgs::msg::Header & header)
{
  omni_interfaces::msg::FieldObservation m;
  // 即使本帧几何全部缺失，也保留源时间和诊断字段。
  m.header = header;
  m.state = r.state; m.quality = r.quality; m.reason = r.reason;
  m.hold_reason = r.hold_reason;
  m.bev_width = r.bev.cols; m.bev_height = r.bev.rows;
  m.split_x = r.split_x; m.split_measured = r.split_measured;
  m.split_suspect = r.split_suspect; m.split_confidence = r.split_conf;
  m.red_ratio = r.red_ratio; m.score = r.score.total; m.jump_ratio = r.jump_ratio;
  m.measured_edges = static_cast<uint8_t>(std::clamp(r.measured_edges, 0, 4));
  for (int i = 0; i < 4; ++i) {
    m.edge_states[i] = static_cast<uint8_t>(r.edge_state[i]);
  }
  if (original.width <= 0 || original.height <= 0 || c.proc_width <= 0) {return m;}
  const int ph = c.proc_height > 0 ? c.proc_height :
    static_cast<int>(std::lround(original.height * double(c.proc_width) / original.width));
  if (ph <= 0) {return m;}
  const double sx = 1.0 / c.proc_width;
  const double sy = 1.0 / ph;
  // 处理图和源画面按各轴映射，直接除以处理宽高等同于还原源像素后再归一化。
  auto convert = [&](const std::vector<cv::Point2f> & points) {
      decltype(m.corners) out;
      out.reserve(points.size());
      for (const auto & p : points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return decltype(out)();}
        geometry_msgs::msg::Point32 q;
        q.x = static_cast<float>(p.x * sx); q.y = static_cast<float>(p.y * sy);
        if (!std::isfinite(q.x) || !std::isfinite(q.y)) {return decltype(out)();}
        out.push_back(q);
      }
      return out;
    };
  if (r.candidate_corners.size() == 4) {m.candidate_corners = convert(r.candidate_corners);}
  if (!r.ok || !r.committed) {return m;}

  const auto convertQuad = [&](const std::vector<cv::Point2f> & points) {
      if (points.size() != 4) {return decltype(m.corners){};}
      auto quad = convert(points);
      if (!polygon_validation::convexQuad(quad)) {quad.clear();}
      return quad;
    };
  m.corners = convertQuad(r.corners);
  if (r.split_line.size() == 2) {
    const auto split = convert(r.split_line);
    if (split.size() == 2 && (split[0].x != split[1].x || split[0].y != split[1].y)) {
      m.left_region = convertQuad(r.left_region);
      m.right_region = convertQuad(r.right_region);
      if (!m.left_region.empty() || !m.right_region.empty()) {
        m.split_line = {split[0], split[1]};
      }
    }
  }
  const auto centerOf = [&](const auto & points) {
      omni_interfaces::msg::FieldCenter center;
      double x, y;
      // 先在处理图求交，再归一化，避免角点转成 Point32 后把边界中心舍入到画外。
      if (field_geometry::projectiveCenter(points, x, y) &&
        x >= 0.0 && x <= c.proc_width && y >= 0.0 && y <= ph) {
        center.valid = true;
        center.x = x / c.proc_width;
        center.y = y / ph;
      }
      return center;
    };
  if (!m.corners.empty()) {m.whole_center = centerOf(r.corners);}
  if (!m.left_region.empty()) {m.left_center = centerOf(r.left_region);}
  if (!m.right_region.empty()) {m.right_center = centerOf(r.right_region);}
  m.valid = !m.corners.empty() || !m.left_region.empty() || !m.right_region.empty();
  m.committed = m.valid;
  m.switched = m.valid && r.switched;
  return m;
}

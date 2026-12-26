#include "field/opencv/algorithm.hpp"
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

// 候选评分与准入。几何拟合在 outer_quad.cpp，鸟瞰黑带检测在 split_measure.cpp。

// ---- 候选证据、评分与准入 ----
// 边支持度、内部网格、外侧风险、几何与时序共同形成 CandidateScore；
// 硬门槛先决定资格，加权总分再用于排序。搜索、回退与切换共用准入判定。

namespace vision_field::detail {

// 阶段: 证据与评分 —— 分项硬门槛决定能否准入，total 负责加权排序并另有总分下限。
// 多特征评分同时保留边、颜色、几何和时序证据。

// 沿一条边均匀采样, 统计有多少采样点附近是紫色。
// 采样点在"边法线方向"上还会左右各偏移 ±r, ±r/2, 取命中即算 (等价于一个带状探测),
// 因为拟合出来的线是胶带外边缘, 胶带像素其实落在线的内侧 1~3px。
double supportAlongEdge(
  const cv::Mat & mask, const cv::Point2f & a, const cv::Point2f & b,
  int samples, int radius, int & hits)
{
  hits = 0;
  if (mask.empty() || samples <= 0) {return 0.0;}
  cv::Point2f d = b - a;
  const float len = std::sqrt(d.dot(d));
  if (len < 1e-6f) {return 0.0;}
  d *= 1.0f / len;
  const cv::Point2f n(-d.y, d.x);
  const float offs[5] = {0.f, -0.5f, 0.5f, -1.f, 1.f};
  for (int i = 0; i < samples; ++i) {
    const float t = samples == 1 ? 0.5f : static_cast<float>(i) / (samples - 1);
    bool hit = false;
    for (int k = 0; k < 5 && !hit; ++k) {
      const cv::Point2f p = a + (b - a) * t + n * (offs[k] * radius);
      const int x = cvRound(p.x), y = cvRound(p.y);
      if (x < 0 || y < 0 || x >= mask.cols || y >= mask.rows) {continue;}
      if (mask.at<uchar>(y, x) > 0) {hit = true;}
    }
    if (hit) {++hits;}
  }
  // 分母保留全部采样点，落在图像外的点视为无证据，不能靠裁剪缩小分母抬高边支持度。
  return static_cast<double>(hits) / samples;
}

// 四条边的紫色支持度 -> score.edge_support / score.purple / score.edges_ok
//
// 关键: 不能因为"某条边这一帧看不到"就把紫框证据拉到 0 —— 那正是要允许的情况。
// purple = 0.6 * 最强两条边的平均 + 0.4 * 四条边的平均
// (既奖励"确实测到的强边", 也保留"整体像不像场地"的信息)
void scoreEdges(
  const cv::Mat & purple_probe, const std::vector<cv::Point2f> & quad,
  const FieldConfig & cfg, CandidateScore & score)
{
  const int pairs[4][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};     // top,right,bottom,left
  const int r = std::max(1, cfg.edge_probe_radius);
  for (int i = 0; i < 4; ++i) {
    int hits = 0;
    score.edge_support[i] = supportAlongEdge(purple_probe, quad[pairs[i][0]], quad[pairs[i][1]],
                                                 cfg.edge_samples, r, hits);
  }
  score.edges_ok = 0;
  double sum = 0;
  for (int i = 0; i < 4; ++i) {
    if (score.edge_support[i] >= cfg.edge_support_min) {++score.edges_ok;}
    sum += score.edge_support[i];
  }
  double s[4];
  std::copy(score.edge_support, score.edge_support + 4, s);
  std::sort(s, s + 4, std::greater<double>());
  const double top2 = 0.5 * (s[0] + s[1]);
  score.top2_min = s[1];
  score.purple = 0.6 * top2 + 0.4 * (sum / 4.0);
}

namespace {

constexpr double kInset = 0.10;  // 往里收 10%，避开内沿混色。

// 每列只扣除从近边连续相连的紫墙。按深度分批投影，遇到非紫色或画外采样即结束该列。
std::vector<float> visibleGroundEnds(const cv::Mat & purple, const cv::Mat & to_image, int columns)
{
  constexpr int kWallSteps = 64;
  constexpr int kBatch = 8;
  std::vector<float> ends(columns, 0.0f);  // 全列都被紫墙覆盖时，可见深度为零。
  std::vector<int> active;
  active.reserve(columns);
  for (int x = 0; x < columns; ++x) {active.push_back(x);}
  std::vector<cv::Point2f> points;
  points.reserve(active.size() * kBatch);
  for (int depth = kWallSteps; depth >= 0 && !active.empty(); depth -= kBatch) {
    const int count = std::min(kBatch, depth + 1);
    points.clear();
    for (int x : active) {
      const float u = float(kInset + (1 - 2 * kInset) * (x + 0.5) / columns);
      for (int i = 0; i < count; ++i) {points.emplace_back(u, float(depth - i) / kWallSteps);}
    }
    cv::perspectiveTransform(points, points, to_image);
    std::size_t remaining = 0;
    for (std::size_t column = 0; column < active.size(); ++column) {
      const int x = active[column];
      int i = 0;
      for (; i < count; ++i) {
        const auto & point = points[column * count + i];
        const int px = cvRound(point.x), py = cvRound(point.y);
        if (px < 0 || py < 0 || px >= purple.cols || py >= purple.rows || !purple.at<uchar>(py, px)) {break;}
      }
      if (i == count) {
        active[remaining++] = x;
      } else {
        // 取最后一个紫色采样点的深度。近边本身缺色时保留整列地面。
        ends[x] = std::min(1.0f, float(depth - i + 1) / kWallSteps);
      }
    }
    active.resize(remaining);
  }
  return ends;
}

}  // namespace

// 内部颜色：默认红色（蓝色模式沿用 red 名称），配置网格（默认4×2）及总体采样占比。
// quad 是内沿地面四边形；网格按地面平面射影均分，远处的格子不会因透视被压扁。
// 总体比例衡量颜色覆盖率，cells_red 另约束分布；只在一角出现大片颜色不能替代多个合格格子。
double redInsideGrid(
  const cv::Mat & red, const cv::Mat & purple, const std::vector<cv::Point2f> & quad,
  const FieldConfig & cfg, int & cells_red, const cv::Mat & lab)
{
  cells_red = 0;
  const int cols = std::max(1, cfg.red_grid_cols), rows = std::max(1, cfg.red_grid_rows);
  constexpr int kSub = 8;          // 每格 8×8，远景可见地带较窄，避免少数采样行决定总覆盖率。
  const std::vector<cv::Point2f> square{{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  const cv::Mat to_image = cv::getPerspectiveTransform(square, quad);
  const auto visible_end = visibleGroundEnds(purple, to_image, cols * kSub);
  const bool occluded = std::any_of(visible_end.begin(), visible_end.end(), [](float end) {return end < 1.0f;});
  // 近墙遮挡补偿需要斜视证据：两侧向远处收敛，地面纵深也比按实物比例正视时短。
  // 近似正对的紫面板也可能带红条，此时仍从完整地面的中间 80% 实测总面积。
  const double near_width = cv::norm(quad[2] - quad[3]);
  const double far_width = cv::norm(quad[1] - quad[0]);
  const double width = (near_width + far_width) * 0.5;
  const double front_depth = width * (cfg.field_h_m - 2 * cfg.wall_thickness_m) /
    (cfg.field_w_m - 2 * cfg.wall_thickness_m);
  const double fit_uncertainty = 2 * std::max(1, cfg.edge_probe_radius);
  const bool converges = near_width > far_width + fit_uncertainty;
  const bool foreshortened = std::abs(cv::contourArea(quad)) < width * (front_depth - fit_uncertainty);
  const bool use_full_ground = occluded && !(converges && foreshortened);
  std::vector<cv::Point2f> full_ground;
  std::vector<cv::Point2f> unit;
  unit.reserve(static_cast<size_t>(cols * rows * kSub * kSub));
  if (use_full_ground) {full_ground.reserve(unit.capacity());}
  for (int gy = 0; gy < rows; ++gy) {
    for (int gx = 0; gx < cols; ++gx) {
      for (int sy = 0; sy < kSub; ++sy) {
        for (int sx = 0; sx < kSub; ++sx) {
          unit.emplace_back(
            static_cast<float>(kInset + (1 - 2 * kInset) * ((gx + (sx + 0.5) / kSub) / cols)),
            static_cast<float>(kInset + (1 - 2 * kInset) * ((gy + (sy + 0.5) / kSub) / rows)));
          if (use_full_ground) {full_ground.push_back(unit.back());}
          unit.back().y *= visible_end[gx * kSub + sx];
        }
      }
    }
  }
  std::vector<cv::Point2f> image;
  cv::perspectiveTransform(unit, image, to_image);
  if (use_full_ground) {cv::perspectiveTransform(full_ground, full_ground, to_image);}
  // 边缘留白相对于实际可见段。每列红色按可见段占整列地面的比例加权：
  // 近墙遮住大半时，既不裁掉剩余地面的大部分，也不把红色细带归一化成 100%。
  int total = 0;
  double hit = 0;
  const auto interior = HueSector::interior(cfg);
  const auto adjacent_to_seed = [&](int x, int y) {
    for (int row = std::max(0, y - 1); row <= std::min(red.rows - 1, y + 1); ++row) {
      const uchar * line = red.ptr<uchar>(row);
      for (int col = std::max(0, x - 1); col <= std::min(red.cols - 1, x + 1); ++col) {
        if (line[col]) {return true;}
      }
    }
    return false;
  };
  const auto original_colour = [&](int x, int y) {
    return !purple.at<uchar>(y, x) && interior.classify(lab.ptr<uchar>(y) + 3 * x);
  };
  // 3×3 开运算会切去低对比地面的锯齿边界。只沿原图中同一严格色相恢复两步八连通像素。
  const auto supported_colour = [&](int x, int y) {
    if (lab.empty() || !original_colour(x, y)) {return false;}
    if (adjacent_to_seed(x, y)) {return true;}
    for (int row = std::max(0, y - 1); row <= std::min(red.rows - 1, y + 1); ++row) {
      for (int col = std::max(0, x - 1); col <= std::min(red.cols - 1, x + 1); ++col) {
        if ((col != x || row != y) && original_colour(col, row) && adjacent_to_seed(col, row)) {return true;}
      }
    }
    return false;
  };
  for (size_t cell = 0; cell < image.size(); cell += kSub * kSub) {
    const size_t first_column = (cell / (kSub * kSub) % cols) * kSub;
    int cell_total = 0, cell_hit = 0;
    for (size_t k = cell; k < cell + kSub * kSub; ++k) {
      const int x = cvRound(image[k].x), y = cvRound(image[k].y);
      if (x < 0 || y < 0 || x >= red.cols || y >= red.rows) {continue;}
      ++cell_total;
      const float visible = visible_end[first_column + (k - cell) % kSub];
      if (visible > 0 && (red.at<uchar>(y, x) || supported_colour(x, y))) {
        ++cell_hit;
        hit += visible;
      }
    }
    total += cell_total;
    if (cell_total > 0 && static_cast<double>(cell_hit) / cell_total >= cfg.red_cell_min) {++cells_red;}
  }
  if (use_full_ground) {
    total = 0;
    hit = 0.0;
    for (const auto & point : full_ground) {
      const int x = cvRound(point.x), y = cvRound(point.y);
      if (x < 0 || y < 0 || x >= red.cols || y >= red.rows) {continue;}
      ++total;
      if (red.at<uchar>(y, x) || supported_colour(x, y)) {++hit;}
    }
  }
  return total > 0 ? hit / total : 0.0;
}

// 外部颜色: 按相对中心的比例外扩，在框线与外扩线的中线采样；不是固定像素宽的膨胀环。
double redOutsideRing(
  const cv::Mat & red, const std::vector<cv::Point2f> & quad,
  const FieldConfig & cfg)
{
  cv::Point2f c(0, 0);
  for (const auto & p : quad) {
    c += p;
  }
  c *= 0.25f;
  const double k = 1.0 + std::max(0.0, cfg.expand_frac);
  const int per_edge = std::max(4, cfg.edge_samples / 4);
  int total = 0, hit = 0;
  double worst_edge = 0;
  for (int e = 0; e < 4; ++e) {
    int edge_total = 0, edge_hit = 0;
    const cv::Point2f a = quad[e], b = quad[(e + 1) % 4];
    const cv::Point2f a2 = c + (a - c) * static_cast<float>(k);
    const cv::Point2f b2 = c + (b - c) * static_cast<float>(k);
    for (int i = 0; i < per_edge; ++i) {
      const float t = per_edge == 1 ? 0.5f : static_cast<float>(i) / (per_edge - 1);
            // 取框线与外扩线之间的中线
      const cv::Point2f pin = a + (b - a) * t;
      const cv::Point2f pout = a2 + (b2 - a2) * t;
      const cv::Point2f p = (pin + pout) * 0.5f;
      const int x = cvRound(p.x), y = cvRound(p.y);
      if (x < 0 || y < 0 || x >= red.cols || y >= red.rows) {continue;}
      ++total; ++edge_total;
      if (red.at<uchar>(y, x) > 0) {++hit; ++edge_hit;}
    }
    if (edge_total >= per_edge / 2) {
      worst_edge = std::max(worst_edge, double(edge_hit) / edge_total);
    }
  }
  // 单条假边穿过内部颜色也须被拒绝，不能被其余三条干净边的平均分掩盖。
  return total > 0 ? std::max(static_cast<double>(hit) / total, worst_edge / 3.0) : 0.0;
}

// 无紫色支持的边段累积明确的内外同色反证；遮挡不制造反证，也不抹掉段内已经出现的反证。
bool crossesInterior(
  const cv::Mat & interior, const cv::Mat & purple_probe,
  const std::vector<cv::Point2f> & quad, const FieldConfig & cfg)
{
  if (interior.empty() || interior.type() != CV_8U || quad.size() != 4 ||
    purple_probe.size() != interior.size() || purple_probe.type() != CV_8U) {return false;}
  const int samples = std::max(8, cfg.edge_samples);
  cv::Point2f center(0, 0);
  for (const auto & point : quad) {center += point;}
  center *= 0.25f;
  for (int edge = 0; edge < 4; ++edge) {
    int counterevidence = 0;
    const auto & a = quad[edge];
    const auto & b = quad[(edge + 1) % 4];
    const cv::Point2f direction = b - a;
    const double length = cv::norm(direction);
    if (length < 1e-6) {continue;}
    const cv::Point2f normal(-direction.y / length, direction.x / length);
    const float radius = float(std::max(1, cfg.edge_probe_radius));
    const cv::Rect bounds(0, 0, interior.cols, interior.rows);
    for (int i = 0; i < samples; ++i) {
      const float t = float(cfg.corner_exclude_frac +
        (1.0 - 2.0 * cfg.corner_exclude_frac) * (i + 0.5) / samples);
      const cv::Point2f boundary = a + t * (b - a);
      const cv::Point2f delta = (boundary - center) * float(std::max(0.02, cfg.expand_frac) * 0.5);
      const cv::Point pin = boundary - delta, pout = boundary + delta;
      // 紫色支持按本处采样点检查，不能让一端的胶带替中段切进场内的假边作证。
      bool purple = false;
      for (float offset : {0.f, -0.5f, 0.5f, -1.f, 1.f}) {
        const cv::Point sample = boundary + normal * (offset * radius);
        if (bounds.contains(sample) && purple_probe.at<uchar>(sample) != 0) {purple = true; break;}
      }
      // 本处紫边或画外端点终止该段；块体遮挡只是未知，不能把两侧已见的切红证据清零。
      if (purple || !bounds.contains(pin) || !bounds.contains(pout)) {
        counterevidence = 0;
      } else if (interior.at<uchar>(pin) != 0 && interior.at<uchar>(pout) != 0) {
        ++counterevidence;
        if (counterevidence > cfg.red_outside_max * samples) {return true;}
      }
    }
  }
  return false;
}

// 形状合理性 (0..1): 凸性 + 对边比例 + 面积
double geometryScore(
  const std::vector<cv::Point2f> & q, const cv::Size & sz,
  const FieldConfig & cfg)
{
  if (!isConvexQuad(q)) {return 0.0;}
  const double top = dist(q[0], q[1]), bottom = dist(q[3], q[2]);
  const double left = dist(q[0], q[3]), right = dist(q[1], q[2]);
  const double r1 = std::max(top, bottom) / std::max(std::min(top, bottom), 1e-6);
  const double r2 = std::max(left, right) / std::max(std::min(left, right), 1e-6);
  double s = 1.0;
  auto penalty = [&](double r) {
      if (r > cfg.quad_side_ratio_hi) {return 0.0;}
      if (r > cfg.quad_side_ratio_hi * 0.6) {return 0.5;}
      return 1.0;
    };
  s *= penalty(r1);
  s *= penalty(r2);
  const double area = polyArea(q);
  if (area < cfg.quad_min_area_frac * sz.width * sz.height) {s *= 0.3;}
  return s;
}

// 综合评分: total = Σ w_i * score_i
// 权重不做归一化；外侧颜色是风险，因此这里用 1-red_outside 将“越低越好”转成奖励。
void finalizeScore(CandidateScore & sc, const FieldConfig & cfg)
{
  sc.total = cfg.w_purple * sc.purple +
    cfg.w_temporal * sc.temporal +
    cfg.w_red_inside * sc.interior_inside +
    cfg.w_red_outside * (1.0 - sc.red_outside) +
    cfg.w_geometry * sc.geometry;
}

// 候选排序、ROI 回退和位置切换共用同一套准入门槛。
// 每项都是独立否决项，较高总分不能抵消内部颜色不足或实际测边过少；返回第一条拒绝理由供诊断。
std::string rejectCandidate(
  const CandidateScore & sc, int measured, const FieldConfig & cfg, bool tracking)
{
  if (sc.crosses_interior) {return "缺少紫边证据的外框切过内部颜色";}
  if (sc.purple < cfg.min_purple_score) {return "紫框边证据不足";}
  if (sc.interior_inside < cfg.red_inside_min) {
    return cfg.use_blue_interior ? "内部蓝色不足" : "内部红色不足";
  }
  if (sc.cells_red < cfg.red_cells_min) {
    return cfg.use_blue_interior ? "内部蓝色格数不足" : "内部红色格数不足";
  }
  // 四边均有强紫边实测可证明边界，不以外侧同色直接否决。
  if (sc.red_outside > cfg.red_outside_max && !(measured == 4 && sc.edges_ok == 4 && sc.purple >= 0.95)) {
    if (cfg.use_blue_interior) {return "四边形外部也是蓝色 (框到场地内部了)";}
    return "四边形外部也是红色 (框到场地内部了)";
  }
  if (sc.edges_ok < 2) {return "紫色边支持度合格的边少于 2 条";}
  if (sc.edges_ok == 2 && sc.top2_min < cfg.edge_support_strong &&
    !(tracking && sc.temporal >= 0.9)) {return "只有 2 条边有证据, 且强度/时序一致性不足";}
  if (sc.total < cfg.min_total_score) {return "总分过低";}
  // 本帧实测边少于 3 条时几何主要来自先验，不能当测量提交。
  if (measured < 3) {return "实测边少于 3 条";}
  return std::string();
}

}  // namespace vision_field::detail

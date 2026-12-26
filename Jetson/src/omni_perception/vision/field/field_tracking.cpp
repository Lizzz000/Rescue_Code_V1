// 维护当前候选、跳变确认和本帧提交历史。
// 整框被撤销时回滚状态并消耗一次保持预算。
#include "field/field_evidence.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

using namespace vision_field::detail;

#include <tuple>

void FieldLocator::reset()
{
  clearTrackingHistory();
  frame_idx_ = 0;
  pending_.clear();
  pending_hits_ = 0;
}

void FieldLocator::clearTrackingHistory()
{
  state_ = "SEARCH";
  hits_ = lost_ = hold_frames_ = 0;
  corners_.clear();
  previous_corners_.clear();
}

// quad 已平移回处理图坐标；评分与实测边数仍来自该搜索区域，不能把偏移再加一次。
void FieldLocator::updateTracking(
  FrameEvidence & evidence, const SearchResult & candidate, FieldResult & res)
{
  const auto & quad = candidate.quad;
  const auto & score = candidate.score;
  res.score = score;
  res.measured_edges = candidate.measured;
  std::copy(std::begin(candidate.edges), std::end(candidate.edges), res.edge_state);
  if (quad.empty()) {
    // 丢帧中断跳变确认；到达丢失期限后才清除用于下次搜索的历史。
    pending_.clear();
    pending_hits_ = 0;
    if (++lost_ >= cfg_.lost_frames_to_search) {clearTrackingHistory();}
    buildOutput(evidence, candidate, res, false, candidate.quality,
      candidate.reason.empty() ? "未检测到紫框" : "");
    return;
  }

  if (evidence.tracking) {res.jump_ratio = quadJumpRatio(quad, evidence.predicted);}
  const std::string fail = frameCutsGroundEdge(evidence, quad) ?
    "地面被画面边缘裁断，缺少完整分区的几何证据" : candidate.rejection;
  if (fail.empty() && evidence.tracking && res.jump_ratio > cfg_.max_jump_frac) {
    // 大跳变需要连续确认。原位置已缺少紫框且新候选证据充足时可以提前切换。
    CandidateScore current;
    scoreEdges(evidence.fullPurpleProbe(cfg_), corners_, cfg_, current);
    const bool new_is_clean = score.purple >= cfg_.fast_switch_purple &&
      score.interior_inside >= cfg_.fast_switch_red_inside &&
      score.red_outside <= cfg_.fast_switch_red_outside;
    const bool matches_pending = !pending_.empty() &&
      quadJumpRatio(quad, pending_) < cfg_.jump_accept_frac;
    pending_ = quad;
    pending_hits_ = matches_pending ? pending_hits_ + 1 : 1;
    const int required_confirm = std::max(2, cfg_.switch_confirm_frames);
    if (current.purple < cfg_.purple_lost_threshold && new_is_clean) {
      pending_hits_ = std::max(pending_hits_, required_confirm);
    }
    if (pending_hits_ < required_confirm) {
      buildOutput(evidence, candidate, res, false, "hold", "候选与预测差太多, 等待连续确认");
      return;
    }

    // 新位置不沿用旧速度。
    previous_corners_.clear();
    corners_ = quad;
    lost_ = hold_frames_ = 0;
    hits_ = std::max(hits_, cfg_.locate_hits_needed);
    state_ = "TRACK";
    pending_.clear();
    pending_hits_ = 0;
    res.switched = true;
    buildOutput(evidence, candidate, res, true, candidate.quality, "大跳变已连续确认, 切换到新位置");
    return;
  }

  pending_.clear();
  pending_hits_ = 0;
  if (!fail.empty()) {
    res.candidate_corners = quad;
    res.hold_reason = fail;
    // 紫框太近会同时贴住多条画面边缘，单独保留该诊断。
    const cv::Mat & purple = evidence.fullPurple(cfg_);
    const auto size = evidence.small.size();
    if (evidence.full_purple_count > 0.02 * size.width * size.height) {
      const cv::Rect bounds = cv::boundingRect(purple);
      const int touch = (bounds.x <= kBorderPx) + (bounds.y <= kBorderPx) +
        (bounds.x + bounds.width >= size.width - kBorderPx) +
        (bounds.y + bounds.height >= size.height - kBorderPx);
      if (touch >= 3) {
        if (!corners_.empty() && ++hold_frames_ > cfg_.max_hold_frames) {
          clearTrackingHistory();
        }
        buildOutput(evidence, candidate, res, false, "overflow",
          "紫框贴满画面边缘, 场地可能溢出画面 (此状态不做定位)");
        return;
      }
    }
    // 当前紫框证据极弱时立即清除历史；其它拒绝帧使用独立的保持预算。
    if (corners_.empty()) {
      buildOutput(evidence, candidate, res, false, "none", fail);
    } else if (score.purple < cfg_.purple_lost_threshold) {
      clearTrackingHistory();
      buildOutput(evidence, candidate, res, false, "none", fail + " (当前几何已无紫框证据, 回到 SEARCH)");
    } else if (++hold_frames_ > cfg_.max_hold_frames) {
      clearTrackingHistory();
      buildOutput(evidence, candidate, res, false, "none", fail + " 且保持超时, 回到 SEARCH");
    } else {
      buildOutput(evidence, candidate, res, false, "hold", fail + " (保持已接受几何)");
    }
    return;
  }

  // 本帧内沿直接交付，跟踪仅保存下帧预测需要的外沿。
  previous_corners_ = quad;
  previous_corners_.swap(corners_);
  lost_ = hold_frames_ = 0;
  state_ = ++hits_ >= cfg_.locate_hits_needed ? "TRACK" : "LOCATE";
  buildOutput(evidence, candidate, res, true, candidate.quality);
}

// 上一帧运动趋势预测: last + gain*(last - prev)
std::vector<cv::Point2f> FieldLocator::predictQuad() const
{
  if (previous_corners_.empty()) {return corners_;}
  const float g = static_cast<float>(cfg_.pred_velocity_gain);
  std::vector<cv::Point2f> pred(4);
  for (int i = 0; i < 4; ++i) {
    pred[i] = corners_[i] + (corners_[i] - previous_corners_[i]) * g;
  }
  return pred;
}

void FieldLocator::commitCandidate(FrameEvidence & evidence, const SearchResult & candidate, FieldResult & res)
{
  // 半区复核可能撤销已通过跟踪的整框。只回滚这次提交，保留正常丢帧与拒绝计数。
  const auto saved = std::make_tuple(corners_, previous_corners_, pending_, hits_, lost_,
    hold_frames_, pending_hits_, state_);
  updateTracking(evidence, candidate, res);
  const bool accepted = !res.corners.empty();
  recognizeRegions(evidence, res);
  if (accepted && res.corners.empty()) {
    std::tie(corners_, previous_corners_, pending_, hits_, lost_, hold_frames_, pending_hits_,
      state_) = saved;
    if (state_ == "TRACK" && ++hold_frames_ > cfg_.max_hold_frames) {
      clearTrackingHistory();
    }
    if (!res.committed) {res.state = state_;}
  }
}

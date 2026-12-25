#include "OCSort.hpp"
#include <utility>
#include <stdexcept>

namespace {
// Solve linear assignment on an IoU/GIoU matrix and return (det_idx, trk_idx) pairs >= threshold.
std::vector<std::pair<int, int>> lapMatch(const Eigen::MatrixXf& iou_left, float iou_threshold) {
    std::vector<std::pair<int, int>> matches;
    if (iou_left.size() == 0 || iou_left.maxCoeff() <= iou_threshold) {
        return matches;
    }
    std::vector<std::vector<float>> cost_matrix(
        iou_left.rows(), std::vector<float>(iou_left.cols()));
    for (int i = 0; i < iou_left.rows(); ++i) {
        for (int j = 0; j < iou_left.cols(); ++j) {
            cost_matrix[i][j] = -iou_left(i, j);
        }
    }
    std::vector<int> rowsol, colsol;
    execLapjv(cost_matrix, rowsol, colsol, true, 0.01, true);
    matches.reserve(rowsol.size());
    for (int i = 0; i < static_cast<int>(rowsol.size()); ++i) {
        if (rowsol[i] >= 0) {
            const int det_idx = colsol[rowsol[i]];
            const int trk_idx = rowsol[i];
            if (iou_left(det_idx, trk_idx) >= iou_threshold) {
                matches.emplace_back(det_idx, trk_idx);
            }
        }
    }
    return matches;
}
}  // namespace


    OCSort::OCSort(float det_thresh_, int max_age_, int min_hits_, float iou_threshold_, int delta_t_, std::string asso_func_, float inertia_, bool use_byte_) {
        max_age = max_age_;
        min_hits = min_hits_;
        iou_threshold = iou_threshold_;
        trackers.clear();
        frame_count = 0;
        det_thresh = det_thresh_;
        delta_t = delta_t_;
        std::unordered_map<std::string, std::function<Eigen::MatrixXf(const Eigen::MatrixXf&, const Eigen::MatrixXf&)>> ASSO_FUNCS{
            {"iou", iou_batch},
            { "giou", giou_batch }};
        asso_func = ASSO_FUNCS.at(asso_func_);
        inertia = inertia_;
        use_byte = use_byte_;
    }
    std::vector<OCSortTrack> OCSort::update(const Eigen::Ref<const Eigen::MatrixXf>& dets) {
        if (dets.cols() != 6 || !dets.allFinite()) {
            throw std::invalid_argument("OCSort input must be finite Nx6 xyxy, score, class (empty: 0x6)");
        }
        frame_count += 1;
        const auto use_second_pass = [&](float confidence) {
            return use_byte && confidence > 0.1f && confidence < det_thresh;
        };
        int n_second = 0, n_first = 0;
        for (int i = 0; i < dets.rows(); i++) {
            const float confidence = dets(i, 4);
            if (confidence >= det_thresh) {
                ++n_first;
            } else if (use_second_pass(confidence)) {
                ++n_second;
            }
        }
        Eigen::Matrix<float, Eigen::Dynamic, 6> dets_second(n_second, 6);
        Eigen::Matrix<float, Eigen::Dynamic, 6> dets_first(n_first, 6);
        int idx_second = 0, idx_first = 0;
        for (int i = 0; i < dets.rows(); i++) {
            const float confidence = dets(i, 4);
            if (confidence >= det_thresh) {
                dets_first.row(idx_first++) = dets.row(i);
            } else if (use_second_pass(confidence)) {
                dets_second.row(idx_second++) = dets.row(i);
            }
        }
        Eigen::MatrixXf trks = Eigen::MatrixXf::Zero(trackers.size(), 5);
        std::vector<int> to_del;
        std::vector<OCSortTrack> ret;
        // Only tracks matched to this frame's detections are published.
        ret.reserve(dets.rows());
        for (int i = 0; i < trks.rows(); i++) {
            Eigen::RowVectorXf pos = trackers[i].predict();
            trks.row(i) << pos(0), pos(1), pos(2), pos(3), 0;
            if (!pos.allFinite() || pos(2) <= pos(0) || pos(3) <= pos(1)) {
                to_del.push_back(i);
            }
        }
        for (int i = to_del.size() - 1; i >= 0; i--) {
            int idx = to_del[i];
            int last = trackers.size() - 1;
            if (idx != last) {
                trks.row(idx) = trks.row(last);
                std::swap(trackers[idx], trackers[last]);
            }
            trackers.pop_back();
        }
        trks.conservativeResize(trackers.size(), Eigen::NoChange);
        Eigen::MatrixXf velocities = Eigen::MatrixXf::Zero(trackers.size(), 2);
        Eigen::MatrixXf last_boxes = Eigen::MatrixXf::Zero(trackers.size(), 5);
        Eigen::MatrixXf k_observations = Eigen::MatrixXf::Zero(trackers.size(), 5);
        for (int i = 0; i < static_cast<int>(trackers.size()); i++) {
            velocities.row(i) = trackers[i].velocity;
            last_boxes.row(i) = trackers[i].last_observation;
            k_observations.row(i) = k_previous_obs(trackers[i].observations, trackers[i].age, delta_t);
        }

        auto [matched, unmatched_dets, unmatched_trks] =
            associate(dets_first, trks, iou_threshold, velocities, k_observations, inertia);
        for (auto m : matched) {
            Eigen::Matrix<float, 5, 1> tmp_bbox;
            tmp_bbox = dets_first.block<1, 5>(m(0), 0);
            trackers[m(1)].update(&(tmp_bbox), dets_first(m(0), 5));
        }

        if (dets_second.rows() > 0 && !unmatched_trks.empty()) {
            Eigen::MatrixXf u_trks(unmatched_trks.size(), trks.cols());
            int index_for_u_trks = 0;
            for (auto i : unmatched_trks) {
                u_trks.row(index_for_u_trks++) = trks.row(i);
            }
            Eigen::MatrixXf iou_left = asso_func(dets_second, u_trks);
            const auto matched_indices = lapMatch(iou_left, iou_threshold);
            if (!matched_indices.empty()) {
                std::vector<int> to_remove_trk_indices;
                to_remove_trk_indices.reserve(matched_indices.size());
                for (const auto& [det_ind, u_trk_ind] : matched_indices) {
                    int trk_ind = unmatched_trks[u_trk_ind];
                    Eigen::Matrix<float, 5, 1> tmp_box;
                    tmp_box = dets_second.block<1, 5>(det_ind, 0);
                    trackers[trk_ind].update(&tmp_box, dets_second(det_ind, 5));
                    to_remove_trk_indices.push_back(trk_ind);
                }
                std::vector<int> tmp_res1(unmatched_trks.size());
                sort(unmatched_trks.begin(), unmatched_trks.end());
                sort(to_remove_trk_indices.begin(), to_remove_trk_indices.end());
                auto end1 = set_difference(unmatched_trks.begin(), unmatched_trks.end(),
                    to_remove_trk_indices.begin(), to_remove_trk_indices.end(),
                    tmp_res1.begin());
                tmp_res1.resize(end1 - tmp_res1.begin());
                unmatched_trks = std::move(tmp_res1);
            }
        }


        if (unmatched_dets.size() > 0 && unmatched_trks.size() > 0) {
            Eigen::MatrixXf left_dets(unmatched_dets.size(), 6);
            int inx_for_dets = 0;
            for (auto i : unmatched_dets) {
                left_dets.row(inx_for_dets++) = dets_first.row(i);
            }
            Eigen::MatrixXf left_trks(unmatched_trks.size(), last_boxes.cols());
            int indx_for_trk = 0;
            for (auto i : unmatched_trks) {
                left_trks.row(indx_for_trk++) = last_boxes.row(i);
            }
            Eigen::MatrixXf iou_left = asso_func(left_dets, left_trks);
            const auto rematched_indices = lapMatch(iou_left, iou_threshold);
            if (!rematched_indices.empty()) {
                std::vector<int> to_remove_det_indices;
                std::vector<int> to_remove_trk_indices;
                to_remove_det_indices.reserve(rematched_indices.size());
                to_remove_trk_indices.reserve(rematched_indices.size());
                for (const auto& [u_det_ind, u_trk_ind] : rematched_indices) {
                    int det_ind = unmatched_dets[u_det_ind];
                    int trk_ind = unmatched_trks[u_trk_ind];
                    Eigen::Matrix<float, 5, 1> tmp_bbox;
                    tmp_bbox = dets_first.block<1, 5>(det_ind, 0);
                    trackers.at(trk_ind).update(&tmp_bbox, dets_first(det_ind, 5));
                    to_remove_det_indices.push_back(det_ind);
                    to_remove_trk_indices.push_back(trk_ind);
                }
                std::vector<int> tmp_res(unmatched_dets.size());
                sort(unmatched_dets.begin(), unmatched_dets.end());
                sort(to_remove_det_indices.begin(), to_remove_det_indices.end());
                auto end = set_difference(unmatched_dets.begin(), unmatched_dets.end(),
                    to_remove_det_indices.begin(), to_remove_det_indices.end(),
                    tmp_res.begin());
                tmp_res.resize(end - tmp_res.begin());
                unmatched_dets = std::move(tmp_res);
                std::vector<int> tmp_res1(unmatched_trks.size());
                sort(unmatched_trks.begin(), unmatched_trks.end());
                sort(to_remove_trk_indices.begin(), to_remove_trk_indices.end());
                auto end1 = set_difference(unmatched_trks.begin(), unmatched_trks.end(),
                    to_remove_trk_indices.begin(), to_remove_trk_indices.end(),
                    tmp_res1.begin());
                tmp_res1.resize(end1 - tmp_res1.begin());
                unmatched_trks = std::move(tmp_res1);
            }
        }

        for (auto m : unmatched_trks) {
            trackers.at(m).update(nullptr, 0);
        }
        for (int i : unmatched_dets) {
            Eigen::RowVectorXf tmp_bbox = dets_first.block(i, 0, 1, 5);
            int cls_ = int(dets_first(i, 5));
            KalmanBoxTracker trk = KalmanBoxTracker(tmp_bbox, cls_, delta_t);
            trackers.push_back(std::move(trk));
        }
        for (int i = trackers.size() - 1; i >= 0; i--) {
            Eigen::Matrix<float, 1, 4> d;
            const float last_observation_sum = trackers.at(i).last_observation.sum();
            if (last_observation_sum < 0.0f) {
                d = trackers.at(i).get_state();
            }
            else {
                d = trackers.at(i).last_observation.block(0, 0, 1, 4);
            }
            if (trackers.at(i).time_since_update < 1 && ((trackers.at(i).hit_streak >= min_hits) || (frame_count <= min_hits))) {
                ret.push_back({d, trackers.at(i).id + 1, trackers.at(i).cls, trackers.at(i).conf});
            }
            if (trackers.at(i).time_since_update > max_age) {
                trackers.erase(trackers.begin() + i);
            }
        }
        return ret;
    }

#include "Association.hpp"

#include <algorithm>

namespace {
// 每个框只算一次面积。按 Eigen 的列主序写结果，不再为每个中间量展开 N×M 矩阵。
Eigen::ArrayXf boxAreas(const Eigen::MatrixXf& boxes) {
    return (boxes.col(2) - boxes.col(0)).cwiseMax(0.0f).array() *
           (boxes.col(3) - boxes.col(1)).cwiseMax(0.0f).array();
}

template<bool Generalized>
Eigen::MatrixXf pairwiseOverlap(const Eigen::MatrixXf& a, const Eigen::MatrixXf& b) {
    Eigen::MatrixXf scores(a.rows(), b.rows());
    if (scores.size() == 0) return scores;

    const auto area_a = boxAreas(a);
    const auto area_b = boxAreas(b);
    for (Eigen::Index j = 0; j < b.rows(); ++j) {
        for (Eigen::Index i = 0; i < a.rows(); ++i) {
            if (area_a(i) <= 0 || area_b(j) <= 0) {
                scores(i, j) = 0.0f;
                continue;
            }
            const float w = std::min(a(i, 2), b(j, 2)) - std::max(a(i, 0), b(j, 0));
            const float h = std::min(a(i, 3), b(j, 3)) - std::max(a(i, 1), b(j, 1));
            const float intersection = std::max(0.0f, w) * std::max(0.0f, h);
            const float combined = area_a(i) + area_b(j) - intersection;
            const float iou = intersection / combined;
            if constexpr (Generalized) {
                const float width = std::max(a(i, 2), b(j, 2)) - std::min(a(i, 0), b(j, 0));
                const float height = std::max(a(i, 3), b(j, 3)) - std::min(a(i, 1), b(j, 1));
                const float enclosing = width * height;
                const float giou = iou - (enclosing - combined) / enclosing;
                scores(i, j) = (giou + 1.0f) * 0.5f;
            } else {
                scores(i, j) = iou;
            }
        }
    }
    return scores;
}
}  // namespace

Eigen::MatrixXf iou_batch(const Eigen::MatrixXf& a, const Eigen::MatrixXf& b) {
    return pairwiseOverlap<false>(a, b);
}

Eigen::MatrixXf giou_batch(const Eigen::MatrixXf& a, const Eigen::MatrixXf& b) {
    return pairwiseOverlap<true>(a, b);
}

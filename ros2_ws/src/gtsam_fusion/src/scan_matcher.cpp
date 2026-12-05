// MIT License – see LICENSE in repo root
#include "gtsam_fusion/scan_matcher.hpp"

#include <limits>

namespace gtsam_fusion
{

ScanMatcher::ScanMatcher(int max_iterations, double max_correspondence_distance)
: max_iterations_(max_iterations),
  max_correspondence_distance_(max_correspondence_distance)
{
}

ScanMatcher::Result ScanMatcher::Match(
  const std::vector<Eigen::Vector2d> & reference,
  const std::vector<Eigen::Vector2d> & reading,
  const gtsam::Pose2 & initial_guess) const
{
  Result result;
  result.relative_pose = initial_guess;

  if (reference.empty() || reading.empty()) {
    return result;
  }

  const double max_dist_sq = max_correspondence_distance_ * max_correspondence_distance_;
  gtsam::Pose2 estimate = initial_guess;

  for (int iter = 0; iter < max_iterations_; ++iter) {
    // 1) Find nearest-neighbor correspondences under the current estimate.
    std::vector<Eigen::Vector2d> src_pts;
    std::vector<Eigen::Vector2d> dst_pts;
    src_pts.reserve(reading.size());
    dst_pts.reserve(reading.size());

    double sum_sq_dist = 0.0;
    int n_matches = 0;

    for (const auto & p_reading : reading) {
      const gtsam::Point2 p_in_ref = estimate.transformFrom(gtsam::Point2(p_reading.x(), p_reading.y()));

      double best_dist_sq = max_dist_sq;
      int best_idx = -1;
      for (size_t j = 0; j < reference.size(); ++j) {
        const double dx = reference[j].x() - p_in_ref.x();
        const double dy = reference[j].y() - p_in_ref.y();
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_dist_sq) {
          best_dist_sq = d2;
          best_idx = static_cast<int>(j);
        }
      }

      if (best_idx >= 0) {
        src_pts.push_back(p_reading);
        dst_pts.push_back(reference[best_idx]);
        sum_sq_dist += best_dist_sq;
        ++n_matches;
      }
    }

    if (n_matches < 10) {
      result.converged = false;
      return result;
    }

    result.fitness = sum_sq_dist / n_matches;

    // 2) Compute the optimal rigid transform (reading -> reference) via SVD (Kabsch/Umeyama, 2D).
    Eigen::Vector2d src_mean = Eigen::Vector2d::Zero();
    Eigen::Vector2d dst_mean = Eigen::Vector2d::Zero();
    for (int k = 0; k < n_matches; ++k) {
      src_mean += src_pts[k];
      dst_mean += dst_pts[k];
    }
    src_mean /= n_matches;
    dst_mean /= n_matches;

    Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
    for (int k = 0; k < n_matches; ++k) {
      const Eigen::Vector2d a = src_pts[k] - src_mean;
      const Eigen::Vector2d b = dst_pts[k] - dst_mean;
      H += a * b.transpose();
    }

    Eigen::JacobiSVD<Eigen::Matrix2d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix2d R = svd.matrixV() * svd.matrixU().transpose();
    if (R.determinant() < 0.0) {
      Eigen::Matrix2d V = svd.matrixV();
      V.col(1) *= -1.0;
      R = V * svd.matrixU().transpose();
    }
    const Eigen::Vector2d t = dst_mean - R * src_mean;

    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const gtsam::Pose2 step(t.x(), t.y(), yaw);

    const gtsam::Pose2 prev_estimate = estimate;
    estimate = step;

    const gtsam::Pose2 delta = prev_estimate.between(estimate);
    const double delta_norm = std::hypot(delta.x(), delta.y()) + std::abs(delta.theta());
    if (delta_norm < 1e-4) {
      result.converged = true;
      break;
    }
  }

  result.relative_pose = estimate;
  return result;
}

}  // namespace gtsam_fusion

// MIT License – see LICENSE in repo root
#ifndef GTSAM_FUSION__SCAN_MATCHER_HPP_
#define GTSAM_FUSION__SCAN_MATCHER_HPP_

#include <vector>
#include <Eigen/Core>
#include <gtsam/geometry/Pose2.h>

namespace gtsam_fusion
{

// Minimal point-to-point 2D ICP used to verify/refine loop-closure
// candidates found by proximity in the optimized pose graph. Not used
// as the primary odometry source (lidar/visual odometry already provide
// that) — only to compute a relative-pose constraint between two
// non-adjacent keyframes whose scans overlap.
class ScanMatcher
{
public:
  struct Result
  {
    bool converged = false;
    double fitness = std::numeric_limits<double>::max();  // mean squared point residual
    gtsam::Pose2 relative_pose;  // transform from `reference` frame to `reading` frame
  };

  ScanMatcher(int max_iterations, double max_correspondence_distance);

  // `reference` and `reading` are 2D points in each scan's own local (sensor) frame.
  // `initial_guess` should be a reasonable estimate of reference_T_reading.
  Result Match(
    const std::vector<Eigen::Vector2d> & reference,
    const std::vector<Eigen::Vector2d> & reading,
    const gtsam::Pose2 & initial_guess) const;

private:
  int max_iterations_;
  double max_correspondence_distance_;
};

}  // namespace gtsam_fusion

#endif  // GTSAM_FUSION__SCAN_MATCHER_HPP_

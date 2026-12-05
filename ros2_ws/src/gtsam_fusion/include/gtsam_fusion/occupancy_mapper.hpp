// MIT License – see LICENSE in repo root
#ifndef GTSAM_FUSION__OCCUPANCY_MAPPER_HPP_
#define GTSAM_FUSION__OCCUPANCY_MAPPER_HPP_

#include <vector>
#include <Eigen/Core>
#include <gtsam/geometry/Pose2.h>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace gtsam_fusion
{

// Log-odds occupancy grid built by ray-casting each keyframe's lidar scan
// (already in the robot's base frame) through the keyframe's optimized
// map-frame pose. Call Reset() + replay all keyframes after a loop closure
// moves earlier poses, since those scans must be re-inserted at their new
// corrected locations.
class OccupancyMapper
{
public:
  OccupancyMapper(double resolution, double width_m, double height_m);

  void Reset();

  // `points_base_frame` are 2D lidar hits in the robot/base frame at the time of `pose`.
  void InsertScan(const gtsam::Pose2 & pose, const std::vector<Eigen::Vector2d> & points_base_frame);

  nav_msgs::msg::OccupancyGrid ToMsg(const std::string & frame_id) const;

private:
  bool WorldToGrid(double x, double y, int & gx, int & gy) const;
  void UpdateCell(int gx, int gy, double log_odds_delta);

  double resolution_;
  int width_cells_;
  int height_cells_;
  double origin_x_;  // world-frame x of grid cell (0,0)
  double origin_y_;

  std::vector<float> log_odds_;  // row-major, size width_cells_ * height_cells_

  static constexpr double kLogOddsFree = -0.4;
  static constexpr double kLogOddsOccupied = 0.85;
  static constexpr double kLogOddsMin = -4.0;
  static constexpr double kLogOddsMax = 4.0;
};

}  // namespace gtsam_fusion

#endif  // GTSAM_FUSION__OCCUPANCY_MAPPER_HPP_

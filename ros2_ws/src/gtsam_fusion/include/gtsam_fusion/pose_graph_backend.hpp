// MIT License – see LICENSE in repo root
#ifndef GTSAM_FUSION__POSE_GRAPH_BACKEND_HPP_
#define GTSAM_FUSION__POSE_GRAPH_BACKEND_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <gtsam/geometry/Pose2.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include "gtsam_fusion/occupancy_mapper.hpp"
#include "gtsam_fusion/scan_matcher.hpp"

namespace gtsam_fusion
{

// GTSAM iSAM2 fusion backend.
//
// Design (replaces the previous architecture's single-source,
// mutually-exclusive odometry):
//   - Lidar ICP odometry (/odom, 2D-reliable) and visual odometry from
//     ORB-SLAM3 mono or stereo (/vo, published in the camera's own
//     drifting world frame) are both consumed concurrently as relative
//     BetweenFactor constraints on a shared Pose2 pose graph.
//   - Either source can drop out (lost tracking, lidar disconnect)
//     without breaking the estimate: a keyframe is created from
//     whichever odometry is available, and missing sources are simply
//     omitted from that keyframe's factors instead of stalling the
//     whole pipeline.
//   - Geometric loop closure: when the optimized pose revisits the
//     vicinity of an earlier (non-adjacent) keyframe, a 2D ICP scan
//     match between the two keyframes' lidar scans is attempted; if it
//     converges with good fitness, a loop-closure BetweenFactor is
//     added and iSAM2 relinearizes/corrects the whole graph.
//   - A log-odds occupancy grid is rebuilt from keyframe scans at their
//     optimized poses, replacing RTAB-Map's internal mapping.
//
// All fused state lives in Pose2 (x, y, yaw): both sensors are only
// used on a (near-)planar ground vehicle, so out-of-plane motion is not
// modeled.
class GtsamFusionNode : public rclcpp::Node
{
public:
  GtsamFusionNode();

private:
  struct Keyframe
  {
    gtsam::Pose2 pose;
    rclcpp::Time stamp;
    std::vector<Eigen::Vector2d> points_base_frame;
  };

  void LidarOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void VisualOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void ScanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

  void MaybeCreateKeyframe(const rclcpp::Time & stamp);
  void CreateKeyframe(const rclcpp::Time & stamp);
  void TryLoopClosures(size_t new_index);
  void RebuildMap();
  void PublishFusedOdom(const rclcpp::Time & stamp);
  void PublishMapCorrection(const rclcpp::Time & stamp);
  void PublishPath(const rclcpp::Time & stamp);
  void PublishMap();

  std::optional<std::vector<Eigen::Vector2d>> ScanToBaseFramePoints(
    const sensor_msgs::msg::LaserScan & scan);

  static gtsam::Pose2 OdomToPose2(const nav_msgs::msg::Odometry & msg);

  // ── Parameters ──
  std::string base_frame_;
  std::string odom_frame_;
  std::string map_frame_;
  double keyframe_distance_;
  double keyframe_angle_;
  double keyframe_max_period_;
  double visual_odom_timeout_;
  double loop_closure_search_radius_;
  int loop_closure_min_index_gap_;
  double loop_closure_fitness_threshold_;

  gtsam::noiseModel::Diagonal::shared_ptr lidar_noise_;
  gtsam::noiseModel::Diagonal::shared_ptr visual_noise_;
  gtsam::noiseModel::Diagonal::shared_ptr prior_noise_;
  gtsam::noiseModel::Diagonal::shared_ptr loop_noise_;

  // ── ROS I/O ──
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lidar_odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr visual_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr fused_odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // ── GTSAM state ──
  gtsam::ISAM2 isam_;
  gtsam::NonlinearFactorGraph new_factors_;
  gtsam::Values new_values_;
  gtsam::Values current_estimate_;
  size_t keyframe_count_ = 0;

  // ── Latest raw sensor state ──
  bool have_lidar_odom_ = false;
  gtsam::Pose2 latest_lidar_pose_;
  rclcpp::Time latest_lidar_stamp_;

  bool have_visual_odom_ = false;
  gtsam::Pose2 latest_visual_pose_;
  rclcpp::Time latest_visual_stamp_;

  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;

  // ── State at the previous keyframe (for relative-motion factors) ──
  gtsam::Pose2 last_kf_lidar_pose_;
  gtsam::Pose2 last_kf_visual_pose_;
  bool last_kf_had_visual_ = false;
  rclcpp::Time last_kf_stamp_;

  std::vector<Keyframe> keyframes_;
  OccupancyMapper mapper_;
  ScanMatcher scan_matcher_;
};

}  // namespace gtsam_fusion

#endif  // GTSAM_FUSION__POSE_GRAPH_BACKEND_HPP_

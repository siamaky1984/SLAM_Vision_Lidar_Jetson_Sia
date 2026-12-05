// MIT License – see LICENSE in repo root
#include "gtsam_fusion/pose_graph_backend.hpp"

#include <cmath>

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

using gtsam::symbol_shorthand::X;

namespace gtsam_fusion
{

namespace
{
gtsam::noiseModel::Diagonal::shared_ptr MakeNoise(double sigma_xy, double sigma_yaw)
{
  return gtsam::noiseModel::Diagonal::Sigmas(
    gtsam::Vector3(sigma_xy, sigma_xy, sigma_yaw));
}
}  // namespace

GtsamFusionNode::GtsamFusionNode()
: Node("gtsam_fusion_node"),
  mapper_(
    this->declare_parameter<double>("map_resolution", 0.05),
    this->declare_parameter<double>("map_width_m", 60.0),
    this->declare_parameter<double>("map_height_m", 60.0)),
  scan_matcher_(
    this->declare_parameter<int>("icp_max_iterations", 30),
    this->declare_parameter<double>("icp_max_correspondence_distance", 0.3))
{
  base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
  map_frame_ = this->declare_parameter<std::string>("map_frame", "map");

  keyframe_distance_ = this->declare_parameter<double>("keyframe_distance", 0.2);
  keyframe_angle_ = this->declare_parameter<double>("keyframe_angle", 0.2);
  keyframe_max_period_ = this->declare_parameter<double>("keyframe_max_period", 1.0);
  visual_odom_timeout_ = this->declare_parameter<double>("visual_odom_timeout", 0.5);

  loop_closure_search_radius_ = this->declare_parameter<double>("loop_closure_search_radius", 1.0);
  loop_closure_min_index_gap_ = this->declare_parameter<int>("loop_closure_min_index_gap", 20);
  loop_closure_fitness_threshold_ =
    this->declare_parameter<double>("loop_closure_fitness_threshold", 0.02);

  const double lidar_sigma_xy = this->declare_parameter<double>("lidar_sigma_xy", 0.05);
  const double lidar_sigma_yaw = this->declare_parameter<double>("lidar_sigma_yaw", 0.03);
  const double visual_sigma_xy = this->declare_parameter<double>("visual_sigma_xy", 0.08);
  const double visual_sigma_yaw = this->declare_parameter<double>("visual_sigma_yaw", 0.05);
  const double prior_sigma_xy = this->declare_parameter<double>("prior_sigma_xy", 1e-3);
  const double prior_sigma_yaw = this->declare_parameter<double>("prior_sigma_yaw", 1e-3);
  const double loop_sigma_xy = this->declare_parameter<double>("loop_closure_sigma_xy", 0.1);
  const double loop_sigma_yaw = this->declare_parameter<double>("loop_closure_sigma_yaw", 0.05);

  lidar_noise_ = MakeNoise(lidar_sigma_xy, lidar_sigma_yaw);
  visual_noise_ = MakeNoise(visual_sigma_xy, visual_sigma_yaw);
  prior_noise_ = MakeNoise(prior_sigma_xy, prior_sigma_yaw);
  loop_noise_ = MakeNoise(loop_sigma_xy, loop_sigma_yaw);

  gtsam::ISAM2Params isam_params;
  isam_params.relinearizeThreshold = 0.01;
  isam_params.relinearizeSkip = 1;
  isam_ = gtsam::ISAM2(isam_params);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  const std::string lidar_odom_topic = this->declare_parameter<std::string>("lidar_odom_topic", "/odom");
  const std::string visual_odom_topic = this->declare_parameter<std::string>("visual_odom_topic", "/vo");
  const std::string scan_topic = this->declare_parameter<std::string>("scan_topic", "/scan");

  lidar_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    lidar_odom_topic, 50,
    std::bind(&GtsamFusionNode::LidarOdomCallback, this, std::placeholders::_1));
  visual_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    visual_odom_topic, 50,
    std::bind(&GtsamFusionNode::VisualOdomCallback, this, std::placeholders::_1));
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic, 10,
    std::bind(&GtsamFusionNode::ScanCallback, this, std::placeholders::_1));

  fused_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("gtsam/odom", 10);
  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("gtsam/path", 10);
  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("gtsam/map", rclcpp::QoS(1).transient_local());

  RCLCPP_INFO(this->get_logger(), "gtsam_fusion_node started (lidar_odom=%s, visual_odom=%s, scan=%s)",
    lidar_odom_topic.c_str(), visual_odom_topic.c_str(), scan_topic.c_str());
}

gtsam::Pose2 GtsamFusionNode::OdomToPose2(const nav_msgs::msg::Odometry & msg)
{
  tf2::Quaternion q;
  tf2::fromMsg(msg.pose.pose.orientation, q);
  const double yaw = tf2::getYaw(q);
  return gtsam::Pose2(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw);
}

void GtsamFusionNode::LidarOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  latest_lidar_pose_ = OdomToPose2(*msg);
  latest_lidar_stamp_ = msg->header.stamp;
  have_lidar_odom_ = true;

  MaybeCreateKeyframe(msg->header.stamp);
}

void GtsamFusionNode::VisualOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  latest_visual_pose_ = OdomToPose2(*msg);
  latest_visual_stamp_ = msg->header.stamp;
  have_visual_odom_ = true;
}

void GtsamFusionNode::ScanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  latest_scan_ = msg;
}

void GtsamFusionNode::MaybeCreateKeyframe(const rclcpp::Time & stamp)
{
  if (keyframe_count_ == 0) {
    CreateKeyframe(stamp);
    return;
  }

  const gtsam::Pose2 delta = last_kf_lidar_pose_.between(latest_lidar_pose_);
  const double dist = std::hypot(delta.x(), delta.y());
  const double dt = (stamp - last_kf_stamp_).seconds();

  if (dist >= keyframe_distance_ || std::abs(delta.theta()) >= keyframe_angle_ ||
    dt >= keyframe_max_period_)
  {
    CreateKeyframe(stamp);
  }
}

void GtsamFusionNode::CreateKeyframe(const rclcpp::Time & stamp)
{
  const size_t idx = keyframe_count_;
  bool visual_fresh = false;

  if (idx == 0) {
    new_values_.insert(X(0), gtsam::Pose2(0.0, 0.0, 0.0));
    new_factors_.addPrior(X(0), gtsam::Pose2(0.0, 0.0, 0.0), prior_noise_);
    visual_fresh = have_visual_odom_;
  } else {
    // Lidar relative-motion factor (always available if lidar is connected).
    const gtsam::Pose2 lidar_delta = last_kf_lidar_pose_.between(latest_lidar_pose_);
    new_factors_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose2>>(
      X(idx - 1), X(idx), lidar_delta, lidar_noise_);

    // Visual-odometry relative-motion factor — only added when fresh, so
    // ORB-SLAM3 tracking loss degrades gracefully instead of breaking fusion.
    visual_fresh = have_visual_odom_ &&
      std::abs((stamp - latest_visual_stamp_).seconds()) <= visual_odom_timeout_;
    if (visual_fresh && last_kf_had_visual_) {
      const gtsam::Pose2 visual_delta = last_kf_visual_pose_.between(latest_visual_pose_);
      new_factors_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose2>>(
        X(idx - 1), X(idx), visual_delta, visual_noise_);
    }

    const gtsam::Pose2 initial_guess = current_estimate_.at<gtsam::Pose2>(X(idx - 1)).compose(lidar_delta);
    new_values_.insert(X(idx), initial_guess);
  }

  isam_.update(new_factors_, new_values_);
  current_estimate_ = isam_.calculateEstimate();
  new_factors_.resize(0);
  new_values_.clear();

  const gtsam::Pose2 optimized_pose = current_estimate_.at<gtsam::Pose2>(X(idx));

  Keyframe kf;
  kf.pose = optimized_pose;
  kf.stamp = stamp;
  auto points = ScanToBaseFramePoints(latest_scan_ ? *latest_scan_ : sensor_msgs::msg::LaserScan());
  if (points) {
    kf.points_base_frame = std::move(*points);
  }
  keyframes_.push_back(kf);

  last_kf_lidar_pose_ = latest_lidar_pose_;
  if (visual_fresh) {
    last_kf_visual_pose_ = latest_visual_pose_;
  }
  last_kf_had_visual_ = visual_fresh;
  last_kf_stamp_ = stamp;
  ++keyframe_count_;

  TryLoopClosures(idx);

  mapper_.InsertScan(optimized_pose, kf.points_base_frame);

  PublishFusedOdom(stamp);
  PublishMapCorrection(stamp);
  PublishPath(stamp);
  PublishMap();
}

void GtsamFusionNode::TryLoopClosures(size_t new_index)
{
  if (new_index < static_cast<size_t>(loop_closure_min_index_gap_)) {
    return;
  }

  const gtsam::Pose2 & current_pose = keyframes_[new_index].pose;
  if (keyframes_[new_index].points_base_frame.empty()) {
    return;
  }

  for (size_t j = 0; j + static_cast<size_t>(loop_closure_min_index_gap_) <= new_index; ++j) {
    const gtsam::Pose2 & candidate_pose = keyframes_[j].pose;
    const double dist = std::hypot(
      current_pose.x() - candidate_pose.x(),
      current_pose.y() - candidate_pose.y());
    if (dist > loop_closure_search_radius_) {
      continue;
    }
    if (keyframes_[j].points_base_frame.empty()) {
      continue;
    }

    const gtsam::Pose2 initial_guess = candidate_pose.between(current_pose);
    const ScanMatcher::Result match = scan_matcher_.Match(
      keyframes_[j].points_base_frame, keyframes_[new_index].points_base_frame, initial_guess);

    if (match.converged && match.fitness < loop_closure_fitness_threshold_) {
      RCLCPP_INFO(
        this->get_logger(), "Loop closure: keyframe %zu <-> %zu (fitness=%.4f)",
        j, new_index, match.fitness);

      new_factors_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose2>>(
        X(j), X(new_index), match.relative_pose, loop_noise_);
      isam_.update(new_factors_);
      current_estimate_ = isam_.calculateEstimate();
      new_factors_.resize(0);

      for (size_t k = 0; k < keyframes_.size(); ++k) {
        keyframes_[k].pose = current_estimate_.at<gtsam::Pose2>(X(k));
      }
      RebuildMap();
      break;  // one accepted loop closure per new keyframe is enough.
    }
  }
}

void GtsamFusionNode::RebuildMap()
{
  mapper_.Reset();
  for (const auto & kf : keyframes_) {
    mapper_.InsertScan(kf.pose, kf.points_base_frame);
  }
}

std::optional<std::vector<Eigen::Vector2d>> GtsamFusionNode::ScanToBaseFramePoints(
  const sensor_msgs::msg::LaserScan & scan)
{
  if (scan.ranges.empty()) {
    return std::nullopt;
  }

  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer_->lookupTransform(
      base_frame_, scan.header.frame_id, scan.header.stamp, rclcpp::Duration::from_seconds(0.1));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Could not transform scan from '%s' to '%s': %s",
      scan.header.frame_id.c_str(), base_frame_.c_str(), ex.what());
    return std::nullopt;
  }

  std::vector<Eigen::Vector2d> points;
  points.reserve(scan.ranges.size());
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const float range = scan.ranges[i];
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
      continue;
    }
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;

    geometry_msgs::msg::PointStamped p_laser;
    p_laser.point.x = range * std::cos(angle);
    p_laser.point.y = range * std::sin(angle);
    p_laser.point.z = 0.0;

    geometry_msgs::msg::PointStamped p_base;
    tf2::doTransform(p_laser, p_base, transform);
    points.emplace_back(p_base.point.x, p_base.point.y);
  }
  return points;
}

void GtsamFusionNode::PublishFusedOdom(const rclcpp::Time & stamp)
{
  const gtsam::Pose2 pose = current_estimate_.at<gtsam::Pose2>(X(keyframe_count_ - 1));

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = map_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = pose.x();
  odom.pose.pose.position.y = pose.y();
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, pose.theta());
  odom.pose.pose.orientation = tf2::toMsg(q);
  fused_odom_pub_->publish(odom);
}

void GtsamFusionNode::PublishMapCorrection(const rclcpp::Time & stamp)
{
  // Publish map -> odom so that the existing, continuous odom -> base_link
  // TF (already broadcast by the lidar ICP odometry node) stays untouched,
  // and this keyframe-rate correction absorbs the accumulated drift —
  // the same two-frame pattern used by cartographer/slam_toolbox.
  geometry_msgs::msg::TransformStamped map_to_odom;
  map_to_odom.header.stamp = stamp;
  map_to_odom.header.frame_id = map_frame_;
  map_to_odom.child_frame_id = odom_frame_;

  const gtsam::Pose2 fused_pose = current_estimate_.at<gtsam::Pose2>(X(keyframe_count_ - 1));
  const gtsam::Pose2 odom_pose = latest_lidar_pose_;
  const gtsam::Pose2 correction = fused_pose.compose(odom_pose.inverse());

  map_to_odom.transform.translation.x = correction.x();
  map_to_odom.transform.translation.y = correction.y();
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, correction.theta());
  map_to_odom.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(map_to_odom);
}

void GtsamFusionNode::PublishPath(const rclcpp::Time & stamp)
{
  nav_msgs::msg::Path path;
  path.header.stamp = stamp;
  path.header.frame_id = map_frame_;
  path.poses.reserve(keyframes_.size());
  for (const auto & kf : keyframes_) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.stamp = kf.stamp;
    ps.header.frame_id = map_frame_;
    ps.pose.position.x = kf.pose.x();
    ps.pose.position.y = kf.pose.y();
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, kf.pose.theta());
    ps.pose.orientation = tf2::toMsg(q);
    path.poses.push_back(ps);
  }
  path_pub_->publish(path);
}

void GtsamFusionNode::PublishMap()
{
  auto msg = mapper_.ToMsg(map_frame_);
  msg.header.stamp = this->now();
  map_pub_->publish(msg);
}

}  // namespace gtsam_fusion

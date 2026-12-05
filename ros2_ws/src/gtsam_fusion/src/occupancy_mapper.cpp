// MIT License – see LICENSE in repo root
#include "gtsam_fusion/occupancy_mapper.hpp"

#include <algorithm>
#include <cmath>

namespace gtsam_fusion
{

OccupancyMapper::OccupancyMapper(double resolution, double width_m, double height_m)
: resolution_(resolution)
{
  width_cells_ = std::max(1, static_cast<int>(std::round(width_m / resolution_)));
  height_cells_ = std::max(1, static_cast<int>(std::round(height_m / resolution_)));
  origin_x_ = -0.5 * width_cells_ * resolution_;
  origin_y_ = -0.5 * height_cells_ * resolution_;
  Reset();
}

void OccupancyMapper::Reset()
{
  log_odds_.assign(static_cast<size_t>(width_cells_) * height_cells_, 0.0f);
}

bool OccupancyMapper::WorldToGrid(double x, double y, int & gx, int & gy) const
{
  gx = static_cast<int>(std::floor((x - origin_x_) / resolution_));
  gy = static_cast<int>(std::floor((y - origin_y_) / resolution_));
  return gx >= 0 && gx < width_cells_ && gy >= 0 && gy < height_cells_;
}

void OccupancyMapper::UpdateCell(int gx, int gy, double log_odds_delta)
{
  const size_t idx = static_cast<size_t>(gy) * width_cells_ + gx;
  float updated = log_odds_[idx] + static_cast<float>(log_odds_delta);
  updated = std::clamp(updated, static_cast<float>(kLogOddsMin), static_cast<float>(kLogOddsMax));
  log_odds_[idx] = updated;
}

void OccupancyMapper::InsertScan(
  const gtsam::Pose2 & pose,
  const std::vector<Eigen::Vector2d> & points_base_frame)
{
  int sx = 0;
  int sy = 0;
  if (!WorldToGrid(pose.x(), pose.y(), sx, sy)) {
    return;
  }

  for (const auto & p_base : points_base_frame) {
    const gtsam::Point2 p_world = pose.transformFrom(gtsam::Point2(p_base.x(), p_base.y()));

    int ex = 0;
    int ey = 0;
    const bool end_in_bounds = WorldToGrid(p_world.x(), p_world.y(), ex, ey);

    // Bresenham ray-cast: mark free cells along the beam, occupied at the endpoint.
    int x0 = sx;
    int y0 = sy;
    const int x1 = end_in_bounds ? ex : sx;
    const int y1 = end_in_bounds ? ey : sy;

    const int dx = std::abs(x1 - x0);
    const int dy = -std::abs(y1 - y0);
    const int step_x = x0 < x1 ? 1 : -1;
    const int step_y = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (true) {
      const bool is_endpoint = (x0 == x1 && y0 == y1);
      if (x0 >= 0 && x0 < width_cells_ && y0 >= 0 && y0 < height_cells_) {
        if (is_endpoint && end_in_bounds) {
          UpdateCell(x0, y0, kLogOddsOccupied);
        } else {
          UpdateCell(x0, y0, kLogOddsFree);
        }
      }
      if (is_endpoint) {
        break;
      }
      const int e2 = 2 * err;
      if (e2 >= dy) {
        err += dy;
        x0 += step_x;
      }
      if (e2 <= dx) {
        err += dx;
        y0 += step_y;
      }
    }
  }
}

nav_msgs::msg::OccupancyGrid OccupancyMapper::ToMsg(const std::string & frame_id) const
{
  nav_msgs::msg::OccupancyGrid msg;
  msg.header.frame_id = frame_id;
  msg.info.resolution = static_cast<float>(resolution_);
  msg.info.width = width_cells_;
  msg.info.height = height_cells_;
  msg.info.origin.position.x = origin_x_;
  msg.info.origin.position.y = origin_y_;
  msg.info.origin.orientation.w = 1.0;

  msg.data.resize(log_odds_.size());
  for (size_t i = 0; i < log_odds_.size(); ++i) {
    if (log_odds_[i] == 0.0f) {
      msg.data[i] = -1;  // unknown
    } else {
      const double p = 1.0 - 1.0 / (1.0 + std::exp(log_odds_[i]));
      msg.data[i] = static_cast<int8_t>(std::clamp(p * 100.0, 0.0, 100.0));
    }
  }
  return msg;
}

}  // namespace gtsam_fusion

#include "social_costmap_layer/social_costmap_layer.hpp"
#include <nav2_costmap_2d/costmap_math.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <cmath>
#include <algorithm>

PLUGINLIB_EXPORT_CLASS(social_costmap_layer::SocialCostmapLayer, nav2_costmap_2d::Layer)

namespace social_costmap_layer
{

void SocialCostmapLayer::onInitialize()
{
  auto node = node_.lock();

  declareParameter("enabled",       rclcpp::ParameterValue(true));
  declareParameter("humans_topic",  rclcpp::ParameterValue(std::string("/humans/poses")));
  declareParameter("sigma_h",       rclcpp::ParameterValue(0.5));
  declareParameter("sigma_s",       rclcpp::ParameterValue(0.333));   // 2/3 * sigma_h
  declareParameter("sigma_r",       rclcpp::ParameterValue(0.25));    // 1/2 * sigma_h
  declareParameter("velocity",      rclcpp::ParameterValue(1.0));

  node->get_parameter(name_ + "." + "enabled",      enabled_);
  node->get_parameter(name_ + "." + "humans_topic", humans_topic_);
  node->get_parameter(name_ + "." + "sigma_h",      sigma_h_);
  node->get_parameter(name_ + "." + "sigma_s",      sigma_s_);
  node->get_parameter(name_ + "." + "sigma_r",      sigma_r_);
  node->get_parameter(name_ + "." + "velocity",     velocity_);

  humans_sub_ = node->create_subscription<geometry_msgs::msg::PoseArray>(
    humans_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SocialCostmapLayer::humansCallback, this, std::placeholders::_1));

  current_ = true;
}

void SocialCostmapLayer::humansCallback(
  const geometry_msgs::msg::PoseArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(humans_mutex_);
  humans_.clear();
  for (const auto & p : msg->poses) {
    Human h;
    h.x   = p.position.x;
    h.y   = p.position.y;
    h.yaw = 2.0 * std::atan2(p.orientation.z, p.orientation.w);
    humans_.push_back(h);
  }
}

void SocialCostmapLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  if (!enabled_) return;

  std::lock_guard<std::mutex> lock(humans_mutex_);

  // margin: 3 * max sigma to cover full Gaussian tail
  double sigma_front = sigma_h_ + velocity_ * sigma_h_;
  double margin = std::max(sigma_front, sigma_s_) * 3.0;

  for (const auto & h : humans_) {
    *min_x = std::min(*min_x, h.x - margin);
    *min_y = std::min(*min_y, h.y - margin);
    *max_x = std::max(*max_x, h.x + margin);
    *max_y = std::max(*max_y, h.y + margin);
  }
}

void SocialCostmapLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j,
  int max_i, int max_j)
{
  if (!enabled_) return;

  std::lock_guard<std::mutex> lock(humans_mutex_);

  double res = master_grid.getResolution();
  double ox  = master_grid.getOriginX();
  double oy  = master_grid.getOriginY();

  double sigma_front = sigma_h_ + velocity_ * sigma_h_;
  double margin = std::max(sigma_front, sigma_s_) * 3.0;

  for (const auto & h : humans_) {
    // bounding box in cell coords for this human
    int ci_min = std::max(min_i, static_cast<int>((h.x - margin - ox) / res));
    int ci_max = std::min(max_i, static_cast<int>((h.x + margin - ox) / res) + 1);
    int cj_min = std::max(min_j, static_cast<int>((h.y - margin - oy) / res));
    int cj_max = std::min(max_j, static_cast<int>((h.y + margin - oy) / res) + 1);

    for (int j = cj_min; j < cj_max; ++j) {
      for (int i = ci_min; i < ci_max; ++i) {
        double wx = ox + (i + 0.5) * res;
        double wy = oy + (j + 0.5) * res;

        unsigned char cost = agfCost(wx - h.x, wy - h.y, h.yaw);
        unsigned char current = master_grid.getCost(i, j);

        if (cost > current) {
          master_grid.setCost(i, j, cost);
        }
      }
    }
  }
}

unsigned char SocialCostmapLayer::agfCost(double dx, double dy, double hyaw)
{
  // rotate into human-local frame (+X is human forward)
  double c  = std::cos(hyaw);
  double s  = std::sin(hyaw);
  double lx =  dx * c + dy * s;
  double ly = -dx * s + dy * c;

  double sigma_front = sigma_h_ + velocity_ * sigma_h_;
  double sigma_x = (lx >= 0.0) ? sigma_front : sigma_r_;
  double sigma_y = sigma_s_;

  double gauss = std::exp(
    -0.5 * ((lx / sigma_x) * (lx / sigma_x) +
            (ly / sigma_y) * (ly / sigma_y)));

  // discomfort [0,1] → Nav2 cost [0,252]
  // 253 = INSCRIBED, 254 = LETHAL — we stay below those
  return static_cast<unsigned char>(gauss * 252.0 * 2.0);
}

}  // namespace social_costmap_layer

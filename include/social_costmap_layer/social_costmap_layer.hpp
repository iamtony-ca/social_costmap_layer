#ifndef SOCIAL_COSTMAP_LAYER__SOCIAL_COSTMAP_LAYER_HPP_
#define SOCIAL_COSTMAP_LAYER__SOCIAL_COSTMAP_LAYER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <mutex>
#include <vector>

namespace social_costmap_layer
{

struct Human {
  double x;
  double y;
  double yaw;
};

class SocialCostmapLayer : public nav2_costmap_2d::Layer
{
public:
  SocialCostmapLayer() = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j,
    int max_i, int max_j) override;
  void reset() override {}
  bool isClearable() override { return true; }

private:
  void humansCallback(const geometry_msgs::msg::PoseArray::SharedPtr msg);

  unsigned char agfCost(double dx, double dy, double hyaw);

  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr humans_sub_;
  std::vector<Human> humans_;
  std::mutex humans_mutex_;

  // Kirby AGF parameters
  double sigma_h_;
  double sigma_s_;
  double sigma_r_;
  double velocity_;

  std::string humans_topic_;
};

}  // namespace social_costmap_layer

#endif  // SOCIAL_COSTMAP_LAYER__SOCIAL_COSTMAP_LAYER_HPP_

#ifndef SOCIAL_COSTMAP_LAYER__SOCIAL_COSTMAP_LAYER_HPP_
#define SOCIAL_COSTMAP_LAYER__SOCIAL_COSTMAP_LAYER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <nav2_costmap_2d/layer.hpp>
#include <nav2_costmap_2d/layered_costmap.hpp>
// ZED 메시지 헤더 포함
#include <zed_msgs/msg/objects_stamped.hpp>
#include <mutex>
#include <vector>
#include <string>

namespace social_costmap_layer
{

struct Human {
  double x;
  double y;
  double yaw;
  double speed;            // ZED 속도 벡터 기반 속력
  double sigma_s_dynamic;  // ZED 3D Bounding Box 기반 동적 측면 가중치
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
  // 콜백 함수 타입 변경
  void objectsCallback(const zed_msgs::msg::ObjectsStamped::SharedPtr msg);

  // agfCost 함수 파라미터를 Human 구조체 전체로 변경 (다양한 속성 참조 위함)
  unsigned char agfCost(double dx, double dy, const Human & h);

  rclcpp::Subscription<zed_msgs::msg::ObjectsStamped>::SharedPtr objects_sub_;
  std::vector<Human> humans_;
  std::mutex humans_mutex_;

  // Kirby AGF & Dynamic parameters
  double sigma_h_;
  double sigma_s_base_;     // 기본 측면 여유 공간 (기존 sigma_s 대체)
  double sigma_r_;
  double speed_factor_;     // 속도 비례 가중치

  std::string objects_topic_;
  bool enabled_;
};

}  // namespace social_costmap_layer

#endif  // SOCIAL_COSTMAP_LAYER__SOCIAL_COSTMAP_LAYER_HPP_
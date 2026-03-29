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

  declareParameter("enabled",         rclcpp::ParameterValue(true));
  // 기본 토픽 이름을 ZED 토픽으로 변경
  declareParameter("objects_topic",   rclcpp::ParameterValue(std::string("zed/zed_node/obj_det/objects")));
  declareParameter("sigma_h",         rclcpp::ParameterValue(0.5));
  declareParameter("sigma_s_base",    rclcpp::ParameterValue(0.2));  // 사람 기본 여유 반경 (m)
  declareParameter("sigma_r",         rclcpp::ParameterValue(0.25));
  declareParameter("speed_factor",    rclcpp::ParameterValue(2.0));  // 속도 가중치

  node->get_parameter(name_ + "." + "enabled",         enabled_);
  node->get_parameter(name_ + "." + "objects_topic",   objects_topic_);
  node->get_parameter(name_ + "." + "sigma_h",         sigma_h_);
  node->get_parameter(name_ + "." + "sigma_s_base",    sigma_s_base_);
  node->get_parameter(name_ + "." + "sigma_r",         sigma_r_);
  node->get_parameter(name_ + "." + "speed_factor",    speed_factor_);

  // ZED ObjectsStamped 토픽 구독
  objects_sub_ = node->create_subscription<zed_msgs::msg::ObjectsStamped>(
    objects_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SocialCostmapLayer::objectsCallback, this, std::placeholders::_1));

  current_ = true;
}

void SocialCostmapLayer::objectsCallback(
  const zed_msgs::msg::ObjectsStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(humans_mutex_);
  humans_.clear();
  
  for (const auto & zed_obj : msg->objects) {
    // Label 확인 및 Tracking이 유효한 객체만 필터링 (0: OFF, 3: TERMINATE)
    if (zed_obj.label != "Person" || zed_obj.tracking_state == 0 || zed_obj.tracking_state == 3) {
      continue;
    }

    Human h;
    h.x = zed_obj.position[0];
    h.y = zed_obj.position[1];
    
    // 1. ZED 속도 벡터를 이용해 Speed와 Yaw 계산
    // 노이즈 방지를 위해 유효성(isfinite) 체크
    if (std::isfinite(zed_obj.velocity[0]) && std::isfinite(zed_obj.velocity[1])) {
      h.speed = std::hypot(zed_obj.velocity[0], zed_obj.velocity[1]);
    } else {
      h.speed = 0.0;
    }

    // 속도가 0.1m/s 이상일 때만 진행 방향 산출 (정지 시 흔들림 방지)
    if (h.speed > 0.1) {
      h.yaw = std::atan2(zed_obj.velocity[1], zed_obj.velocity[0]);
    } else {
      h.yaw = 0.0; 
      h.speed = 0.0; // 정지 상태로 간주
    }

    // 2. [핵심 아이디어] ZED 3D Bounding Box의 Y축 너비 반영
    // (일반적인 ZED 좌표계 기준 dimensions_3d[1]이 좌우 너비)
    // 사람의 실제 폭 절반(너비/2)에 기본 여유 공간(sigma_s_base_)을 더함
    double human_width = (std::isfinite(zed_obj.dimensions_3d[1]) && zed_obj.dimensions_3d[1] > 0.1) 
                         ? zed_obj.dimensions_3d[1] 
                         : 0.5; // 디폴트 50cm
    h.sigma_s_dynamic = sigma_s_base_ + (human_width / 2.0);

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

  for (const auto & h : humans_) {
    // 동적 속도 및 너비가 반영된 마진 계산
    double sigma_front = sigma_h_ + (h.speed * speed_factor_ * sigma_h_);
    double margin = std::max({sigma_front, h.sigma_s_dynamic, sigma_r_}) * 3.0;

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

  for (const auto & h : humans_) {
    double sigma_front = sigma_h_ + (h.speed * speed_factor_ * sigma_h_);
    double margin = std::max({sigma_front, h.sigma_s_dynamic, sigma_r_}) * 3.0;

    int ci_min = std::max(min_i, static_cast<int>((h.x - margin - ox) / res));
    int ci_max = std::min(max_i, static_cast<int>((h.x + margin - ox) / res) + 1);
    int cj_min = std::max(min_j, static_cast<int>((h.y - margin - oy) / res));
    int cj_max = std::min(max_j, static_cast<int>((h.y + margin - oy) / res) + 1);

    for (int j = cj_min; j < cj_max; ++j) {
      for (int i = ci_min; i < ci_max; ++i) {
        double wx = ox + (i + 0.5) * res;
        double wy = oy + (j + 0.5) * res;

        // agfCost 호출 시 Human 구조체 자체를 넘김
        unsigned char cost = agfCost(wx - h.x, wy - h.y, h);
        unsigned char current = master_grid.getCost(i, j);

        if (cost > current) {
          master_grid.setCost(i, j, cost);
        }
      }
    }
  }
}

unsigned char SocialCostmapLayer::agfCost(double dx, double dy, const Human & h)
{
  double lx, ly;
  double sigma_x, sigma_y;

  // 1. 사람이 정지해 있을 때 (속도 < 0.1m/s)
  if (h.speed < 0.1) {
    lx = dx;
    ly = dy;
    // 방향성이 없으므로, 실제 사람의 너비(sigma_s_dynamic)를 반경으로 하는 원형 코스트 생성
    sigma_x = h.sigma_s_dynamic;
    sigma_y = h.sigma_s_dynamic;
  } 
  // 2. 사람이 이동 중일 때
  else {
    double c  = std::cos(h.yaw);
    double s  = std::sin(h.yaw);
    lx =  dx * c + dy * s;
    ly = -dx * s + dy * c;

    double sigma_front = sigma_h_ + (h.speed * speed_factor_ * sigma_h_);
    sigma_x = (lx >= 0.0) ? sigma_front : sigma_r_;
    
    // 측면 가중치에 동적 너비 반영!
    sigma_y = h.sigma_s_dynamic; 
  }

  double gauss = std::exp(
    -0.5 * ((lx / sigma_x) * (lx / sigma_x) +
            (ly / sigma_y) * (ly / sigma_y)));

  // discomfort [0,1] → Nav2 cost [0,252]
  // (원문 코드의 252.0 * 2.0은 252를 넘기는 오버플로우 위험이 있어 252.0으로 클램핑)
  double final_cost = gauss * 252.0;
  return static_cast<unsigned char>(std::min(final_cost, 252.0));
}

}  // namespace social_costmap_layer
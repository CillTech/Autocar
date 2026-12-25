#ifndef RISK_ASTAR_PLANNER__RISK_ASTAR_PLANNER_HPP_
#define RISK_ASTAR_PLANNER__RISK_ASTAR_PLANNER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace risk_astar_planner
{

struct RiskZone
{
  double x;
  double y;
  double sigma;
  double amplitude;
};

class RiskAStarPlanner : public nav2_core::GlobalPlanner
{
public:
  RiskAStarPlanner() = default;
  ~RiskAStarPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  double computeZoneRisk(double wx, double wy) const;
  double computeCellRisk(unsigned char cost, double wx, double wy) const;
  void publishRiskMap();

  std::shared_ptr<tf2_ros::Buffer> tf_;
  nav2_util::LifecycleNode::SharedPtr node_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string global_frame_;
  std::string name_;

  // Risk-Aware A* parameters:
  //   g(n) = g(p) + d(p, n) * (1 + risk_weight * R(n))
  //   R(n) = clamp(obstacle_weight * R_obs + zone_weight * R_zone + turn_weight * R_turn, 0, 1)
  double risk_weight_{3.0};
  double obstacle_weight_{0.7};
  double clearance_power_{2.0};
  double zone_weight_{0.8};
  double turn_weight_{0.25};
  int lethal_cost_threshold_{253};
  bool allow_unknown_{false};
  bool publish_risk_map_{true};
  std::vector<RiskZone> risk_zones_;

  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr risk_map_pub_;
};

}  // namespace risk_astar_planner

#endif  // RISK_ASTAR_PLANNER__RISK_ASTAR_PLANNER_HPP_


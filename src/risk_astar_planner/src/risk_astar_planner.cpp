#include "risk_astar_planner/risk_astar_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace risk_astar_planner
{

namespace
{

struct QueueNode
{
  int idx;
  double f;
  bool operator>(const QueueNode & other) const
  {
    return f > other.f;
  }
};

constexpr std::array<int, 8> kDx = {1, -1, 0, 0, 1, 1, -1, -1};
constexpr std::array<int, 8> kDy = {0, 0, 1, -1, 1, -1, 1, -1};
constexpr double kSqrt2 = 1.4142135623730951;

}  // namespace

void RiskAStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  name_ = name;
  tf_ = tf;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".risk_weight", rclcpp::ParameterValue(3.0));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".obstacle_weight", rclcpp::ParameterValue(0.7));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".clearance_power", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".zone_weight", rclcpp::ParameterValue(0.8));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".turn_weight", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".lethal_cost_threshold", rclcpp::ParameterValue(253));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".allow_unknown", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".publish_risk_map", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node_, name_ + ".risk_zones", rclcpp::ParameterValue(std::vector<double>{}));

  node_->get_parameter(name_ + ".risk_weight", risk_weight_);
  node_->get_parameter(name_ + ".obstacle_weight", obstacle_weight_);
  node_->get_parameter(name_ + ".clearance_power", clearance_power_);
  node_->get_parameter(name_ + ".zone_weight", zone_weight_);
  node_->get_parameter(name_ + ".turn_weight", turn_weight_);
  node_->get_parameter(name_ + ".lethal_cost_threshold", lethal_cost_threshold_);
  node_->get_parameter(name_ + ".allow_unknown", allow_unknown_);
  node_->get_parameter(name_ + ".publish_risk_map", publish_risk_map_);

  std::vector<double> flat_zones;
  node_->get_parameter(name_ + ".risk_zones", flat_zones);
  risk_zones_.clear();
  for (size_t i = 0; i + 3 < flat_zones.size(); i += 4) {
    if (flat_zones[i + 2] > 0.0) {
      risk_zones_.push_back(RiskZone{
        flat_zones[i], flat_zones[i + 1], flat_zones[i + 2], flat_zones[i + 3]});
    }
  }

  if (publish_risk_map_) {
    risk_map_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/risk_map", rclcpp::QoS(1).transient_local().reliable());
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "Configured RiskAStarPlanner: risk_weight=%.2f, w_obs=%.2f, p=%.2f, "
    "w_zone=%.2f, w_turn=%.2f, zones=%zu",
    risk_weight_, obstacle_weight_, clearance_power_, zone_weight_,
    turn_weight_, risk_zones_.size());
}

void RiskAStarPlanner::cleanup()
{
  risk_map_pub_.reset();
}

void RiskAStarPlanner::activate()
{
  if (risk_map_pub_) {
    risk_map_pub_->on_activate();
  }
}

void RiskAStarPlanner::deactivate()
{
  if (risk_map_pub_) {
    risk_map_pub_->on_deactivate();
  }
}

// ============================================================================
// HÀM LÕI TÍNH RỦI RO R(n) CHO TỪNG Ô BẢN ĐỒ
// ============================================================================

double RiskAStarPlanner::computeZoneRisk(double wx, double wy) const
{
  // Tính mức rủi ro vùng nhạy cảm (hành lang đông, ngã tư, trước thang máy) theo hàm Gaussian
  double r_zone = 0.0;
  for (const auto & z : risk_zones_) {
    const double dx = wx - z.x;
    const double dy = wy - z.y;
    const double d2 = dx * dx + dy * dy;
    const double val = z.amplitude * std::exp(-d2 / (2.0 * z.sigma * z.sigma));
    if (val > r_zone) {
      r_zone = val;
    }
  }
  return std::clamp(r_zone, 0.0, 1.0);
}

double RiskAStarPlanner::computeCellRisk(unsigned char cost, double wx, double wy) const
{
  // Kết hợp rủi ro gần vật cản (từ costmap inflation) + rủi ro vùng đông người
  double r_obs = 0.0;
  if (cost != nav2_costmap_2d::NO_INFORMATION && cost > 0) {
    const double norm = std::min(1.0, static_cast<double>(cost) / 252.0);
    r_obs = std::pow(norm, clearance_power_);
  }
  const double r_zone = computeZoneRisk(wx, wy);
  return std::clamp(obstacle_weight_ * r_obs + zone_weight_ * r_zone, 0.0, 1.0);
}

void RiskAStarPlanner::publishRiskMap()
{
  if (!risk_map_pub_ || !risk_map_pub_->is_activated() || !costmap_) {
    return;
  }
  const unsigned int sx = costmap_->getSizeInCellsX();
  const unsigned int sy = costmap_->getSizeInCellsY();
  const double res = costmap_->getResolution();

  nav_msgs::msg::OccupancyGrid grid;
  grid.header.stamp = node_->now();
  grid.header.frame_id = global_frame_;
  grid.info.resolution = static_cast<float>(res);
  grid.info.width = sx;
  grid.info.height = sy;
  grid.info.origin.position.x = costmap_->getOriginX();
  grid.info.origin.position.y = costmap_->getOriginY();
  grid.info.origin.orientation.w = 1.0;
  grid.data.resize(static_cast<size_t>(sx) * sy, 0);

  for (unsigned int y = 0; y < sy; ++y) {
    for (unsigned int x = 0; x < sx; ++x) {
      const unsigned char cost = costmap_->getCost(x, y);
      const size_t idx = static_cast<size_t>(y) * sx + x;
      if (cost == nav2_costmap_2d::NO_INFORMATION) {
        grid.data[idx] = -1;
      } else if (cost >= lethal_cost_threshold_) {
        grid.data[idx] = 100;
      } else {
        double wx = 0.0;
        double wy = 0.0;
        costmap_->mapToWorld(x, y, wx, wy);
        const double r = computeCellRisk(cost, wx, wy);
        grid.data[idx] = static_cast<int8_t>(std::round(r * 99.0));
      }
    }
  }
  risk_map_pub_->publish(grid);
}

nav_msgs::msg::Path RiskAStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  nav_msgs::msg::Path global_path;
  global_path.header.stamp = node_->now();
  global_path.header.frame_id = global_frame_;

  if (!costmap_) {
    return global_path;
  }

  unsigned int start_x = 0, start_y = 0, goal_x = 0, goal_y = 0;
  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_x, start_y)) {
    RCLCPP_WARN(node_->get_logger(), "Start pose is outside the costmap");
    return global_path;
  }
  if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_x, goal_y)) {
    RCLCPP_WARN(node_->get_logger(), "Goal pose is outside the costmap");
    return global_path;
  }

  const int sx = static_cast<int>(costmap_->getSizeInCellsX());
  const int sy = static_cast<int>(costmap_->getSizeInCellsY());
  const int total = sx * sy;
  const double res = costmap_->getResolution();

  auto to_idx = [sx](int x, int y) {return y * sx + x;};

  const int start_idx = to_idx(static_cast<int>(start_x), static_cast<int>(start_y));
  const int goal_idx = to_idx(static_cast<int>(goal_x), static_cast<int>(goal_y));

  if (publish_risk_map_) {
    publishRiskMap();
  }

  std::vector<double> g_score(total, std::numeric_limits<double>::infinity());
  std::vector<int> parent(total, -1);
  std::vector<int8_t> closed(total, 0);

  auto heuristic = [gx = static_cast<int>(goal_x), gy = static_cast<int>(goal_y), res](
    int x, int y)
    {
      const double dx = std::abs(x - gx);
      const double dy = std::abs(y - gy);
      // Octile distance (admissible for 8-connected grid)
      return (dx + dy + (kSqrt2 - 2.0) * std::min(dx, dy)) * res;
    };

  std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> open;
  g_score[start_idx] = 0.0;
  open.push(QueueNode{start_idx, heuristic(static_cast<int>(start_x), static_cast<int>(start_y))});

  bool found = false;
  while (!open.empty()) {
    const QueueNode cur = open.top();
    open.pop();

    if (closed[cur.idx]) {
      continue;
    }
    closed[cur.idx] = 1;

    if (cur.idx == goal_idx) {
      found = true;
      break;
    }

    const int cx = cur.idx % sx;
    const int cy = cur.idx / sx;
    const int p_idx = parent[cur.idx];
    int pdx = 0, pdy = 0;
    if (p_idx >= 0) {
      pdx = cx - (p_idx % sx);
      pdy = cy - (p_idx / sx);
    }

    for (size_t k = 0; k < 8; ++k) {
      const int nx = cx + kDx[k];
      const int ny = cy + kDy[k];
      if (nx < 0 || ny < 0 || nx >= sx || ny >= sy) {
        continue;
      }

      const int n_idx = to_idx(nx, ny);
      if (closed[n_idx]) {
        continue;
      }

      const unsigned char cost = costmap_->getCost(
        static_cast<unsigned int>(nx), static_cast<unsigned int>(ny));
      if (cost == nav2_costmap_2d::NO_INFORMATION && !allow_unknown_) {
        continue;
      }
      if (cost >= lethal_cost_threshold_ && n_idx != goal_idx) {
        continue;
      }

      // Chặn đi chéo cắt góc xuyên qua ô vật cản lethal (tránh quẹt mép cửa/tường)
      if (kDx[k] != 0 && kDy[k] != 0) {
        const unsigned char c1 = costmap_->getCost(
          static_cast<unsigned int>(cx + kDx[k]), static_cast<unsigned int>(cy));
        const unsigned char c2 = costmap_->getCost(
          static_cast<unsigned int>(cx), static_cast<unsigned int>(cy + kDy[k]));
        if (c1 >= lethal_cost_threshold_ || c2 >= lethal_cost_threshold_) {
          continue;
        }
      }

      double wx = 0.0, wy = 0.0;
      costmap_->mapToWorld(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny), wx, wy);

      // Chi phí cạnh: g_mới = g_cũ + dist * (1 + risk_weight * total_risk)
      // Phạt thêm turn_risk khi đổi hướng để ưu tiên đi thẳng tới tâm cửa rồi mới cua
      const double base_risk = computeCellRisk(cost, wx, wy);
      double turn_risk = 0.0;
      if (p_idx >= 0 && (kDx[k] != pdx || kDy[k] != pdy)) {
        turn_risk = 1.0;
      }
      const double total_risk = std::clamp(base_risk + turn_weight_ * turn_risk, 0.0, 1.0);

      const double step_dist = (kDx[k] != 0 && kDy[k] != 0) ? (kSqrt2 * res) : res;
      const double tentative_g = g_score[cur.idx] + step_dist * (1.0 + risk_weight_ * total_risk);

      if (tentative_g < g_score[n_idx]) {
        g_score[n_idx] = tentative_g;
        parent[n_idx] = cur.idx;
        const double f = tentative_g + heuristic(nx, ny);
        open.push(QueueNode{n_idx, f});
      }
    }
  }

  if (!found) {
    RCLCPP_WARN(node_->get_logger(), "RiskAStarPlanner failed to find a valid path");
    return global_path;
  }

  std::vector<int> rev;
  for (int v = goal_idx; v != -1; v = parent[v]) {
    rev.push_back(v);
  }
  std::reverse(rev.begin(), rev.end());

  global_path.poses.reserve(rev.size());
  for (int idx : rev) {
    const int mx = idx % sx;
    const int my = idx / sx;
    double wx = 0.0, wy = 0.0;
    costmap_->mapToWorld(static_cast<unsigned int>(mx), static_cast<unsigned int>(my), wx, wy);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = global_path.header;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    global_path.poses.push_back(pose);
  }

  if (!global_path.poses.empty()) {
    global_path.poses.back().pose.orientation = goal.pose.orientation;
  }

  RCLCPP_INFO(
    node_->get_logger(),
    "RiskAStarPlanner path found: %zu poses, risk_cost=%.2f m",
    global_path.poses.size(), g_score[goal_idx]);

  return global_path;
}

}  // namespace risk_astar_planner

PLUGINLIB_EXPORT_CLASS(risk_astar_planner::RiskAStarPlanner, nav2_core::GlobalPlanner)


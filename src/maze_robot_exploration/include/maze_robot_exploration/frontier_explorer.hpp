#ifndef MAZE_ROBOT_EXPLORATION__FRONTIER_EXPLORER_HPP_
#define MAZE_ROBOT_EXPLORATION__FRONTIER_EXPLORER_HPP_

#include <optional>
#include <unordered_map>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"

namespace maze_robot_exploration
{

struct Candidate
{
  int cell_idx = 0;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  int bfs_dist = 0;
  int cluster_size = 0;
};

class FrontierExplorer
{
public:
  FrontierExplorer() = default;

  std::vector<int> extractFrontierCells(const nav_msgs::msg::OccupancyGrid & map) const;
  std::vector<std::vector<int>> clusterFrontiers(
    const nav_msgs::msg::OccupancyGrid & map,
    const std::vector<int> & frontier_cells) const;
  std::vector<int> bfsDistanceFrom(
    const nav_msgs::msg::OccupancyGrid & map, int start_idx) const;
  int snapToNearestFree(const nav_msgs::msg::OccupancyGrid & map,
                        int cx, int cy) const;
  void cellToWorld(const nav_msgs::msg::OccupancyGrid & map, int idx,
                   double & wx, double & wy) const;
  int worldToCell(const nav_msgs::msg::OccupancyGrid & map,
                  double wx, double wy) const;

  std::optional<Candidate> selectNextTarget(
    const nav_msgs::msg::OccupancyGrid & map,
    double robot_x, double robot_y,
    const std::unordered_map<int, double> & suppressed_until_sec) const;
};

}  // namespace maze_robot_exploration

#endif  // MAZE_ROBOT_EXPLORATION__FRONTIER_EXPLORER_HPP_
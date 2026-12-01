#include "maze_robot_exploration/frontier_explorer.hpp"

#include <algorithm>
#include <cmath>
#include <queue>

namespace maze_robot_exploration
{

namespace
{
constexpr int8_t FREE     = 0;
constexpr int8_t OCCUPIED = 100;
constexpr int8_t UNKNOWN  = -1;
}

std::vector<int> FrontierExplorer::extractFrontierCells(
  const nav_msgs::msg::OccupancyGrid & map) const
{
  std::vector<int> frontiers;
  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  const int8_t * data = map.data.data();
  const int dr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  const int dc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      int idx = r * w + c;
      if (data[idx] != FREE) continue;
      for (int k = 0; k < 8; ++k) {
        int nr = r + dr[k];
        int nc = c + dc[k];
        if (nr < 0 || nr >= h || nc < 0 || nc >= w) continue;
        if (data[nr * w + nc] == UNKNOWN) {
          frontiers.push_back(idx);
          break;
        }
      }
    }
  }
  return frontiers;
}

std::vector<std::vector<int>> FrontierExplorer::clusterFrontiers(
  const nav_msgs::msg::OccupancyGrid & map,
  const std::vector<int> & frontier_cells) const
{
  std::vector<std::vector<int>> clusters;
  if (frontier_cells.empty()) return clusters;

  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  std::vector<char> visited(map.data.size(), 0);
  std::vector<char> is_frontier(map.data.size(), 0);
  for (int idx : frontier_cells) is_frontier[idx] = 1;

  const int dr[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
  const int dc[8] = {-1, 0, 1, -1, 1, -1, 0, 1};

  for (int seed : frontier_cells) {
    if (visited[seed]) continue;
    std::vector<int> cluster;
    std::queue<int> q;
    q.push(seed);
    visited[seed] = 1;
    while (!q.empty()) {
      int cur = q.front(); q.pop();
      cluster.push_back(cur);
      int r = cur / w;
      int c = cur % w;
      for (int k = 0; k < 8; ++k) {
        int nr = r + dr[k];
        int nc = c + dc[k];
        if (nr < 0 || nr >= h || nc < 0 || nc >= w) continue;
        int nidx = nr * w + nc;
        if (visited[nidx] || !is_frontier[nidx]) continue;
        visited[nidx] = 1;
        q.push(nidx);
      }
    }
    clusters.push_back(std::move(cluster));
  }
  return clusters;
}

std::vector<int> FrontierExplorer::bfsDistanceFrom(
  const nav_msgs::msg::OccupancyGrid & map, int start_idx) const
{
  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  std::vector<int> dist(map.data.size(), -1);
  if (start_idx < 0 || start_idx >= static_cast<int>(map.data.size())) return dist;
  if (map.data[start_idx] == OCCUPIED) return dist;

  std::queue<int> q;
  dist[start_idx] = 0;
  q.push(start_idx);
  const int dr[4] = {-1, 1, 0, 0};
  const int dc[4] = {0, 0, -1, 1};

  while (!q.empty()) {
    int cur = q.front(); q.pop();
    int r = cur / w;
    int c = cur % w;
    for (int k = 0; k < 4; ++k) {
      int nr = r + dr[k];
      int nc = c + dc[k];
      if (nr < 0 || nr >= h || nc < 0 || nc >= w) continue;
      int nidx = nr * w + nc;
      if (dist[nidx] != -1) continue;
      if (map.data[nidx] == OCCUPIED) continue;
      dist[nidx] = dist[cur] + 1;
      q.push(nidx);
    }
  }
  return dist;
}

int FrontierExplorer::snapToNearestFree(const nav_msgs::msg::OccupancyGrid & map,
                                        int cx, int cy) const
{
  const int w = static_cast<int>(map.info.width);
  const int h = static_cast<int>(map.info.height);
  if (cx < 0 || cx >= w || cy < 0 || cy >= h) return -1;

  int start = cy * w + cx;
  if (map.data[start] == FREE) return start;

  std::vector<char> visited(map.data.size(), 0);
  std::queue<int> q;
  q.push(start);
  visited[start] = 1;
  const int dr[4] = {-1, 1, 0, 0};
  const int dc[4] = {0, 0, -1, 1};

  while (!q.empty()) {
    int cur = q.front(); q.pop();
    if (map.data[cur] == FREE) return cur;
    int r = cur / w;
    int c = cur % w;
    for (int k = 0; k < 4; ++k) {
      int nr = r + dr[k];
      int nc = c + dc[k];
      if (nr < 0 || nr >= h || nc < 0 || nc >= w) continue;
      int nidx = nr * w + nc;
      if (visited[nidx]) continue;
      visited[nidx] = 1;
      q.push(nidx);
    }
  }
  return -1;
}

void FrontierExplorer::cellToWorld(const nav_msgs::msg::OccupancyGrid & map, int idx,
                                   double & wx, double & wy) const
{
  int w = static_cast<int>(map.info.width);
  int r = idx / w;
  int c = idx % w;
  wx = map.info.origin.position.x + (c + 0.5) * map.info.resolution;
  wy = map.info.origin.position.y + (r + 0.5) * map.info.resolution;
}

int FrontierExplorer::worldToCell(const nav_msgs::msg::OccupancyGrid & map,
                                  double wx, double wy) const
{
  double dx = wx - map.info.origin.position.x;
  double dy = wy - map.info.origin.position.y;
  int c = static_cast<int>(dx / map.info.resolution);
  int r = static_cast<int>(dy / map.info.resolution);
  if (r < 0 || r >= static_cast<int>(map.info.height)) return -1;
  if (c < 0 || c >= static_cast<int>(map.info.width)) return -1;
  return r * static_cast<int>(map.info.width) + c;
}

std::optional<Candidate> FrontierExplorer::selectNextTarget(
  const nav_msgs::msg::OccupancyGrid & map,
  double robot_x, double robot_y,
  const std::unordered_map<int, double> & suppressed_until_sec) const
{
  if (map.data.empty()) return std::nullopt;
  auto frontiers = extractFrontierCells(map);
  if (frontiers.empty()) return std::nullopt;
  auto clusters = clusterFrontiers(map, frontiers);
  if (clusters.empty()) return std::nullopt;

  int robot_idx = worldToCell(map, robot_x, robot_y);
  if (robot_idx < 0) return std::nullopt;
  robot_idx = snapToNearestFree(map, robot_idx % static_cast<int>(map.info.width),
                                robot_idx / static_cast<int>(map.info.width));
  if (robot_idx < 0) return std::nullopt;

  auto bfs = bfsDistanceFrom(map, robot_idx);

  struct Ranked { Candidate cand; double score; };
  std::vector<Ranked> ranked;

  for (const auto & cluster : clusters) {
    if (cluster.empty()) continue;
    long sx = 0, sy = 0;
    for (int idx : cluster) {
      sx += idx % static_cast<int>(map.info.width);
      sy += idx / static_cast<int>(map.info.width);
    }
    int cx = static_cast<int>(sx / static_cast<long>(cluster.size()));
    int cy = static_cast<int>(sy / static_cast<long>(cluster.size()));
    int snapped = snapToNearestFree(map, cx, cy);
    if (snapped < 0) continue;
    if (bfs[snapped] < 0) continue;

    bool suppressed = false;
    for (int idx : cluster) {
      if (suppressed_until_sec.find(idx) != suppressed_until_sec.end()) {
        suppressed = true;
        break;
      }
    }
    if (suppressed) continue;

    Candidate cand;
    cand.cell_idx = snapped;
    cellToWorld(map, snapped, cand.x, cand.y);
    cand.bfs_dist = bfs[snapped];
    cand.cluster_size = static_cast<int>(cluster.size());
    cand.yaw = std::atan2(cand.y - robot_y, cand.x - robot_x);
    double score = static_cast<double>(cand.bfs_dist) / std::max(1, cand.cluster_size);
    ranked.push_back({cand, score});
  }

  if (ranked.empty()) return std::nullopt;
  auto best = std::min_element(ranked.begin(), ranked.end(),
    [](const Ranked & a, const Ranked & b) { return a.score < b.score; });
  return best->cand;
}

}  // namespace maze_robot_exploration
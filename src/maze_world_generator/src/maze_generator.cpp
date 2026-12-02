#include "maze_world_generator/maze_generator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <queue>
#include <stdexcept>

namespace maze_world_generator
{

MazeGenerator::MazeGenerator(const MazeParams & params)
: params_(params), rng_(params.seed)
{
  if (params_.rows % 2 == 0 || params_.cols % 2 == 0) {
    throw std::invalid_argument("rows and cols must be odd");
  }
}

void MazeGenerator::carve(Maze & maze, int r, int c)
{
  maze.grid[r][c] = 0;
  std::array<std::pair<int, int>, 4> dirs = {{{-2, 0}, {2, 0}, {0, -2}, {0, 2}}};
  std::shuffle(dirs.begin(), dirs.end(), rng_);

  for (auto [dr, dc] : dirs) {
    int nr = r + dr;
    int nc = c + dc;
    if (nr <= 0 || nr >= maze.rows - 1 || nc <= 0 || nc >= maze.cols - 1) continue;
    if (maze.grid[nr][nc] != 1) continue;
    maze.grid[r + dr / 2][c + dc / 2] = 0;
    carve(maze, nr, nc);
  }
}

Maze MazeGenerator::generate()
{
  Maze maze;
  maze.rows = params_.rows;
  maze.cols = params_.cols;
  maze.grid.assign(maze.rows, std::vector<int>(maze.cols, 1));
  maze.start_r = 1;
  maze.start_c = 1;
  maze.goal_r = maze.rows - 2;
  maze.goal_c = maze.cols - 2;
  carve(maze, 1, 1);
  return maze;
}

bool MazeGenerator::validateConnectivity(const Maze & maze, int & shortest_steps) const
{
  std::vector<std::vector<int>> dist(maze.rows, std::vector<int>(maze.cols, -1));
  std::queue<std::pair<int, int>> q;
  dist[maze.start_r][maze.start_c] = 0;
  q.push({maze.start_r, maze.start_c});

  const int dr[4] = {-1, 1, 0, 0};
  const int dc[4] = {0, 0, -1, 1};

  while (!q.empty()) {
    auto [r, c] = q.front();
    q.pop();
    for (int i = 0; i < 4; ++i) {
      int nr = r + dr[i];
      int nc = c + dc[i];
      if (nr < 0 || nr >= maze.rows || nc < 0 || nc >= maze.cols) continue;
      if (maze.grid[nr][nc] != 0 || dist[nr][nc] != -1) continue;
      dist[nr][nc] = dist[r][c] + 1;
      q.push({nr, nc});
    }
  }
  shortest_steps = dist[maze.goal_r][maze.goal_c];
  return shortest_steps >= 0;
}

void MazeGenerator::exportSdfWorld(const Maze & maze, const std::string & path) const
{
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot open " + path);

  const double cs = params_.cell_size;
  const double origin_x = -(maze.cols * cs) / 2.0;
  const double origin_y = -(maze.rows * cs) / 2.0;

  out << "<?xml version=\"1.0\"?>\n";
  out << "<sdf version=\"1.9\">\n";
  out << "<world name=\"maze_world\">\n";
  out << "  <scene>\n";
  out << "    <ambient>0.6 0.6 0.6 1</ambient>\n";
  out << "    <background>0.7 0.7 0.7 1</background>\n";
  out << "    <shadows>false</shadows>\n";
  out << "  </scene>\n";
  out << "  <physics name=\"1ms\" type=\"ignored\">\n";
  out << "    <max_step_size>0.001</max_step_size>\n";
  out << "    <real_time_factor>1.0</real_time_factor>\n";
  out << "  </physics>\n";
  out << "  <plugin filename=\"gz-sim-physics-system\" name=\"gz::sim::systems::Physics\"/>\n";
  out << "  <plugin filename=\"gz-sim-user-commands-system\" name=\"gz::sim::systems::UserCommands\"/>\n";
  out << "  <plugin filename=\"gz-sim-scene-broadcaster-system\" name=\"gz::sim::systems::SceneBroadcaster\"/>\n";
  out << "  <plugin filename=\"gz-sim-sensors-system\" name=\"gz::sim::systems::Sensors\">\n";
  out << "    <render_engine>ogre2</render_engine>\n";
  out << "  </plugin>\n";

  out << "  <light type=\"directional\" name=\"sun\">\n";
  out << "    <cast_shadows>true</cast_shadows>\n";
  out << "    <pose>0 0 10 0 0 0</pose>\n";
  out << "    <diffuse>0.8 0.8 0.8 1</diffuse>\n";
  out << "    <specular>0.2 0.2 0.2 1</specular>\n";
  out << "    <direction>-0.5 0.1 -0.9</direction>\n";
  out << "  </light>\n";

  out << "  <model name=\"ground_plane\">\n";
  out << "    <static>true</static>\n";
  out << "    <link name=\"link\">\n";
  out << "      <collision name=\"collision\">\n";
  out << "        <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>\n";
  out << "      </collision>\n";
  out << "      <visual name=\"visual\">\n";
  out << "        <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>\n";
  out << "        <material><ambient>0.8 0.8 0.8 1</ambient>"
         "<diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>\n";
  out << "      </visual>\n";
  out << "    </link>\n";
  out << "  </model>\n";

  std::vector<std::vector<bool>> used(maze.rows, std::vector<bool>(maze.cols, false));
  int wall_id = 0;

  // 水平合并：连续墙格合成一个长 box
  for (int r = 0; r < maze.rows; ++r) {
    for (int c = 0; c < maze.cols; ++c) {
      if (maze.grid[r][c] != 1 || used[r][c]) continue;
      int c_end = c;
      while (c_end + 1 < maze.cols && maze.grid[r][c_end + 1] == 1 && !used[r][c_end + 1]) ++c_end;
      if (c_end - c + 1 < 2) continue;

      for (int k = c; k <= c_end; ++k) used[r][k] = true;
      double cx = origin_x + (c + c_end + 1) * 0.5 * cs;
      double cy = origin_y + (r + 0.5) * cs;
      double sx = (c_end - c + 1) * cs;
      double sy = cs;

      out << "  <model name=\"wall_h_" << wall_id++ << "\">\n";
      out << "    <static>true</static>\n";
      out << "    <pose>" << cx << " " << cy << " " << params_.wall_height / 2.0 << " 0 0 0</pose>\n";
      out << "    <link name=\"link\">\n";
      out << "      <collision name=\"c\"><geometry><box><size>"
          << sx << " " << sy << " " << params_.wall_height << "</size></box></geometry></collision>\n";
      out << "      <visual name=\"v\"><geometry><box><size>"
          << sx << " " << sy << " " << params_.wall_height << "</size></box></geometry>\n";
      out << "        <material><ambient>0.5 0.5 0.5 1</ambient>"
             "<diffuse>0.6 0.6 0.6 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>\n";
      out << "      </visual>\n";
      out << "    </link>\n";
      out << "  </model>\n";
    }
  }

  // 垂直合并：处理剩下的单格墙
  for (int c = 0; c < maze.cols; ++c) {
    for (int r = 0; r < maze.rows; ++r) {
      if (maze.grid[r][c] != 1 || used[r][c]) continue;
      int r_end = r;
      while (r_end + 1 < maze.rows && maze.grid[r_end + 1][c] == 1 && !used[r_end + 1][c]) ++r_end;
      for (int k = r; k <= r_end; ++k) used[k][c] = true;

      double cx = origin_x + (c + 0.5) * cs;
      double cy = origin_y + (r + r_end + 1) * 0.5 * cs;
      double sx = cs;
      double sy = (r_end - r + 1) * cs;

      out << "  <model name=\"wall_v_" << wall_id++ << "\">\n";
      out << "    <static>true</static>\n";
      out << "    <pose>" << cx << " " << cy << " " << params_.wall_height / 2.0 << " 0 0 0</pose>\n";
      out << "    <link name=\"link\">\n";
      out << "      <collision name=\"c\"><geometry><box><size>"
          << sx << " " << sy << " " << params_.wall_height << "</size></box></geometry></collision>\n";
      out << "      <visual name=\"v\"><geometry><box><size>"
          << sx << " " << sy << " " << params_.wall_height << "</size></box></geometry>\n";
      out << "        <material><ambient>0.5 0.5 0.5 1</ambient>"
             "<diffuse>0.6 0.6 0.6 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>\n";
      out << "      </visual>\n";
      out << "    </link>\n";
      out << "  </model>\n";
    }
  }

  out << "</world>\n</sdf>\n";
}

void MazeGenerator::exportSpawnYaml(const Maze & maze, const std::string & path) const
{
  const double cs = params_.cell_size;
  const double origin_x = -(maze.cols * cs) / 2.0;
  const double origin_y = -(maze.rows * cs) / 2.0;

  double x = origin_x + (maze.start_c + 0.5) * cs;
  double y = origin_y + (maze.start_r + 0.5) * cs;

  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot open " + path);
  out << "spawn:\n";
  out << "  x: " << std::fixed << std::setprecision(4) << x << "\n";
  out << "  y: " << std::fixed << std::setprecision(4) << y << "\n";
  out << "  z: 0.05\n";
  out << "  yaw: 0.0\n";
  out << "goal:\n";
  out << "  x: " << std::fixed << std::setprecision(4)
      << (origin_x + (maze.goal_c + 0.5) * cs) << "\n";
  out << "  y: " << std::fixed << std::setprecision(4)
      << (origin_y + (maze.goal_r + 0.5) * cs) << "\n";
}

void MazeGenerator::exportOccupancyMap(const Maze & maze,
                                       const std::string & pgm_path,
                                       const std::string & yaml_path) const
{
  const double cs = params_.cell_size;
  const double res = params_.map_resolution;
  const int w = static_cast<int>(std::round(maze.cols * cs / res));
  const int h = static_cast<int>(std::round(maze.rows * cs / res));

  std::vector<uint8_t> img(static_cast<size_t>(w) * h, 254);

  for (int mr = 0; mr < maze.rows; ++mr) {
    for (int mc = 0; mc < maze.cols; ++mc) {
      if (maze.grid[mr][mc] != 1) continue;
      int px0 = static_cast<int>(mc * cs / res);
      int py0 = static_cast<int>(mr * cs / res);
      int px1 = static_cast<int>((mc + 1) * cs / res);
      int py1 = static_cast<int>((mr + 1) * cs / res);
      for (int y = py0; y < py1 && y < h; ++y) {
        for (int x = px0; x < px1 && x < w; ++x) {
          img[static_cast<size_t>(h - 1 - y) * w + x] = 0;
        }
      }
    }
  }

  std::ofstream pgm(pgm_path, std::ios::binary);
  if (!pgm) throw std::runtime_error("cannot open " + pgm_path);
  pgm << "P5\n" << w << " " << h << "\n255\n";
  pgm.write(reinterpret_cast<const char *>(img.data()), static_cast<std::streamsize>(img.size()));

  std::ofstream yml(yaml_path);
  if (!yml) throw std::runtime_error("cannot open " + yaml_path);
  const double origin_x = -(maze.cols * cs) / 2.0;
  const double origin_y = -(maze.rows * cs) / 2.0;
  yml << "image: " << pgm_path << "\n";
  yml << "resolution: " << res << "\n";
  yml << "origin: [" << origin_x << ", " << origin_y << ", 0.0]\n";
  yml << "negate: 0\n";
  yml << "occupied_thresh: 0.65\n";
  yml << "free_thresh: 0.196\n";
}

}  // namespace maze_world_generator
#ifndef MAZE_WORLD_GENERATOR__MAZE_GENERATOR_HPP_
#define MAZE_WORLD_GENERATOR__MAZE_GENERATOR_HPP_

#include <random>
#include <string>
#include <vector>

namespace maze_world_generator
{

struct Maze
{
  int rows = 0;
  int cols = 0;
  std::vector<std::vector<int>> grid;   // 1 = wall, 0 = free
  int start_r = 1;
  int start_c = 1;
  int goal_r = 0;
  int goal_c = 0;
};

struct MazeParams
{
  int rows = 21;
  int cols = 21;
  unsigned seed = 42;
  double cell_size = 0.4;
  double wall_height = 1.0;
  double map_resolution = 0.05;
  std::string output_dir = "/tmp/maze_out";
};

class MazeGenerator
{
public:
  explicit MazeGenerator(const MazeParams & params);

  Maze generate();
  bool validateConnectivity(const Maze & maze, int & shortest_steps) const;

  void exportSdfWorld(const Maze & maze, const std::string & path) const;
  void exportSpawnYaml(const Maze & maze, const std::string & path) const;
  void exportOccupancyMap(const Maze & maze,
                          const std::string & pgm_path,
                          const std::string & yaml_path) const;

private:
  void carve(Maze & maze, int r, int c);

  MazeParams params_;
  std::mt19937 rng_;
};

}  // namespace maze_world_generator

#endif  // MAZE_WORLD_GENERATOR__MAZE_GENERATOR_HPP_
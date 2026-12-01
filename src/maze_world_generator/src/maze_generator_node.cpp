#include "maze_world_generator/maze_generator.hpp"

#include <filesystem>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace maze_world_generator
{

class MazeGeneratorNode : public rclcpp::Node
{
public:
  MazeGeneratorNode() : rclcpp::Node("maze_generator_node")
  {
    MazeParams p;
    p.rows           = declare_parameter("rows", p.rows);
    p.cols           = declare_parameter("cols", p.cols);
    p.seed           = static_cast<unsigned>(declare_parameter("seed", static_cast<int>(p.seed)));
    p.cell_size      = declare_parameter("cell_size", p.cell_size);
    p.wall_height    = declare_parameter("wall_height", p.wall_height);
    p.map_resolution = declare_parameter("map_resolution", p.map_resolution);
    p.output_dir     = declare_parameter("output_dir", p.output_dir);

    std::filesystem::create_directories(p.output_dir);

    MazeGenerator gen(p);
    Maze maze = gen.generate();

    int steps = 0;
    if (!gen.validateConnectivity(maze, steps)) {
      RCLCPP_ERROR(get_logger(), "Maze not connected (seed=%u), abort", p.seed);
      return;
    }
    RCLCPP_INFO(get_logger(), "Maze %dx%d generated, seed=%u, shortest=%d steps",
                p.rows, p.cols, p.seed, steps);

    const std::string sdf_path   = p.output_dir + "/maze.world.sdf";
    const std::string spawn_path = p.output_dir + "/spawn.yaml";
    const std::string pgm_path   = p.output_dir + "/maze.pgm";
    const std::string yaml_path  = p.output_dir + "/maze.yaml";

    gen.exportSdfWorld(maze, sdf_path);
    gen.exportSpawnYaml(maze, spawn_path);
    gen.exportOccupancyMap(maze, pgm_path, yaml_path);

    RCLCPP_INFO(get_logger(), "Exported: %s, %s, %s, %s",
                sdf_path.c_str(), spawn_path.c_str(), pgm_path.c_str(), yaml_path.c_str());
  }
};

}  // namespace maze_world_generator

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<maze_world_generator::MazeGeneratorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
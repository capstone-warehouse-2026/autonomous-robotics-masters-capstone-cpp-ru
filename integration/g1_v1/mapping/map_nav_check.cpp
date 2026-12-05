#include <nav2_map_server/map_io.hpp>
#include <fstream>
#include <iostream>
#include <iomanip>

int main(int argc, char ** argv)
{
  if (argc != 3 && argc != 4) { std::cerr << "map_nav_check MAP.yaml OUTPUT.json [GRID.int8]\n"; return 2; }
  nav_msgs::msg::OccupancyGrid map;
  const auto params = nav2_map_server::loadMapYaml(argv[1]);
  nav2_map_server::loadMapFromFile(params, map);
  unsigned long free = 0, occupied = 0, unknown = 0, other = 0;
  for (auto cell : map.data) {
    if (cell == -1) ++unknown;
    else if (cell == 0) ++free;
    else if (cell == 100) ++occupied;
    else ++other;
  }
  std::ofstream output(argv[2]);
  output << std::setprecision(12) << "{\n  \"implementation\":\"Nav2 Jazzy nav2_map_server::loadMapFromFile\",\n"
    << "  \"free_thresh\":" << params.free_thresh << ",\n"
    << "  \"width\":" << map.info.width << ",\n  \"height\":" << map.info.height << ",\n"
    << "  \"free\":" << free << ",\n  \"occupied\":" << occupied
    << ",\n  \"unknown\":" << unknown << ",\n  \"other\":" << other << "\n}\n";
  std::cout << "free=" << free << " occupied=" << occupied << " unknown=" << unknown << '\n';
  if (argc == 4) {
    std::ofstream binary(argv[3], std::ios::binary);
    binary.write(reinterpret_cast<const char *>(map.data.data()), map.data.size());
  }
}

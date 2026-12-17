#include "scanner/ply_io.hpp"

#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace scanner {

void write_ply(const std::string& path, const std::vector<ColoredPoint>& points) {
  std::ofstream output(path);
  if (!output) {
    throw std::runtime_error("no se pudo escribir PLY: " + path);
  }
  output << "ply\n";
  output << "format ascii 1.0\n";
  output << "comment scanner3d colored point cloud\n";
  output << "element vertex " << points.size() << '\n';
  output << "property float x\n";
  output << "property float y\n";
  output << "property float z\n";
  output << "property uchar red\n";
  output << "property uchar green\n";
  output << "property uchar blue\n";
  output << "end_header\n";
  output << std::fixed << std::setprecision(6);
  for (const ColoredPoint& point : points) {
    output << point.position.x() << ' ' << point.position.y() << ' '
           << point.position.z() << ' ' << static_cast<int>(point.color[0]) << ' '
           << static_cast<int>(point.color[1]) << ' '
           << static_cast<int>(point.color[2]) << '\n';
  }
  if (!output) {
    throw std::runtime_error("error escribiendo PLY: " + path);
  }
}

}  // namespace scanner

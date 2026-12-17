#include <Eigen/Core>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "scanner/ply_io.hpp"

namespace {

int failures = 0;

void check(bool condition, const std::string& name) {
  if (condition) {
    std::cout << "ok: " << name << '\n';
  } else {
    std::cerr << "FAIL: " << name << '\n';
    ++failures;
  }
}

void test_write_ply() {
  namespace fs = std::filesystem;
  const fs::path path = fs::temp_directory_path() / "scanner3d_test_cloud.ply";
  std::vector<scanner::ColoredPoint> points;
  scanner::ColoredPoint first;
  first.position = Eigen::Vector3d(1.25, -2.5, 3.75);
  first.color = {10, 20, 30};
  points.push_back(first);
  scanner::ColoredPoint second;
  second.position = Eigen::Vector3d(-0.5, 0.25, 4.0);
  second.color = {200, 150, 100};
  points.push_back(second);

  scanner::write_ply(path.string(), points);
  std::ifstream input(path);
  check(input.good(), "PLY se abre para lectura");

  std::string line;
  std::getline(input, line);
  check(line == "ply", "PLY inicia con ply");
  std::getline(input, line);
  check(line == "format ascii 1.0", "PLY declara formato ascii");
  std::getline(input, line);
  check(line.rfind("comment ", 0) == 0, "PLY incluye comentario");
  std::getline(input, line);
  check(line == "element vertex 2", "PLY declara dos vertices");
  for (int i = 0; i < 6; ++i) {
    std::getline(input, line);
  }
  check(line.rfind("property ", 0) == 0, "PLY declara propiedades");
  std::getline(input, line);
  check(line == "end_header", "PLY cierra cabecera");

  std::getline(input, line);
  std::istringstream first_stream(line);
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  int red = 0;
  int green = 0;
  int blue = 0;
  first_stream >> x >> y >> z >> red >> green >> blue;
  check(std::abs(x - 1.25) < 1.0e-5 && std::abs(y + 2.5) < 1.0e-5 &&
            std::abs(z - 3.75) < 1.0e-5,
        "PLY escribe coordenadas");
  check(red == 10 && green == 20 && blue == 30, "PLY escribe color");

  std::getline(input, line);
  std::istringstream second_stream(line);
  second_stream >> x >> y >> z >> red >> green >> blue;
  check(std::abs(x + 0.5) < 1.0e-5 && std::abs(y - 0.25) < 1.0e-5 &&
            std::abs(z - 4.0) < 1.0e-5,
        "PLY escribe segundo punto");
  check(red == 200 && green == 150 && blue == 100, "PLY escribe segundo color");
  std::getline(input, line);
  check(line.empty(), "PLY no tiene lineas extra");

  std::error_code error;
  fs::remove(path, error);
}

}  // namespace

int main() {
  try {
    test_write_ply();
  } catch (const std::exception& error) {
    std::cerr << "Excepcion no esperada: " << error.what() << '\n';
    return 1;
  }
  if (failures != 0) {
    std::cerr << failures << " pruebas fallaron\n";
    return 1;
  }
  std::cout << "Todas las pruebas de PLY pasaron\n";
  return 0;
}

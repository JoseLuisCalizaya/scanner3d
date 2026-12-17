#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "scanner/geometry.hpp"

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

struct Scene {
  scanner::CameraIntrinsics camera;
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  std::vector<Eigen::Vector3d> points3d;
};

Scene make_scene() {
  Scene scene;
  scene.R = Eigen::AngleAxisd(0.18, Eigen::Vector3d::UnitY()).toRotationMatrix();
  scene.t = Eigen::Vector3d(0.55, 0.05, 0.25);
  for (int iy = -2; iy <= 2; ++iy) {
    for (int ix = -2; ix <= 2; ++ix) {
      const double x = 0.55 * static_cast<double>(ix) + 0.08 * static_cast<double>(iy);
      const double y = 0.5 * static_cast<double>(iy) + 0.06 * static_cast<double>(ix);
      const double z = 4.2 + 0.16 * static_cast<double>(ix * ix) +
                       0.13 * static_cast<double>(iy * iy) -
                       0.05 * static_cast<double>(ix * iy);
      scene.points3d.emplace_back(x, y, z);
    }
  }
  return scene;
}

void fill_correspondences(
    const Scene& scene,
    std::vector<Eigen::Vector2d>& normalized1,
    std::vector<Eigen::Vector2d>& normalized2,
    std::vector<scanner::Point2D>& pixels1,
    std::vector<scanner::Point2D>& pixels2) {
  for (const Eigen::Vector3d& point : scene.points3d) {
    const Eigen::Vector3d point2 = scene.R * point + scene.t;
    const Eigen::Vector2d n1(point.x() / point.z(), point.y() / point.z());
    const Eigen::Vector2d n2(point2.x() / point2.z(), point2.y() / point2.z());
    normalized1.push_back(n1);
    normalized2.push_back(n2);
    const Eigen::Vector2d p1 = scanner::normalized_to_pixel(n1, scene.camera);
    const Eigen::Vector2d p2 = scanner::normalized_to_pixel(n2, scene.camera);
    pixels1.push_back({p1.x(), p1.y()});
    pixels2.push_back({p2.x(), p2.y()});
  }
}

void test_distortion_roundtrip() {
  scanner::CameraIntrinsics camera;
  camera.fx = 640.0;
  camera.fy = 630.0;
  camera.cx = 410.0;
  camera.cy = 295.0;
  camera.k1 = -0.15;
  camera.k2 = 0.05;
  camera.k3 = -0.01;
  camera.p1 = 0.001;
  camera.p2 = -0.001;

  const std::vector<Eigen::Vector2d> points = {
      Eigen::Vector2d(-0.4, -0.3),
      Eigen::Vector2d(0.2, 0.35),
      Eigen::Vector2d(0.0, 0.0),
      Eigen::Vector2d(0.5, -0.1),
      Eigen::Vector2d(-0.25, 0.45)};
  bool roundtrip_ok = true;
  for (const Eigen::Vector2d& point : points) {
    const Eigen::Vector2d pixel = scanner::normalized_to_pixel(point, camera);
    const Eigen::Vector2d recovered =
        scanner::pixel_to_normalized(scanner::Point2D{pixel.x(), pixel.y()}, camera);
    if ((recovered - point).norm() > 1.0e-9) {
      roundtrip_ok = false;
    }
  }
  check(roundtrip_ok, "distorsion normalizado-pixel-normalizado roundtrip");
}

void test_eight_point() {
  const Scene scene = make_scene();
  std::vector<Eigen::Vector2d> normalized1;
  std::vector<Eigen::Vector2d> normalized2;
  std::vector<scanner::Point2D> pixels1;
  std::vector<scanner::Point2D> pixels2;
  fill_correspondences(scene, normalized1, normalized2, pixels1, pixels2);

  Eigen::Matrix3d E;
  check(scanner::estimate_essential_8point(normalized1, normalized2, E),
        "8 puntos estima matriz esencial");

  bool epipolar_ok = true;
  for (std::size_t i = 0; i < normalized1.size(); ++i) {
    const Eigen::Vector3d x1(normalized1[i].x(), normalized1[i].y(), 1.0);
    const Eigen::Vector3d x2(normalized2[i].x(), normalized2[i].y(), 1.0);
    if (std::abs(x2.dot(E * x1)) > 1.0e-6) {
      epipolar_ok = false;
    }
  }
  check(epipolar_ok, "8 puntos cumple restriccion epipolar");

  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(E);
  const Eigen::Vector3d singular = svd.singularValues();
  check(std::abs(singular(0) - singular(1)) < 1.0e-6 && singular(2) < 1.0e-6,
        "8 puntos respeta singulares (1, 1, 0)");
}

void test_triangulation() {
  const Scene scene = make_scene();
  const Eigen::Vector3d point = scene.points3d[12];
  const Eigen::Vector3d point2 = scene.R * point + scene.t;
  const Eigen::Vector2d n1(point.x() / point.z(), point.y() / point.z());
  const Eigen::Vector2d n2(point2.x() / point2.z(), point2.y() / point2.z());
  Eigen::Vector3d reconstructed;
  check(scanner::triangulate_dlt(n1, n2, scene.R, scene.t, reconstructed),
        "triangulacion DLT devuelve punto");
  check((reconstructed - point).norm() < 1.0e-6, "triangulacion DLT recupera punto 3D");
}

void test_two_view_geometry_with_distortion() {
  const Scene scene = make_scene();
  scanner::CameraIntrinsics camera;
  camera.fx = 640.0;
  camera.fy = 635.0;
  camera.cx = 405.0;
  camera.cy = 295.0;
  camera.k1 = -0.12;
  camera.k2 = 0.03;
  camera.k3 = -0.005;
  camera.p1 = 0.001;
  camera.p2 = -0.0005;

  std::vector<scanner::Point2D> pixels1;
  std::vector<scanner::Point2D> pixels2;
  for (const Eigen::Vector3d& point : scene.points3d) {
    const Eigen::Vector3d point2 = scene.R * point + scene.t;
    const Eigen::Vector2d n1(point.x() / point.z(), point.y() / point.z());
    const Eigen::Vector2d n2(point2.x() / point2.z(), point2.y() / point2.z());
    const Eigen::Vector2d p1 = scanner::normalized_to_pixel(n1, camera);
    const Eigen::Vector2d p2 = scanner::normalized_to_pixel(n2, camera);
    pixels1.push_back({p1.x(), p1.y()});
    pixels2.push_back({p2.x(), p2.y()});
  }

  const scanner::TwoViewResult result = scanner::estimate_two_view_geometry(
      pixels1, pixels2, camera, 2.0, 600, 0.999, 13u);
  check(result.valid, "geometria de dos vistas valida con distorsion");
  check(result.inlier_indices.size() >= pixels1.size() - 2,
        "geometria con distorsion conserva inliers");
  check((result.R - scene.R).norm() < 1.0e-4,
        "geometria con distorsion recupera rotacion");
  check(result.mean_reprojection_error_px < 0.05,
        "geometria con distorsion tiene reproyeccion baja");
}

void test_two_view_geometry() {
  const Scene scene = make_scene();
  std::vector<Eigen::Vector2d> normalized1;
  std::vector<Eigen::Vector2d> normalized2;
  std::vector<scanner::Point2D> pixels1;
  std::vector<scanner::Point2D> pixels2;
  fill_correspondences(scene, normalized1, normalized2, pixels1, pixels2);

  const scanner::TwoViewResult result = scanner::estimate_two_view_geometry(
      pixels1, pixels2, scene.camera, 2.0, 400, 0.999, 7u);
  check(result.valid, "geometria de dos vistas valida");
  check(result.inlier_indices.size() >= pixels1.size() - 2, "geometria conserva inliers");
  check((result.R - scene.R).norm() < 1.0e-5, "geometria recupera rotacion");
  check(result.t.dot(scene.t.normalized()) > 0.999, "geometria recupera direccion de traslacion");
  check(result.mean_reprojection_error_px < 0.05, "geometria tiene reproyeccion baja");
  check(result.median_parallax_deg > 0.5, "geometria reporta paralaje positivo");
}

void test_ransac_outliers() {
  const Scene scene = make_scene();
  std::vector<Eigen::Vector2d> normalized1;
  std::vector<Eigen::Vector2d> normalized2;
  std::vector<scanner::Point2D> pixels1;
  std::vector<scanner::Point2D> pixels2;
  fill_correspondences(scene, normalized1, normalized2, pixels1, pixels2);

  std::mt19937 rng(99u);
  std::uniform_real_distribution<double> x_dist(0.0, 800.0);
  std::uniform_real_distribution<double> y_dist(0.0, 600.0);
  for (int i = 0; i < 12; ++i) {
    pixels1.push_back({x_dist(rng), y_dist(rng)});
    pixels2.push_back({x_dist(rng), y_dist(rng)});
  }

  const scanner::TwoViewResult result = scanner::estimate_two_view_geometry(
      pixels1, pixels2, scene.camera, 2.0, 600, 0.999, 11u);
  check(result.valid, "RANSAC valida con outliers");
  check(result.inlier_indices.size() >= 23 && result.inlier_indices.size() <= 27,
        "RANSAC rechaza la mayoria de outliers");
  check((result.R - scene.R).norm() < 1.0e-4, "RANSAC mantiene rotacion correcta");
  check(result.mean_reprojection_error_px < 0.05, "RANSAC mantiene reproyeccion baja");
}

}  // namespace

int main() {
  try {
    test_distortion_roundtrip();
    test_eight_point();
    test_triangulation();
    test_two_view_geometry_with_distortion();
    test_two_view_geometry();
    test_ransac_outliers();
  } catch (const std::exception& error) {
    std::cerr << "Excepcion no esperada: " << error.what() << '\n';
    return 1;
  }
  if (failures != 0) {
    std::cerr << failures << " pruebas fallaron\n";
    return 1;
  }
  std::cout << "Todas las pruebas de geometria pasaron\n";
  return 0;
}

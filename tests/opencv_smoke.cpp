#include <opencv2/core.hpp>
#include <opencv2/core/version.hpp>
#include <opencv2/imgcodecs.hpp>

#include <iostream>
#include <string>

int main(int argc, char** argv) {
  const std::string out_path =
      (argc > 1) ? argv[1] : "/tmp/scanner3d_opencv_smoke.png";

  cv::Mat image(32, 32, CV_8UC3, cv::Scalar(10, 20, 30));
  image.at<cv::Vec3b>(0, 0) = cv::Vec3b(1, 2, 3);

  if (!cv::imwrite(out_path, image)) {
    std::cerr << "No se pudo escribir " << out_path << '\n';
    return 1;
  }

  cv::Mat loaded = cv::imread(out_path, cv::IMREAD_COLOR);
  if (loaded.empty() || loaded.rows != image.rows || loaded.cols != image.cols) {
    std::cerr << "No se pudo leer de vuelta " << out_path << '\n';
    return 1;
  }

  const cv::Vec3b corner = loaded.at<cv::Vec3b>(0, 0);
  if (corner[0] != 1 || corner[1] != 2 || corner[2] != 3) {
    std::cerr << "El píxel leído no coincide con el escrito\n";
    return 1;
  }

  std::cout << "OpenCV " << CV_VERSION << " OK: imwrite/imread verificados ("
            << loaded.cols << "x" << loaded.rows << ")\n";
  return 0;
}

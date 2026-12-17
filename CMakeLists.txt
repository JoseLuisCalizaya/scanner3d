cmake_minimum_required(VERSION 3.20)
project(scanner3d VERSION 0.8.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Tipo de build" FORCE)
endif()

# Eigen 5.x no se declara compatible con el rango 3.x; se pide sin version fija.
find_package(Eigen3 REQUIRED NO_MODULE)

# OpenCV se usa SOLO para captura/E-S, calibracion opcional y dibujo de diagnosticos.
# Nunca para features, matching, RANSAC ni reconstruccion.
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)

add_library(scanner_core STATIC
  src/config.cpp
  src/image_io.cpp
  src/features.cpp
  src/matching.cpp
  src/geometry.cpp
  src/sfm.cpp
  src/bundle_adjustment.cpp
  src/ply_io.cpp
  src/stage_features.cpp
  src/stage_matching.cpp
  src/stage_geometry.cpp
  src/stage_sfm.cpp
  src/stage_bundle_adjustment.cpp
  src/stage_export.cpp
  src/pipeline.cpp
)
target_include_directories(scanner_core PUBLIC include PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(scanner_core PUBLIC Eigen3::Eigen ${OpenCV_LIBS})
target_compile_options(scanner_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(scanner3d src/main.cpp)
target_link_libraries(scanner3d PRIVATE scanner_core)
target_compile_options(scanner3d PRIVATE -Wall -Wextra -Wpedantic)

include(CTest)
if(BUILD_TESTING)
  add_executable(scanner_tests tests/test_core.cpp)
  target_link_libraries(scanner_tests PRIVATE scanner_core)
  target_compile_options(scanner_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME scanner_tests COMMAND scanner_tests)

  add_executable(scanner_geometry_tests tests/test_geometry.cpp)
  target_link_libraries(scanner_geometry_tests PRIVATE scanner_core)
  target_compile_options(scanner_geometry_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME scanner_geometry_tests COMMAND scanner_geometry_tests)

  add_executable(scanner_sfm_tests tests/test_sfm.cpp)
  target_link_libraries(scanner_sfm_tests PRIVATE scanner_core)
  target_compile_options(scanner_sfm_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME scanner_sfm_tests COMMAND scanner_sfm_tests)

  add_executable(scanner_bundle_adjustment_tests tests/test_bundle_adjustment.cpp)
  target_link_libraries(scanner_bundle_adjustment_tests PRIVATE scanner_core)
  target_compile_options(scanner_bundle_adjustment_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME scanner_bundle_adjustment_tests COMMAND scanner_bundle_adjustment_tests)

  add_executable(scanner_ply_tests tests/test_ply_io.cpp)
  target_link_libraries(scanner_ply_tests PRIVATE scanner_core)
  target_compile_options(scanner_ply_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME scanner_ply_tests COMMAND scanner_ply_tests)
endif()

option(SCANNER_BUILD_OPENCV_SMOKE_TEST "Compilar prueba minima de OpenCV" ON)
if(SCANNER_BUILD_OPENCV_SMOKE_TEST)
  add_executable(opencv_smoke tests/opencv_smoke.cpp)
  target_include_directories(opencv_smoke PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(opencv_smoke PRIVATE ${OpenCV_LIBS})
  target_compile_options(opencv_smoke PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME opencv_smoke COMMAND opencv_smoke ${CMAKE_BINARY_DIR}/opencv_smoke_test.png)
endif()

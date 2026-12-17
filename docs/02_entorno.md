# Fase 0 — Entorno y repositorio

## Revisión del entorno (equipo local)

| Componente | Estado detectado |
|---|---|
| Compilador | `g++ 16.2.1` |
| CMake | `4.4.5` |
| Make | `4.4.1` |
| Git | `2.56.0` |
| Eigen | `5.0.1` (header-only, detectado con `pkg-config`) |
| `nvcc` | `13.4` |
| GPU en ejecución | **No disponible**: `nvidia-smi` falla ("couldn't communicate with the NVIDIA driver") |
| CPUs | 12 |
| RAM | ~9.6 GiB (~2.1 GiB disponibles al revisar) |
| Python | `3.14.9` |
| Pillow / NumPy / matplotlib | `13.0.0` / `2.5.4` / `3.11.2` |
| `cv2` (OpenCV Python) | `5.1.0` en `.venv/` (`opencv-python-headless`); no en el Python global |
| OpenCV C++ | `5.0.0` instalado por `pacman` (`/usr/include/opencv5`, `/usr/lib/cmake/opencv5`, `/usr/lib/pkgconfig/opencv5.pc`) |
| Cámaras del equipo | `/dev/video0` y `/dev/video1` presentes (solo prueba; la captura oficial será con celular) |
| Captura | Manual con cámara del celular; `ffmpeg` y `v4l2-ctl` disponibles como apoyo |

## Decisiones derivadas

1. **Núcleo en C++17 + CMake + Eigen.** Eigen se usa solo para álgebra lineal y optimización.
2. **OpenCV fuera del nucleo de reconstruccion.** Se enlaza OpenCV 5 (`core`, `imgproc`, `imgcodecs`, `videoio`) para captura/E-S de imagenes, calibracion de camara opcional y dibujo de diagnosticos (previews de keypoints y matches). Features, matching, RANSAC, geometria, triangulacion y BA son C++ propio + Eigen. No se usa OpenCV para detectar, describir, emparejar, estimar geometria ni reconstruir.
3. **Plan base en CPU.** CUDA queda como opcional hasta que exista un driver/GPU funcional.
4. **Python solo como apoyo** (Pillow, NumPy, matplotlib, ffmpeg/v4l2-ctl) para captura rápida, QC, figuras y datos sintéticos.
5. **Compilación con `-Wall -Wextra -Wpedantic`** y `Release` por defecto.
6. **Eigen 5.x:** `find_package(Eigen3)` se pide sin versión fija porque el paquete 5.0.1 del sistema no se declara compatible con el rango 3.x.

## Estructura del repositorio

```text
scanner3d/
|-- CMakeLists.txt
|-- README.md
|-- requirements.txt
|-- .gitignore
|-- config/
|   `-- video_captura.json
|-- include/scanner/
|   |-- bundle_adjustment.hpp
|   |-- config.hpp
|   |-- features.hpp
|   |-- geometry.hpp
|   |-- image_io.hpp
|   |-- matching.hpp
|   |-- pipeline.hpp
|   |-- ply_io.hpp
|   |-- sfm.hpp
|   |-- stage_bundle_adjustment.hpp
|   |-- stage_export.hpp
|   |-- stage_features.hpp
|   |-- stage_geometry.hpp
|   |-- stage_matching.hpp
|   |-- stage_sfm.hpp
|   |-- types.hpp
|   `-- version.hpp
|-- src/
|   |-- bundle_adjustment.cpp
|   |-- config.cpp
|   |-- features.cpp
|   |-- geometry.cpp
|   |-- image_io.cpp
|   |-- matching.cpp
|   |-- pipeline.cpp
|   |-- ply_io.cpp
|   |-- sfm.cpp
|   |-- stage_bundle_adjustment.cpp
|   |-- stage_export.cpp
|   |-- stage_features.cpp
|   |-- stage_geometry.cpp
|   |-- stage_matching.cpp
|   |-- stage_sfm.cpp
|   `-- main.cpp
|-- calibration/            # notas de calibracion y JSON real/guess
|-- docs/
|   |-- 00_alcance.md
|   |-- 01_protocolo_captura.md
|   `-- 02_entorno.md
|-- tools/
|   |-- capture/            # scripts Python de apoyo para captura/QC
|   |-- analysis/           # scripts Python de validacion y figuras
|   `-- calibration/        # tablero, calibracion de camara y JSON de intrinsicos
|-- tests/
|   |-- README.md
|   |-- opencv_smoke.cpp
|   |-- test_bundle_adjustment.cpp
|   |-- test_core.cpp
|   |-- test_geometry.cpp
|   |-- test_ply_io.cpp
|   `-- test_sfm.cpp
|-- data/                   # datasets locales (ignorados)
`-- out/                    # resultados locales (ignorados, conserva .gitkeep)
```

## Comandos de construcción

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/scanner3d
```

## Estado de verificación

- [x] `CMakeLists.txt` configurado con C++17 y Eigen.
- [x] Binario `scanner3d 0.8.1` compila y ejecuta features + matching + geometry + SFM incremental + bundle adjustment + exportacion; imprime camara, parametros, resumenes y salidas.
- [x] Repositorio local sincronizado con GitHub en `origin/main`.
- [x] OpenCV C++ 5.0.0 detectado por CMake y enlazado; `opencv_smoke` verifica `imwrite`/`imread`.
- [x] Orquestador separado en `include/scanner/pipeline.hpp` y `src/pipeline.cpp`; `main.cpp` solo maneja CLI y configuracion.
- [x] Etapas separadas en `stage_features.*`, `stage_matching.*`, `stage_geometry.*`, `stage_sfm.*` y `stage_bundle_adjustment.*`.
- [x] Pruebas basicas en `tests/test_core.cpp`, `tests/test_geometry.cpp`, `tests/test_sfm.cpp`, `tests/test_bundle_adjustment.cpp` y `tests/test_ply_io.cpp`; `ctest --test-dir build --output-on-failure` pasa 6/6.
- [x] Entorno Python local `.venv/` con `opencv-python-headless 5.1.0`, NumPy, Pillow y matplotlib.
- [x] Scripts de Fase 1 en `tools/capture/`: organizacion, QC, contact sheet, frames y orquestador.
- [x] Fase 1 ejecutada con los 33 frames de `video_captura` (QC: 31 ok, 2 low_sharpness).
- [x] Config `config/video_captura.json`: `K` aproximada (opcion B: fx=fy=600, cx=400, cy=300, k1=k2=k3=p1=p2=0), `calibration_file=""`, max_features=1200, quality_level=0.003, min_distance=10, descriptor_radius=16, max_pair_gap=3, match_ratio=0.75, ransac_threshold_px=3.0, ransac_max_iterations=3000, ransac_confidence=0.999, sfm_min_parallax_deg=1.0, ba_huber_delta_px=2.0, ba_max_iterations=50.
- [x] Soporte C++ de distorsion `k1,k2,k3,p1,p2` en `pixel_to_normalized`, `normalized_to_pixel` y jacobianos de BA; pruebas de roundtrip y de dos vistas con distorsion pasan.
- [x] Verificacion geometrica corregida: error epipolar con pixeles sin distorsion; con distorsion 0 los resultados del dataset quedan identicos (`cloud.ply`, 0.528 px).
- [x] Carga opcional de `calibration_file` en `load_config`; con archivo vacio los resultados del dataset actual no cambian.
- [x] `stage_bundle_adjustment` exporta `ba_observations.csv` para analisis y autocalibracion.
- [x] Herramientas de calibracion en `tools/calibration/`: `make_checkerboard.py`, `calibrate_camera.py` y `self_calibrate.py`; prueba sintetica de tablero: 8/8 detectados, RMS 0.314 px.
- [x] Autocalibracion del primer test probada; resultado ambiguo (focal 600-650, distorsion inestable) y sin mejora clara al aplicarla; no se activo y se documento en `calibration/README.md`.
- [x] Corrida self-cal en `out/video_captura_selfcal` (25/33 imagenes, 1170 puntos, BA 0.544 px) y comparacion visual contra frame real y linea base en `out/video_captura_selfcal/figures/calibration_comparison.png`; la linea base oficial sigue siendo mejor en cobertura y error maximo.
- [ ] Capturar fotos reales del tablero con el celular del proyecto, ejecutar `calibrate_camera.py` y activar `calibration_file` en la configuracion.
- [x] Modulos C++ `config`, `image_io` y `features` compilando; 14,656 keypoints en 33 frames.
- [x] Modulo `matching`: ratio test 0.75, verificacion mutua, 99 pares con gap 1..3, 4,495 matches (promedio 45.4; mejor par 152).
- [x] Modulo `geometry`: 8 puntos normalizado, RANSAC, matriz esencial, pose, quiralidad y triangulacion DLT; con config actual (threshold 3.0 px, 3000 iteraciones): 99 pares evaluados, 59 validos, candidato inicial `img_019-img_020` (gap 1, 47 inliers, 1.109 px, 11.104 deg).
- [x] Pruebas sinteticas de geometria: 8 puntos, triangulacion, dos vistas y RANSAC con outliers.
- [x] Modulo `sfm` incremental: PnP + RANSAC, triangulacion en mundo, escala de pose relativa, filtros de paralaje/reproyeccion y registro por crecimiento; 26/33 imagenes registradas, 1019 puntos 3D, error medio 1.124 px.
- [x] Pruebas sinteticas de SFM: PnP con pose conocida y SFM incremental de 5 camaras; resultados deterministas verificados en dos ejecuciones.
- [x] Modulo `bundle adjustment` con Eigen: Huber + Levenberg-Marquardt + complemento de Schur; camara fija `img_019.jpg`.
- [x] Resultado BA real: 14 iteraciones, convergido, 26/33 imagenes y 1019 puntos conservados; error medio 1.124 -> 0.528 px, mediana 0.396 px, maximo 6.526 px.
- [x] Resultados BA deterministas verificados en dos ejecuciones (`ba_summary.json`, `ba_history.csv`, `ba_cameras.csv`).
- [x] Modulo `ply_io` + `stage_export`: exporta `cloud.ply` ASCII con 1019 puntos y 1019 colores, y `metrics.json` con metricas finales y configuracion.
- [x] `stage_bundle_adjustment` exporta `ba_poses.csv` con `R` y `t` por imagen para proyeccion; `cloud.ply` y `metrics.json` no cambian.
- [x] Opcion A de visualizacion: `cloud_projection_comparison.png` compara foto original vs nube proyectada en `img_020.jpg` (997 puntos en vista) e `img_017.jpg` (1011 puntos en vista).
- [x] Prueba `scanner_ply_tests`: valida cabecera, coordenadas, colores y numero de vertices del PLY.
- [x] Visualizacion y validacion con `tools/analysis/visualize_result.py`: `cloud_preview.png`, `cloud_demo.png`, `cloud_projection_comparison.png`, `camera_trajectory.png`, `ba_history.png` y `validation_summary.json` en `out/video_captura/figures/`.
- [x] Demo visual limpia: `cloud_demo.png` con fondo oscuro y vistas enfocadas; oculta solo para la grafica 12 outliers extremos (`nn > 3.0`, quedan 1007 visibles), sin modificar `cloud.ply`.
- [x] Validacion de nube: 1019/1019 vertices consistentes, 1019 colores; 85 posibles outliers por vecino mas cercano (8.34 %); filtro extremo `nn > 3.0` quitaria 12 y dejaria 1007.
- [x] Trayectoria de camaras despues de BA visualmente mas coherente que antes de BA.
- [ ] Decision final sobre outliers (documentar o filtro extremo) y cierre de reporte/demo.

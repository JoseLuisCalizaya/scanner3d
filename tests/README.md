# tests

Pruebas C++ del proyecto usando `ctest`.

## Pruebas actuales

- `test_core.cpp` -> objetivo `scanner_tests`:
  - lectura, valores por defecto y validacion de `config`;
  - deteccion de features sobre una imagen sintetica, bounds, normalizacion de descriptores y rango de angulos;
  - matching exacto con descriptores unitarios, correspondencia de indices y generacion de pares circulares.
- `test_geometry.cpp` -> objetivo `scanner_geometry_tests`:
  - 8 puntos normalizado y restriccion epipolar;
  - singulares de matriz esencial (1, 1, 0);
  - triangulacion DLT;
  - dos vistas: rotacion, traslacion, inliers, reproyeccion y paralaje;
  - RANSAC con outliers.
- `test_sfm.cpp` -> objetivo `scanner_sfm_tests`:
  - PnP + RANSAC con pose conocida;
  - SFM incremental sintetico con 5 camaras y puntos 3D conocidos.
- `test_bundle_adjustment.cpp` -> objetivo `scanner_bundle_adjustment_tests`:
  - BA con poses y puntos perturbados;
  - reduccion de error, camara fija respetada y reproyeccion baja.
- `test_ply_io.cpp` -> objetivo `scanner_ply_tests`:
  - cabecera PLY, numero de vertices, coordenadas y colores RGB.
- `opencv_smoke.cpp` -> objetivo `opencv_smoke`:
  - verifica `imwrite`/`imread` de OpenCV.

## Ejecutar

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Pendiente

- Pruebas de visualizacion/reporte final y regresion con el dataset real.

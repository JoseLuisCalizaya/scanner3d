# tests

Pruebas C++ del proyecto usando `ctest`.

## Pruebas actuales

- `test_core.cpp` -> objetivo `scanner_tests`:
  - lectura, valores por defecto y validacion de `config`;
  - deteccion de features sobre una imagen sintetica, bounds, normalizacion de descriptores y rango de angulos;
  - matching exacto con descriptores unitarios, correspondencia de indices y generacion de pares circulares.
- `opencv_smoke.cpp` -> objetivo `opencv_smoke`:
  - verifica `imwrite`/`imread` de OpenCV.

## Ejecutar

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Pendiente

- Pruebas sinteticas de geometria: 8 puntos normalizado, RANSAC, matriz esencial, pose y triangulacion.
- Pruebas de `sfm` incremental, `bundle adjustment` y exportacion `.ply`.

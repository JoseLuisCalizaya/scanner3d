# scanner3d

Escáner 3D fotogramétrico implementado desde cero en C++17: a partir de fotos de
un objeto real se genera una nube de puntos 3D y se documenta el proceso de
captura.

## Estado

**Fase 0 y Fase 1 (scripts) completadas. Fase 2/3 en curso:** configuracion con `K`
aproximada (opcion B), carga de imagenes, features propios, matching con ratio test +
verificacion mutua, geometria de dos vistas (8 puntos, RANSAC, matriz esencial, pose,
triangulacion DLT), SFM incremental (tracks, PnP + RANSAC, triangulacion y registro
por crecimiento), bundle adjustment (Huber + Levenberg-Marquardt + Schur con Eigen),
exportacion de nube coloreada `.ply` + `metrics.json` y orquestador `pipeline`
separado en archivos `stage_*` ya implementados en C++.

## Documentación

- [Alcance y criterios de éxito](docs/00_alcance.md)
- [Protocolo de captura](docs/01_protocolo_captura.md)
- [Entorno y repositorio](docs/02_entorno.md)

## Requisitos

- C++17, CMake ≥ 3.20
- Eigen (probado con 5.0.1; se recomienda una versión reciente)
- OpenCV 5 con componentes `core`, `imgproc`, `imgcodecs`, `videoio` (en Arch: paquete `opencv`)
- Python 3 + Pillow/NumPy/matplotlib/OpenCV (solo herramientas de apoyo)

## Compilar y ejecutar

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/scanner3d
./build/scanner3d --version
```

`scanner_tests` prueba `config`, `features` y `matching`; `scanner_geometry_tests`
prueba 8 puntos, triangulacion, pose, RANSAC y outliers; `scanner_sfm_tests` prueba
PnP + RANSAC y SFM incremental sintetico; `scanner_bundle_adjustment_tests` prueba
la reduccion de error y la camara fija; `scanner_ply_tests` valida el formato PLY;
`opencv_smoke` verifica la E/S de imagenes con OpenCV.

## Estado C++ actual

Configuracion base (`config/video_captura.json`): 800x600, `fx=fy=600`, `cx=400`,
`cy=300`, `k1=k2=0`, `max_features=1200`, `quality_level=0.003`, `min_distance=10`,
`descriptor_radius=16`, `max_pair_gap=3`, `match_ratio=0.75`,
`ransac_threshold_px=3.0`, `ransac_max_iterations=3000`, `ransac_confidence=0.999`,
`sfm_min_parallax_deg=1.0`, `ba_huber_delta_px=2.0`, `ba_max_iterations=50`.

```bash
./build/scanner3d --config config/video_captura.json
```

Genera en `out/video_captura/`:

- `features_stats.csv`: keypoints y tiempo por imagen.
- `previews/keypoints_*.png`: imagen con keypoints y orientacion dominante.
- `matches_stats.csv`: matches por par de imagenes y separacion circular (`gap`).
- `matches/*.png`: vistas de matches para pares que incluyen `img_000`.
- `geometry_stats.csv`: inliers, reproyeccion y paralaje por par evaluado.
- `geometry_summary.json`: resumen de geometria y par inicial candidato.
- `sfm_stats.csv`: imagenes registradas, inliers PnP, observaciones y centros de camara.
- `sfm_summary.json`: resumen de SFM incremental (imagenes registradas, puntos 3D y error).
- `ba_history.csv`: costo y error medio por iteracion de bundle adjustment.
- `ba_cameras.csv`: centros de camara refinados y observaciones por imagen.
- `ba_summary.json`: resumen de BA (error inicial/final, mediana, maximo y opciones).
- `cloud.ply`: nube de puntos 3D coloreada (ASCII PLY) con 1019 puntos.
- `metrics.json`: resumen final con imagenes, puntos, errores de BA y configuracion.

Opciones: `--images`, `--out`, `--max-features`, `--version`, `--help`.

## Entorno Python de apoyo (opcional)

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

OpenCV queda limitado a captura, E/S de imagenes, calibracion de camara opcional y
dibujo de diagnosticos (previews de keypoints y matches). El nucleo de reconstruccion
es C++ propio + Eigen.

## Estructura

```text
config/            Configuracion por dataset (video_captura.json)
include/scanner/   Cabeceras C++ (algoritmos y cabeceras stage_*)
src/               Implementacion C++ (algoritmos, stage_* y pipeline)
docs/              Planificacion, protocolo de captura y notas de entorno
tools/capture/     Scripts Python de apoyo para captura y QC
tools/analysis/    Scripts Python de validacion y figuras
tests/             Pruebas C++ (`test_core.cpp`, `test_geometry.cpp`, `test_sfm.cpp`, `test_bundle_adjustment.cpp`, `test_ply_io.cpp`, `opencv_smoke.cpp`)
data/              Datasets (ignorado por git)
out/               Resultados (ignorado por git; conserva .gitkeep)
```

## Fase 1: scripts de captura

Un solo comando organiza fotos, ejecuta QC, genera contact sheet y procesa un video opcional:

```bash
./.venv/bin/python tools/capture/run_phase1.py \
  --input /ruta/a/fotos --object mi_objeto --rings 3 \
  --video /ruta/video_captura.mp4
```

Salida en `data/captures/<objeto>/`: `raw/`, `metadata.csv`, `qc_report.csv`,
`qc_summary.json`, `contact_sheet.png`, `video/`, `frames/` y `evidence/`.
Detalles en [tools/capture/README.md](tools/capture/README.md).

## Proximos pasos

Dataset de prueba actual: `video_captura` (33 frames). La captura final con el celular
queda pendiente solo si se requiere otro objeto.

1. Visualizar `cloud.ply` y la trayectoria de camaras; revisar outliers visibles.
2. Revisar el error maximo de BA (6.526 px) y decidir si requiere filtrado o documentarlo como limitacion.
3. Cerrar documentacion, reporte y demo con captura + resultado.
4. Opcional: calibracion real con tablero para sustituir la `K` aproximada.
5. Opcional: revisar cobertura de imagenes faltantes si se requiere una nube mas densa.

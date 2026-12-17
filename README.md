# scanner3d

Repositorio en GitHub: <https://github.com/JoseLuisCalizaya/scanner3d>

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
`cy=300`, `k1=k2=k3=p1=p2=0`, `calibration_file=""`, `max_features=1200`,
`quality_level=0.003`, `min_distance=10`, `descriptor_radius=16`, `max_pair_gap=3`,
`match_ratio=0.75`, `ransac_threshold_px=3.0`, `ransac_max_iterations=3000`,
`ransac_confidence=0.999`, `sfm_min_parallax_deg=1.0`, `ba_huber_delta_px=2.0`,
`ba_max_iterations=50`.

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
- `ba_poses.csv`: pose completa `R` y `t` por imagen registrada, usada para proyectar la nube.
- `ba_observations.csv`: observaciones `point_id,image,feature,u,v` para analisis y autocalibracion.
- `ba_summary.json`: resumen de BA (error inicial/final, mediana, maximo y opciones).
- `cloud.ply`: nube de puntos 3D coloreada (ASCII PLY) con 1019 puntos.
- `metrics.json`: resumen final con imagenes, puntos, errores de BA y configuracion.

Opciones: `--images`, `--out`, `--max-features`, `--version`, `--help`.

## Calibracion real de camara (opcional)

El nucleo C++ soporta el modelo de distorsion `k1, k2, p1, p2, k3` y carga opcionalmente un JSON de calibracion mediante `calibration_file` en `config/video_captura.json`. Con `calibration_file` vacio se mantiene la `K` aproximada (opcion B) y los resultados actuales no cambian.

Herramientas en `tools/calibration/`:

```bash
# 1. Generar tablero para imprimir al 100 % de escala
./.venv/bin/python tools/calibration/make_checkerboard.py \
  --cols 9 --rows 6 --square-mm 18.0 \
  --output calibration/checkerboard_9x6_18mm.pdf

# 2. Tomar 10-20 fotos del tablero con el mismo celular/resolucion del escaneo
#    y guardarlas en data/calibration/photos/

# 3. Calibrar
./.venv/bin/python tools/calibration/calibrate_camera.py \
  --input data/calibration/photos \
  --pattern 9x6 --square-size 18.0 \
  --output calibration/camera_calibration.json
```

Luego editar `config/video_captura.json`:

```json
"calibration_file": "calibration/camera_calibration.json"
```

y volver a ejecutar el pipeline y las figuras. Detalles en [tools/calibration/README.md](tools/calibration/README.md). Aun no se ha aplicado una calibracion fisica porque faltan las fotos reales del tablero.

Se probo tambien `tools/calibration/self_calibrate.py` sobre la reconstruccion del primer test para
estimar una calibracion aproximada sin tablero. El resultado fue ambiguo (focal estimado entre 600 y
650 segun parametros) y al aplicarlo cae la cobertura de imagenes; por eso no se activo y la
configuracion sigue con la opcion B. La corrida experimental quedo en `out/video_captura_selfcal` y
la comparacion frame real vs baseline vs self-cal en
`out/video_captura_selfcal/figures/calibration_comparison.png`. Detalles en
[calibration/README.md](calibration/README.md).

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
tools/calibration/ Scripts Python para tablero, calibracion de camara y autocalibracion aproximada
calibration/       Notas de calibracion y JSON de calibracion (cuando exista tablero real)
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

## Validacion actual

`tools/analysis/visualize_result.py` genera en `out/video_captura/figures/`:

- `cloud_preview.png`: nube coloreada, vista completa y zoom robusto.
- `cloud_demo.png`: demo limpia con fondo oscuro y vistas enfocadas; para la grafica oculta 12 outliers extremos (`nn > 3.0`, quedan 1007 visibles) sin modificar `cloud.ply`.
- `cloud_projection_comparison.png`: foto original vs nube 3D proyectada sobre `img_020.jpg` e `img_017.jpg` usando `ba_poses.csv` y `K`.
- `camera_trajectory.png`: centros de camara antes y despues de BA.
- `ba_history.png`: costo y error por iteracion.
- `validation_summary.json`: resumen de validacion de la nube.

Resultado de la validacion:

- 1019 vertices declarados y 1019 leidos del PLY; 1019 colores validos.
- 85 posibles outliers por distancia al vecino mas cercano (8.34 %).
- No conviene filtrar los 85 en bloque: quedarian 934 puntos, por debajo de 1000.
- Si se limpia solo el extremo (`nn > 3.0`), se quitan 12 puntos y quedan 1007.
- La trayectoria de camaras despues de BA es mucho mas coherente que antes de BA.

## Proximos pasos

Dataset de prueba actual: `video_captura` (33 frames). La captura final con el celular
queda pendiente solo si se requiere otro objeto.

1. Decidir si se documentan los 85 posibles outliers o si se aplica solo el filtro extremo `nn > 3.0`.
2. Cerrar documentacion, reporte y demo con captura + resultado.
3. Siguiente mejora de precision: capturar fotos reales del tablero, ejecutar `tools/calibration/calibrate_camera.py`, activar `calibration_file` y comparar resultados.
4. Opcional: revisar cobertura de imagenes faltantes si se requiere una nube mas densa.

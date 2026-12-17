# tools/analysis

Scripts Python de apoyo para validacion, visualizacion y reporte. No forman parte del binario final.

## visualize_result.py

Genera figuras y un resumen de validacion a partir de las salidas del pipeline:

- `cloud.ply` -> `cloud_preview.png`
- `cloud.ply` -> `cloud_demo.png` (demo limpia: fondo oscuro, vistas enfocadas)
- `cloud.ply` + `ba_poses.csv` + imagenes originales -> `cloud_projection_comparison.png`
- `sfm_stats.csv` y `ba_cameras.csv` -> `camera_trajectory.png`
- `ba_history.csv` -> `ba_history.png`
- `metrics.json` + nube -> `validation_summary.json`

Uso:

```bash
./.venv/bin/python tools/analysis/visualize_result.py \
  --capture-dir out/video_captura
```

Por defecto las figuras se guardan en `out/video_captura/figures/`.

`cloud_demo.png` oculta solo para la grafica los puntos con distancia al vecino mas
cercano mayor que `--demo-threshold` (por defecto `3.0`; 12 puntos, quedan 1007
visibles). No modifica `cloud.ply` ni `metrics.json`. Las vistas de la demo usan
un encuadre enfocado en los percentiles 5-95 de la nube visible.

`cloud_projection_comparison.png` proyecta la nube 3D sobre imagenes originales
usando `ba_poses.csv` y la `K` de `config/video_captura.json`. Por defecto compara
`img_020.jpg` e `img_017.jpg`; se puede cambiar con `--views` y la configuracion de
imagenes con `--config`.

`validation_summary.json` incluye:

- vertices declarados y leidos del PLY;
- puntos coloreados;
- bounding box completa y robusta (percentiles 2 y 98);
- distancia al vecino mas cercano (mediana y MAD);
- conteo y fraccion de posibles outliers por distancia al vecino;
- imagenes registradas y error final de BA tomados de `metrics.json`.

## compare_calibrations.py

Compara el frame real contra la nube proyectada de dos corridas: linea base y candidata de calibracion.
Genera una figura de 3 columnas por vista: frame real, linea base y candidata.

```bash
./.venv/bin/python tools/analysis/compare_calibrations.py \
  --baseline-dir out/video_captura --baseline-config config/video_captura.json \
  --candidate-dir out/video_captura_selfcal --candidate-config config/video_captura_selfcal.json \
  --output out/video_captura_selfcal/figures/calibration_comparison.png
```

## Estado

- `visualize_result.py`: implementado y probado con el dataset `video_captura`.
- `compare_calibrations.py`: implementado y probado con baseline vs self-cal.
- Scripts de metricas adicionales: no requeridos por ahora.

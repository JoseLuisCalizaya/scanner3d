# tools/analysis

Scripts Python de apoyo para validacion, visualizacion y reporte. No forman parte del binario final.

## visualize_result.py

Genera figuras y un resumen de validacion a partir de las salidas del pipeline:

- `cloud.ply` -> `cloud_preview.png`
- `sfm_stats.csv` y `ba_cameras.csv` -> `camera_trajectory.png`
- `ba_history.csv` -> `ba_history.png`
- `metrics.json` + nube -> `validation_summary.json`

Uso:

```bash
./.venv/bin/python tools/analysis/visualize_result.py \
  --capture-dir out/video_captura
```

Por defecto las figuras se guardan en `out/video_captura/figures/`.

`validation_summary.json` incluye:

- vertices declarados y leidos del PLY;
- puntos coloreados;
- bounding box completa y robusta (percentiles 2 y 98);
- distancia al vecino mas cercano (mediana y MAD);
- conteo y fraccion de posibles outliers por distancia al vecino;
- imagenes registradas y error final de BA tomados de `metrics.json`.

## Estado

- `visualize_result.py`: implementado y probado con el dataset `video_captura`.
- Scripts de metricas adicionales: no requeridos por ahora.

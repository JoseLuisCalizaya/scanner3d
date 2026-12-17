# scanner3d

Escáner 3D fotogramétrico implementado desde cero en C++17: a partir de fotos de
un objeto real se genera una nube de puntos 3D y se documenta el proceso de
captura.

## Estado

**Fase 0 y Fase 1 (scripts) completadas. Fase 2/3 en curso:** configuracion con `K`
aproximada (opcion B), carga de imagenes, detector/descriptor de caracteristicas
propio y matching con ratio test + verificacion mutua ya implementados en C++.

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
./build/scanner3d
./build/opencv_smoke
```

`opencv_smoke` verifica que OpenCV lee y escribe imágenes correctamente.

## Estado C++ actual

Configuracion: `config/video_captura.json` (800x600, `fx=fy=600`, `cx=400`, `cy=300`, distorsion 0).

```bash
./build/scanner3d --config config/video_captura.json
```

Genera en `out/video_captura/`:

- `features_stats.csv`: keypoints y tiempo por imagen.
- `previews/keypoints_*.png`: imagen con keypoints y orientacion dominante.
- `matches_stats.csv`: matches por par de imagenes y separacion circular (`gap`).
- `matches/*.png`: vistas de matches para pares que incluyen `img_000`.

Opciones: `--images`, `--out`, `--max-features`, `--version`, `--help`.

## Entorno Python de apoyo (opcional)

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

OpenCV queda limitado a captura y E/S de imágenes; el núcleo de reconstrucción es
C++ propio + Eigen.

## Estructura

```text
config/            Configuracion por dataset (video_captura.json)
include/scanner/   Cabeceras C++
src/               Implementacion C++
docs/              Planificacion, protocolo de captura y notas de entorno
tools/capture/     Scripts Python de apoyo para captura y QC
tools/analysis/    Scripts Python de validacion y figuras
tests/             Pruebas y datos sinteticos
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

1. Definir el objeto final.
2. Capturar manualmente el dataset con el celular y generar evidencia.
3. Ejecutar `tools/capture/run_phase1.py` y revisar el QC.
4. Implementar el nucleo de reconstruccion en C++ (Fase 3) y exportar la nube dispersa.

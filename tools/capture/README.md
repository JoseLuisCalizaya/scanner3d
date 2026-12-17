# tools/capture

Scripts Python de apoyo para la Fase 1. No forman parte del binario final.

Usar el entorno local:

```bash
./.venv/bin/python tools/capture/<script>.py --help
```

## Flujo recomendado

Un solo comando organiza las fotos, ejecuta el QC y genera el contact sheet:

```bash
./.venv/bin/python tools/capture/run_phase1.py \
  --input /ruta/a/fotos \
  --object mi_objeto \
  --rings 3 \
  --video /ruta/al/video_de_captura.mp4
```

`--video` es opcional. Si se indica, se copia a `video/` y se extraen frames en `frames/`.

## Salida generada

```text
data/captures/<objeto>/
|-- raw/                    # copias renombradas img_000.jpg, img_001.jpg, ...
|-- video/                  # video de captura copiado (si se indica --video)
|-- frames/                 # frames extraidos del video (opcional)
|-- evidence/               # fotos/videos del montaje (se colocan manualmente)
|-- metadata.csv            # indice, archivo, original, anillo, angulo, tamano
|-- qc_report.csv           # metricas y estado por foto
|-- qc_summary.json         # resumen y conteos del QC
`-- contact_sheet.png       # cuadricula de miniaturas con estado
```

## Scripts

### organize_dataset.py

Copia las fotos en orden natural de nombre, las renombra de forma secuencial y
las reparte en anillos segun su orden de captura. Crea `metadata.csv` y las
carpetas `video/`, `frames/` y `evidence/`.

```bash
./.venv/bin/python tools/capture/organize_dataset.py \
  --input /ruta/a/fotos --object mi_objeto --rings 3
```

- Extensiones soportadas: jpg, jpeg, png, bmp, tif, tiff, webp.
- La captura oficial es en JPG desde el celular.
- Si `raw/` ya tiene archivos, falla salvo que se use `--force`.

### qc_check.py

Calcula por foto:

- resolucion,
- nitidez (varianza del Laplaciano),
- luminosidad media,
- proporcion de pixeles saturados,
- duplicados exactos (SHA-256) y casi duplicados (dHash).

Estados: `ok`, `review`, `fail`. Genera `qc_report.csv` y `qc_summary.json`.

```bash
./.venv/bin/python tools/capture/qc_check.py --capture-dir data/captures/mi_objeto
```

Umbrales configurables: `--blur-threshold`, `--dark-threshold`,
`--bright-threshold`, `--clip-threshold`, `--duplicate-hamming`.
Con `--strict`, el script devuelve codigo de error si hay fotos para revisar.

### make_contact_sheet.py

Genera `contact_sheet.png` con miniaturas, nombre de archivo, anillo, angulo y
estado del QC (borde verde = ok, naranja = revisar, rojo = error).

```bash
./.venv/bin/python tools/capture/make_contact_sheet.py \
  --capture-dir data/captures/mi_objeto --cols 6 --thumb-width 320
```

### extract_frames.py

Extrae frames de un video de respaldo cada cierto intervalo de segundos.

```bash
./.venv/bin/python tools/capture/extract_frames.py \
  --video /ruta/video.mp4 --object mi_objeto --interval 1.0 --max-frames 60
```

### run_phase1.py

Orquesta `organize_dataset`, `qc_check`, `make_contact_sheet` y, si se pasa
`--video`, `extract_frames`.

## Notas

- En el celular usar JPG (en iPhone: `Most Compatible`) para evitar HEIC.
- Las fotos se numeran en el orden de captura; capturar por anillos completos
  (anillo 1, luego anillo 2, luego anillo 3) para que la metadata sea correcta.
- `data/captures/` y `out/` estan ignorados por Git.

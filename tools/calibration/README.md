# tools/calibration

Herramientas de apoyo para calibracion real de camara con tablero de ajedrez (opcion A).
No forman parte del binario final; el resultado se guarda en JSON y el nucleo C++ lo carga
mediante `calibration_file` en `config/video_captura.json`.

## 1. Generar e imprimir el tablero

```bash
./.venv/bin/python tools/calibration/make_checkerboard.py \
  --cols 9 --rows 6 --square-mm 18.0 \
  --output calibration/checkerboard_9x6_18mm.pdf
```

- Imprimir al **100 % de escala** (sin "ajustar a pagina").
- Medir un cuadro con regla: deben ser 18 mm.
- El patron tiene 9x6 esquinas interiores (10x7 cuadros).

## 2. Tomar fotos del tablero

- Usar el mismo celular, lente principal (1x), resolucion y relacion de aspecto que se usaran para el escaneo.
- No usar zoom digital, filtros, modo retrato ni edicion.
- Tomar entre 10 y 20 fotos del tablero en distintas posiciones, inclinaciones y distancias.
- El tablero debe ocupar una parte importante del encuadre, sin salir de la imagen.
- Evitar desenfoque de movimiento, reflejos fuertes y sombras duras.
- Mantener la misma resolucion en todas las fotos.
- Guardar las fotos en `data/calibration/photos/` (carpeta ignorada por Git).

## 3. Calibrar

```bash
./.venv/bin/python tools/calibration/calibrate_camera.py \
  --input data/calibration/photos \
  --pattern 9x6 \
  --square-size 18.0 \
  --output calibration/camera_calibration.json \
  --preview-dir out/calibration/previews
```

- `--pattern` son las esquinas interiores: `columnas x filas`.
- `--square-size` debe coincidir con el tamano real impreso, en milimetros.
- El script imprime imagenes detectadas, `fx`, `fy`, `cx`, `cy`, distorsion y RMS de reproyeccion.
- Criterio practico: RMS <= 0.5 px es bueno; si es mayor, repetir la captura o revisar fotos borrosas.

## 4. Aplicar la calibracion al pipeline

Editar `config/video_captura.json` y colocar:

```json
"calibration_file": "calibration/camera_calibration.json"
```

El cargador C++ reemplaza `fx`, `fy`, `cx`, `cy`, `k1`, `k2`, `k3`, `p1`, `p2` y las dimensiones
con los valores del JSON de calibracion. Con `calibration_file` vacio se conserva la
configuracion aproximada anterior.

Despues, reconstruir y regenerar figuras:

```bash
./build/scanner3d --config config/video_captura.json
./.venv/bin/python tools/analysis/visualize_result.py --capture-dir out/video_captura
```

## 5. Autocalibracion aproximada sin tablero (solo experimento)

Mientras no existan fotos reales del tablero, se puede estimar una calibracion aproximada a
partir de la reconstruccion del primer test:

```bash
./.venv/bin/python tools/calibration/self_calibrate.py \
  --capture-dir out/video_captura \
  --config config/video_captura.json \
  --optimize fx,fy,k1,k2 \
  --output calibration/camera_calibration_guess.json
```

- Usa `ba_observations.csv`, `ba_poses.csv` y `cloud.ply`.
- Optimiza conjuntamente poses, puntos e intrinsicos/distorsion seleccionados con Levenberg-Marquardt y Schur.
- Salida en JSON compatible con `calibration_file`.
- Los resultados de este intento estan documentados en `calibration/README.md`.
- No reemplaza un tablero: en el primer test la estimacion resulto ambigua y no se aplico a la configuracion.

## Notas

- Las fotos de calibracion deben tomarse con la misma configuracion de camara que el video/fotos del escaneo.
- Cambiar de lente, recortar la imagen o cambiar la relacion de aspecto invalida la calibracion.
- El modelo de distorsion usado es el de OpenCV: `k1`, `k2`, `p1`, `p2`, `k3`.

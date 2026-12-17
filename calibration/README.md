# calibration

Estado de la calibracion del proyecto.

## Configuracion activa

`config/video_captura.json` mantiene:

```json
"calibration_file": ""
```

Por ahora se usa la opcion B:

```text
fx = fy = 600
cx = 400
cy = 300
k1 = k2 = k3 = p1 = p2 = 0
```

## Intento de autocalibracion (sin tablero)

Se agrego `tools/calibration/self_calibrate.py`, que optimiza intrinsicos y distorsion usando la
reconstruccion del primer test (`ba_observations.csv`, `ba_poses.csv`, `cloud.ply`).

Resultados obtenidos al ajustar sobre la reconstruccion existente y luego aplicar la configuracion
estimada a todo el pipeline:

| Parametros | Estimacion | Error medio ajuste | Pipeline aplicado |
|---|---|---|---|
| `fx,k1` | fx=600.50, k1=-0.0706 | 0.5167 px | 5/33 imagenes, 340 puntos, BA 0.692 px |
| `fx,fy,k1` | fx=622.59, fy=623.79, k1=-0.0513 | 0.5185 px | 5/33 imagenes, 320 puntos, BA 0.670 px |
| `fx,fy` | fx=649.59, fy=649.56 | 0.5192 px | 16/33 imagenes, 678 puntos, BA 0.492 px |
| `fx,fy,k1,k2` | fx=621.42, fy=622.48, k1=-0.0716, k2=0.0362 | 0.5188 px | 25/33 imagenes, 1170 puntos, BA 0.544 px |
| `fx,fy,cx,cy,k1,k2` | fx=615.78, fy=619.12, cx=420.19, k1=-0.0182, k2=-0.0421 | 0.5122 px | 12/33 imagenes, 477 puntos, BA 0.567 px |
| `fx,fy,k1,k2,p1,p2` | fx=615.38, fy=618.38, k1=0.0361, p1=-0.0331, p2=-0.0301 | 0.4992 px | 2/33 imagenes, 76 puntos |

Referencia actual (sin calibrar):

```text
fx=fy=600, distorsion 0
26/33 imagenes, 1019 puntos
BA medio 0.528 px, mediana 0.396 px, maximo 6.526 px
```

Conclusion: la autocalibracion con este video 800x600 es ambigua/inestable. El focal salta entre
600 y 650 segun los parametros, y las distorsiones con mas libertad sobreajustan. Aplicar la
estimacion reduce la cobertura de imagenes o empeora el error maximo; no hay una mejora clara
sobre la opcion B. Por eso no se activo `calibration_file`.

## Corrida con la calibracion estimada y comparacion visual

Se guardo la mejor estimacion experimental en `calibration/camera_calibration_guess.json`:

```text
fx=621.418199, fy=622.476743, cx=400, cy=300
k1=-0.071643, k2=0.036247, k3=p1=p2=0
```

Se ejecuto el pipeline completo en una carpeta separada para no tocar la linea base:

```bash
./build/scanner3d --config config/video_captura_selfcal.json --out out/video_captura_selfcal
./.venv/bin/python tools/analysis/visualize_result.py \
  --capture-dir out/video_captura_selfcal \
  --config config/video_captura_selfcal.json
./.venv/bin/python tools/analysis/compare_calibrations.py \
  --baseline-dir out/video_captura --baseline-config config/video_captura.json \
  --candidate-dir out/video_captura_selfcal --candidate-config config/video_captura_selfcal.json \
  --output out/video_captura_selfcal/figures/calibration_comparison.png
```

Comparacion de metricas:

| Metrica | Linea base K=600 | Self-cal K~622 |
|---|---|---|
| Imagenes registradas | 26/33 | 25/33 |
| Puntos en nube | 1019 | 1170 |
| Puntos proyectados en `img_020.jpg` | 997 | 1161 |
| Puntos proyectados en `img_017.jpg` | 1011 | 1165 |
| BA medio | 0.528 px | 0.544 px |
| BA mediana | 0.396 px | 0.399 px |
| BA maximo | 6.526 px | 8.623 px |

Figura de comparacion (frame real, linea base y self-cal):

```text
out/video_captura_selfcal/figures/calibration_comparison.png
```

Interpretacion: la autocalibracion agrega puntos e incrementa la densidad proyectada, pero pierde una
imagen registrada y empeora levemente el error medio/maximo. En la comparacion visual la alineacion
es muy similar; no hay una mejora clara que justifique cambiar la configuracion oficial. Por eso
`config/video_captura.json` sigue con `calibration_file` vacio.

## Calibracion real pendiente

Para obtener una calibracion confiable se necesita el tablero de ajedrez fisico. Seguir
`tools/calibration/README.md`:

1. generar e imprimir `checkerboard_9x6_18mm.pdf` al 100 % de escala;
2. tomar 10-20 fotos con el mismo celular/lente/resolucion/relacion de aspecto del escaneo;
3. ejecutar `tools/calibration/calibrate_camera.py`;
4. activar `calibration_file` en `config/video_captura.json`;
5. reejecutar pipeline y figuras, comparando cobertura y error contra la linea base actual.

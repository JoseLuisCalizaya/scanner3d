# Fase 0 — Alcance y criterios de éxito

## Objetivo

Construir un escáner 3D fotogramétrico **desde cero y en C++17** que, a partir de
un conjunto de fotos de un objeto real, genere una **nube de puntos 3D** y permita
mostrar tanto el proceso de captura como el resultado obtenido.

## Decisiones de alcance (confirmadas)

| Tema | Decisión |
|---|---|
| Salida principal | **Nube de puntos 3D dispersa** en `out/video_captura/cloud.ply` en primera instancia. La malla se agrega solo si el tiempo alcanza |
| Objeto de prueba | **Por definir** antes de capturar (la taza/*mug* queda solo como ejemplo) |
| Cámara | **Cámara del celular** (lente principal, sin zoom digital) |
| Captura | **Manual**, sin turntable: 20–40 fotos alrededor del objeto en 2–3 alturas, con 60–80 % de solapamiento |
| Núcleo | C++17 propio: características, matching, RANSAC, geometría de dos vistas, SfM incremental, triangulación y *bundle adjustment* |
| Dependencias mínimas | CMake (build), Eigen (álgebra lineal) y OpenCV 5 solo para captura/E-S de imágenes y calibración de cámara |
| Python | Solo apoyo: extraer frames, contact sheet, QC, datos sintéticos, validación y figuras del reporte. No forma parte del binario final |
| GPU/CUDA | Opcional. El entorno actual tiene `nvcc` pero no driver utilizable, así que el plan base es CPU + OpenMP |
| Malla densa / Poisson | Opcional y fuera del alcance mínimo |
| Tiempo real | Fuera de alcance |

## Entregables

1. **Evidencia de captura**: video/fotos del recorrido manual, *contact sheet* y protocolo aplicado.
2. **Repositorio C++** con CMake y binario `scanner3d`.
3. **Resultado mínimo**: `out/video_captura/cloud.ply` con colores, más logs de ejecución.
4. **Visualización** del resultado (visor/renders) para la demo.
5. **Reporte** con diagrama del pipeline, explicación de algoritmos, uso mínimo de software externo, métricas y capturas.
6. **Pruebas**: datos sintéticos y ejecución completa con el dataset real.
7. *(Opcional, si el tiempo alcanza)* Malla 3D exportada en `out/mesh.obj`.

## Criterios de éxito

### Captura
- Al menos 20 fotos válidas (objetivo: 36) alrededor de 360°.
- Objeto enfocado, sin desenfoque de movimiento, con iluminación difusa y exposición estable.
- Solapamiento visual entre fotos consecutivas de al menos 60 %.
- Evidencia de captura registrada (video o fotos del montaje y *contact sheet*).

### Reconstrucción
- Al menos 26 de 33 imagenes registradas en el modelo (78.8 %; objetivo minimo actual).
- Error de reproyeccion medio despues del *bundle adjustment* <= 2 px.
- Nube con al menos 1000 puntos 3D y forma reconocible del objeto.
- Ejecución reproducible en CPU (objetivo: < 5 min con 24–36 fotos en el equipo actual).

### Cumplimiento académico
- Todo el núcleo de reconstrucción está implementado en C++ propio.
- Las únicas librerías externas del binario son Eigen (matemática) y OpenCV (solo captura/E-S de imágenes y calibración).
- COLMAP/pycolmap y Open3D **no** se usan; OpenCV **no** se usa para features, matching, RANSAC, SfM ni reconstrucción.
- El proceso de captura y el resultado se muestran explícitamente en la demo/reporte.

## Política de dependencias

| Permitido en el binario final | Uso |
|---|---|
| CMake + compilador C++17 | Construcción |
| Eigen | Matrices, SVD, álgebra lineal y optimización |
| OpenCV 5 (`core`, `imgproc`, `imgcodecs`, `videoio`) | Captura, lectura/escritura de imagenes, calibracion de camara opcional y dibujo de diagnosticos (previews) |
| OpenMP (opcional) | Paralelizar bucles de matching/características |
| CUDA (opcional) | Solo kernels propios si el tiempo y el hardware lo permiten |

| Prohibido en el núcleo | Motivo |
|---|---|
| COLMAP / pycolmap | Hace todo el SfM y la reconstrucción dense |
| Open3D | Hace limpieza, normales y malla |
| OpenCV para reconstruccion | Deteccion/matching/geometria/SfM delegados (solo se permite para captura, E-S, calibracion y dibujo de diagnosticos) |
| scipy.optimize, trimesh, etc. | Núcleo fuera de C++ |

Python queda permitido como **herramienta de apoyo** para análisis, gráficas, captura rápida y generación de datos de prueba, siempre que el flujo final no dependa de él.

## Riesgos y mitigaciones

| Riesgo | Mitigación |
|---|---|
| Fotos borrosas o con poco solapamiento | Protocolo de captura + QC antes de reconstruir |
| Objeto sin textura, brillante o transparente | Elegir objeto mate y con textura; usar fondo con textura |
| *Bundle adjustment* inestable | Prototipar la matemática en Python y validar con datos sintéticos antes de portar a C++ |
| Tiempo insuficiente para reconstrucción densa | Entregar nube dispersa; densificación y malla quedan opcionales |
| Sin GPU disponible | Plan base en CPU; CUDA solo si se habilita el driver |
| Exigencia de "desde cero" | Mantener el núcleo en C++ y documentar cada dependencia |

## Cronograma de fases

| Fase | Contenido | Estado |
|---|---|---|
| 0 | Alcance, protocolo de captura, entorno y repositorio | Completada (decisiones confirmadas) |
| 1 | Captura y gestion de datos | Scripts listos; captura pendiente |
| 2 | Preparacion de imagenes y calibracion | En curso: opcion B fijada; config y carga de imagenes listas |
| 3 | Nucleo de reconstruccion en C++ | En curso: features, matching, geometria, sfm, bundle adjustment y pipeline separados; sigue exportacion |
| 4 | Exportacion, visualizacion y metricas | En curso: `cloud.ply`, `metrics.json` y figuras generadas; falta decision sobre outliers y reporte/demo |
| 5 | Validación, documentación y demo | Pendiente |

## Decisiones confirmadas

- [x] La primera entrega será una **nube de puntos dispersa**; la malla queda para después, solo si alcanza el tiempo.
- [x] La captura se hará con la **cámara del celular**.
- [x] La captura será **manual**, sin turntable.
- [ ] Definir el **objeto final** antes de capturar.

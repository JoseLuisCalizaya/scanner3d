# Fase 0 — Protocolo de captura de fotos

El objetivo es obtener fotos nítidas, con exposición estable y suficiente
solapamiento para que el algoritmo SfM encuentre correspondencias entre ellas.
La captura se hace **por fuera del binario**, con la **cámara del celular** y de
forma **manual**; luego se organiza en `data/captures/<objeto>/`.

## 1. Preparación del objeto y del entorno

- Elegir un objeto **mate y con textura** (el objeto final está por definir; debe evitar transparencias, brillos fuertes y superficies repetitivas).
- Colocar el objeto sobre una superficie estable y un fondo con **textura fina** (por ejemplo, un mantel o cartulina con patrón impreso). Eso ayuda a que el algoritmo encuentre características, sin tapar el objeto.
- Iluminación **difusa**: luz de ventana o dos lámparas; evitar flash directo, sombras duras y luces que cambien entre fotos.
- No hay turntable: el objeto permanece quieto y **la persona camina alrededor** con el celular, manteniendo el objeto centrado.

## 2. Configuración del celular

- Usar la **lente principal (1x)**; evitar ultraangular, teleobjetivo digital o modo retrato.
- Resolución: 12 MP o la mayor disponible; formato JPG de alta calidad (o PNG si se puede).
- Bloquear enfoque y exposición (en iPhone: mantener pulsado para fijar AE/AF; en Android: usar modo Pro o bloquear AE/AF si está disponible).
- No usar flash, filtros, HDR agresivo ni edición automática.
- No hacer zoom entre fotos: acercarse o alejarse caminando.
- Mantener el objeto ocupando aproximadamente **60–70 % del encuadre**.
- Sujetar el celular con las dos manos y mover el cuerpo, no solo los brazos, para evitar desenfoque.
- Orientación de la foto constante (todas horizontales o todas verticales).
- Desactivar el bloqueo de rotación si es necesario para mantener la misma orientación.

## 3. Trayectoria de captura

Se propone capturar **3 anillos** alrededor del objeto, con 12 posiciones por anillo
(recorrido manual; si el espacio es incómodo, usar 8–10 posiciones por anillo y
mantener el solapamiento):

| Anillo | Altura de la cámara | Inclinación | Fotos |
|---|---|---|---|
| 0 | Baja (aprox. 15° por debajo del centro) | Leve hacia arriba | 12 |
| 1 | Media (a la altura del centro) | Horizontal | 12 |
| 2 | Alta (aprox. 15° por encima del centro) | Leve hacia abajo | 12 |

- Avanzar en pasos aproximados de **30°** alrededor del objeto.
- Mantener una distancia y un radio similares en todo el recorrido.
- En cada posición, revisar que la foto esté enfocada antes de continuar.
- Mínimo viable: 20–24 fotos. Objetivo recomendado: 36.
- Opcional como respaldo: grabar un video de 20–30 s caminando alrededor; luego extraer frames con el script de apoyo.
- Para documentar el proceso manual: pedir a otra persona que grabe un video corto o timelapse mientras se toman las fotos, o grabar con el celular en un soporte antes de empezar.

## 4. Evidencia del proceso de captura

Para cumplir el requisito "mostrar el proceso de captura", guardar también:

1. Una foto o video del montaje (cámara, objeto, iluminación, turntable si aplica).
2. Un video corto o timelapse del recorrido de captura.
3. Un `contact_sheet.png` con todas las fotos ordenadas.
4. Un diagrama simple de la trayectoria (anillos/posiciones).

## 5. Organización de archivos

Estructura propuesta:

```text
data/captures/<objeto>/
├── raw/                    # fotos originales, sin editar
│   ├── img_000.jpg
│   ├── img_001.jpg
│   └── ...
├── video/                  # video de captura / timelapse (opcional)
├── evidence/               # fotos del montaje
├── contact_sheet.png
└── metadata.csv            # nombre, anillo, ángulo, fecha, cámara
```

Reglas de nombres:
- Fotos ordenadas secuencialmente: `img_000.jpg`, `img_001.jpg`, …
- Si se captura por anillos: `ring0_00.jpg` … `ring0_11.jpg`, `ring1_00.jpg`, etc.
- No editar color, recorte ni rotación de las fotos originales.

## 6. Transferencia de fotos del celular al equipo

- Conectar el celular por cable USB y copiar la carpeta de fotos a `data/captures/<objeto>/raw/`.
- Alternativa: usar Google Drive o `scp`/`rsync` desde el celular.
- No editar ni recortar las fotos originales.
- Como prueba rápida de que la webcam del equipo funciona, se puede usar `ffmpeg`, pero la captura oficial del proyecto será con el celular:

```bash
v4l2-ctl --list-devices
ffmpeg -f v4l2 -video_size 1280x720 -i /dev/video0 -frames:v 1 img_000.jpg
```

## 7. Lista de verificación antes de reconstruir

- [ ] El objeto final está definido y cumple con ser mate/con textura.
- [ ] Hay al menos 20 fotos en `raw/`, tomadas con el celular y recorrido manual.
- [ ] Las fotos están nítidas y sin desenfoque de movimiento.
- [ ] La exposición y el color son similares entre fotos.
- [ ] El objeto aparece completo y centrado en cada foto.
- [ ] Hay solapamiento visible entre fotos consecutivas (≥ 60 %).
- [ ] Se recorrió todo el objeto (360° y parte superior/inferior).
- [ ] Existe evidencia de captura (montaje, video/timelapse, contact sheet).
- [ ] `metadata.csv` está completo.

"""Ángulo y distancia al ladrón a partir de la cámara, el LIDAR o la profundidad.

Módulo sin ROS (solo math y numpy) para poder probarlo con tests.

Convenio (el de ROS): x hacia delante, y hacia la izquierda, ángulos positivos
en sentido antihorario. Un objeto a la izquierda en la imagen tiene ángulo > 0.

Para decidir "pillado" se combinan:
- el ángulo, que sale de la columna del centroide de la mancha y los intrínsecos
  de la cámara (`angulo_desde_pixel`);
- la distancia en ese ángulo, con el LIDAR (`distancia_lidar`) o con la imagen de
  profundidad dentro de la mancha (`distancia_profundidad`).
"""

import math

import numpy as np


def angulo_desde_pixel(u, fx, cx):
    """Ángulo (rad) al que está la columna `u` respecto al eje óptico de la cámara."""
    return -math.atan2(u - cx, fx)


def alto_aparente(f, alto, distancia):
    """Alto en píxeles con el que se ve un objeto de `alto` m a `distancia` m (focal `f` px)."""
    return f * alto / distancia


def normalizar_angulo(a):
    """Lleva un ángulo al rango (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def distancia_lidar(rangos, angulo_min, incremento, angulo, ventana=math.radians(4.0),
                    rango_min=0.05, rango_max=12.0):
    """Distancia (m) del LIDAR en la dirección `angulo`, o None si no hay lectura válida.

    Se toma la MEDIANA de los haces dentro de ±`ventana` rad alrededor de `angulo`,
    para que un haz perdido o espurio no estropee la medida. Ignora inf, NaN y
    lecturas fuera de [rango_min, rango_max].
    """
    n = len(rangos)
    if n == 0 or incremento == 0:
        return None
    angulo = normalizar_angulo(angulo)
    # Índice central y semianchura en haces. El LIDAR puede no cubrir los 360°.
    centro = (angulo - angulo_min) / incremento
    medio = max(1.0, ventana / abs(incremento))
    primero = int(math.ceil(centro - medio))
    ultimo = int(math.floor(centro + medio))
    valores = []
    for i in range(primero, ultimo + 1):
        if 0 <= i < n:
            r = rangos[i]
            if math.isfinite(r) and rango_min <= r <= rango_max:
                valores.append(r)
    if not valores:
        return None
    return float(np.median(valores))


def distancia_profundidad(profundidad, bbox, escala=0.001, fraccion_central=0.5,
                          rango_min=0.3, rango_max=8.0):
    """Distancia (m) a la mancha según la imagen de profundidad, o None.

    profundidad: array 2D. La Astra publica uint16 en milímetros (escala=0.001);
        si fuese float32 en metros, escala=1.0.
    bbox: (x, y, ancho, alto) de la mancha en la imagen de profundidad (que debe
        estar registrada con la de color; si no, las coordenadas no coinciden).
    Se usa la mediana de la zona central de la caja (fraccion_central de su
    tamaño), ignorando ceros (sin medida) y valores fuera de rango.
    """
    x, y, w, h = bbox
    alto, ancho = profundidad.shape[:2]
    mx = int(w * (1.0 - fraccion_central) / 2.0)
    my = int(h * (1.0 - fraccion_central) / 2.0)
    x0, x1 = max(0, x + mx), min(ancho, x + w - mx)
    y0, y1 = max(0, y + my), min(alto, y + h - my)
    if x1 <= x0 or y1 <= y0:
        return None
    zona = profundidad[y0:y1, x0:x1].astype(np.float64) * escala
    validos = zona[np.isfinite(zona) & (zona >= rango_min) & (zona <= rango_max)]
    if validos.size == 0:
        return None
    return float(np.median(validos))


def posicion_ladron(pose_poli, angulo, distancia):
    """Posición (x, y) en el mapa del ladrón visto a `angulo` y `distancia` del poli.

    pose_poli: (x, y, yaw) del poli en el mapa. `angulo` es relativo al frente del poli.
    """
    x, y, yaw = pose_poli
    return (x + distancia * math.cos(yaw + angulo),
            y + distancia * math.sin(yaw + angulo))

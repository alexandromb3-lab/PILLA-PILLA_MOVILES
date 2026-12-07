"""Detección de la mancha verde del ladrón en la imagen de la cámara del poli.

Módulo sin ROS (solo OpenCV y numpy) para poder probarlo con tests y calibrarlo
con imágenes sueltas.

Para evitar falsos positivos con otros objetos verdes:
- la mancha debe tener un área mínima en píxeles (`area_minima`);
- y un alto mínimo (`alto_minimo`), que es lo que limita hasta dónde ve el poli;
- debe verse en `fotogramas_seguidos` fotogramas consecutivos antes de dar la
  detección por buena (`Deteccion.confirmada`).
"""

from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

# Verde "típico" en HSV de OpenCV (H va de 0 a 179). Hay que recalibrarlo con la
# luz real del laboratorio: ros2 run pillapilla calibrar_verde
HSV_BAJO_DEFECTO = (35, 80, 50)
HSV_ALTO_DEFECTO = (85, 255, 255)


@dataclass
class Deteccion:
    """Resultado de analizar un fotograma."""
    u: float                          # centroide, columna (px)
    v: float                          # centroide, fila (px)
    area: float                       # área de la mancha (px²)
    bbox: Tuple[int, int, int, int]   # x, y, ancho, alto
    confirmada: bool = False          # visto en suficientes fotogramas seguidos


def mascara_verde(bgr, hsv_bajo, hsv_alto, kernel=5):
    """Máscara binaria de los píxeles verdes, con ruido limpiado."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mascara = cv2.inRange(hsv, np.array(hsv_bajo, dtype=np.uint8),
                          np.array(hsv_alto, dtype=np.uint8))
    if kernel > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel, kernel))
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_OPEN, k)    # quita motas
        mascara = cv2.morphologyEx(mascara, cv2.MORPH_CLOSE, k)   # tapa agujeros
    return mascara


def mayor_mancha(mascara, area_minima, alto_minimo=0.0):
    """Mancha más grande de la máscara (Deteccion sin confirmar) o None."""
    contornos, _ = cv2.findContours(mascara, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contornos:
        return None
    mejor = max(contornos, key=cv2.contourArea)
    area = cv2.contourArea(mejor)
    if area < area_minima:
        return None
    momentos = cv2.moments(mejor)
    if momentos['m00'] == 0:
        return None
    u = momentos['m10'] / momentos['m00']
    v = momentos['m01'] / momentos['m00']
    bbox = tuple(int(c) for c in cv2.boundingRect(mejor))
    if bbox[3] < alto_minimo:
        return None
    return Deteccion(u=u, v=v, area=area, bbox=bbox)


class DetectorVerde:
    """Detector con memoria de fotogramas: confirma tras N seguidos."""

    def __init__(self, hsv_bajo=HSV_BAJO_DEFECTO, hsv_alto=HSV_ALTO_DEFECTO,
                 area_minima=300.0, fotogramas_seguidos=4, kernel=5):
        self.hsv_bajo = tuple(hsv_bajo)
        self.hsv_alto = tuple(hsv_alto)
        self.area_minima = area_minima
        self.fotogramas_seguidos = max(1, int(fotogramas_seguidos))
        self.kernel = kernel
        self._seguidos = 0

    def reiniciar(self):
        self._seguidos = 0

    def procesar(self, bgr, alto_minimo=0.0) -> Optional[Deteccion]:
        """Analiza un fotograma BGR. Devuelve la detección (confirmada o no) o None.

        alto_minimo: píxeles de alto por debajo de los cuales está demasiado lejos.
        """
        mascara = mascara_verde(bgr, self.hsv_bajo, self.hsv_alto, self.kernel)
        deteccion = mayor_mancha(mascara, self.area_minima, alto_minimo)
        if deteccion is None:
            self._seguidos = 0
            return None
        self._seguidos += 1
        deteccion.confirmada = self._seguidos >= self.fotogramas_seguidos
        return deteccion


def dibujar(bgr, deteccion):
    """Copia del fotograma con la detección dibujada (para depurar en RViz)."""
    salida = bgr.copy()
    if deteccion is not None:
        x, y, w, h = deteccion.bbox
        color = (0, 255, 0) if deteccion.confirmada else (0, 200, 255)
        cv2.rectangle(salida, (x, y), (x + w, y + h), color, 2)
        cv2.circle(salida, (int(deteccion.u), int(deteccion.v)), 4, (0, 0, 255), -1)
    return salida

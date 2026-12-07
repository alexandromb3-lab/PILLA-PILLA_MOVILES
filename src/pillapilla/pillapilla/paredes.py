"""Paredes con altura para mvsim a partir del mapa de SLAM (.yaml + .pgm).

Las celdas ocupadas se convierten en segmentos de pared, contra los que chocan el LIDAR y
los robots y que tapan la vista de la cámara. Así el mundo simulado es el mismo mapa que
cargan AMCL y Nav2. Lo usa sim_poli.launch.py cada vez que arranca.
"""

import os

import cv2
import numpy as np
import yaml


def segmentos_paredes(ocupado, resolucion, origen, epsilon_px=1.0):
    """Segmentos ((x1, y1), (x2, y2)) en metros que siguen las celdas ocupadas (máscara 0/1)."""
    alto = ocupado.shape[0]

    def a_metros(p):
        return (float(origen[0] + (p[0] + 0.5) * resolucion),
                float(origen[1] + (alto - 1 - p[1] + 0.5) * resolucion))

    segmentos = []
    contornos, jerarquia = cv2.findContours(ocupado.astype(np.uint8), cv2.RETR_CCOMP,
                                            cv2.CHAIN_APPROX_NONE)
    for i, c in enumerate(contornos):
        if jerarquia[0][i][3] != -1:    # borde de un hueco: no hace falta y frena la simulación
            continue
        puntos = [a_metros(p) for p in cv2.approxPolyDP(c, epsilon_px, True).reshape(-1, 2)]
        if len(puntos) == 1:        # celda suelta: un tramo del tamaño de la celda
            x, y = puntos[0]
            segmentos.append(((x - resolucion / 2, y), (x + resolucion / 2, y)))
        elif len(puntos) == 2:
            segmentos.append(tuple(puntos))
        else:
            segmentos += list(zip(puntos, puntos[1:] + puntos[:1]))
    return segmentos


def xml_paredes(ruta_yaml, altura=1.0):
    """Elemento <walls> de mvsim con las paredes del mapa."""
    with open(ruta_yaml) as f:
        meta = yaml.safe_load(f)
    ruta = os.path.join(os.path.dirname(ruta_yaml), meta['image'])
    img = cv2.imread(ruta, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f'No puedo leer la imagen del mapa: {ruta}')
    ocupacion = img / 255.0 if meta.get('negate') else 1.0 - img / 255.0
    segmentos = segmentos_paredes(ocupacion > meta['occupied_thresh'],
                                  meta['resolution'], meta['origin'])
    puntos = '\n'.join(f'<pt>{a[0]:.3f} {a[1]:.3f}</pt> <pt>{b[0]:.3f} {b[1]:.3f}</pt>'
                       for a, b in segmentos)
    return (f'<walls>\n<color>#707078</color>\n<wallThickness>{meta["resolution"]}</wallThickness>\n'
            f'<wallHeight>{altura}</wallHeight>\n<shape>\n{puntos}\n</shape>\n</walls>\n')

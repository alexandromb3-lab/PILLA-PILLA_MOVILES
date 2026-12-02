"""Estrategia del poli: dónde cortarle el paso al ladrón y por dónde buscarlo.

Módulo sin ROS (reutiliza `rutas.py`) para poder probarlo con tests.

Intercepción
------------
El poli recibe UNA vez la posición del ladrón y sabe dónde está la casa. Se
estima el camino del ladrón hacia casa (con el planificador de Nav2, o con una
recta) y, para cada punto de ese camino, se compara:

    t_ladron(p) = s(p) / v_ladron          (s = distancia recorrida por el ladrón)
    t_poli(p)   = t_reaccion + d_poli(p) / v_poli

El poli "llega antes" a p si t_ladron - t_poli >= margen_seguridad. Entre los
puntos donde llega antes se elige el MÁS CERCANO A CASA: el ladrón puede escoger
cualquiera de sus rutas de escape (el poli no las conoce), pero todas acaban en
casa, así que esperar cerca de la entrada es lo más robusto. Si no hay ningún
punto alcanzable, plan B: ir a la entrada de casa y vigilar (decisión de diseño
del CLAUDE.md).

Búsqueda
--------
El mapa de calor es una lista fija de puntos [x, y, peso]. Se visitan primero los
más probables y cercanos.
"""

import math

from pillapilla import rutas


def distancia_poli_recta(pos_poli, factor_rodeo=1.3, distancia_pillado=0.0):
    """Función d_poli(p): distancia en línea recta × factor_rodeo, menos la de pillado."""
    def d_poli(p):
        return max(0.0, rutas.distancia(pos_poli, p) * factor_rodeo - distancia_pillado)
    return d_poli


def orientacion_hacia(origen, destino):
    """Yaw (rad) de la dirección que va de `origen` a `destino`."""
    return math.atan2(destino[1] - origen[1], destino[0] - origen[0])


def entrada_casa(casa, pos_ladron, radio_casa, holgura=0.3):
    """Plan B: punto justo fuera de la zona de casa, en la recta casa -> ladrón.

    Devuelve (x, y, yaw), mirando hacia el ladrón (de donde vendrá).
    """
    d = rutas.distancia(casa, pos_ladron)
    if d < 1e-6:
        dx, dy = 1.0, 0.0
    else:
        dx, dy = (pos_ladron[0] - casa[0]) / d, (pos_ladron[1] - casa[1]) / d
    r = radio_casa + holgura
    x, y = casa[0] + dx * r, casa[1] + dy * r
    return (x, y, orientacion_hacia((x, y), pos_ladron))


def punto_de_corte(camino_ladron, d_poli, casa, radio_casa, v_ladron, v_poli,
                   t_reaccion_poli=1.0, margen_seguridad=1.0, paso=0.25):
    """Mejor punto del camino del ladrón donde el poli llega antes que él.

    camino_ladron: lista de puntos (x, y) desde donde está el ladrón hasta casa.
    d_poli: función p -> distancia (m) que tiene que recorrer el poli hasta p.
    Devuelve (x, y, yaw, margen) con yaw mirando hacia donde vendrá el ladrón y
    margen = t_ladron - t_poli en ese punto (s), o None si no hay punto alcanzable.
    Los puntos dentro de la zona de casa no cuentan: ahí ya no se le puede pillar.
    """
    elegido = None
    anterior = None
    for p, s in rutas.muestrear(camino_ladron, paso):
        if rutas.distancia(p, casa) <= radio_casa:
            break
        t_ladron = s / v_ladron
        t_poli = t_reaccion_poli + d_poli(p) / v_poli
        margen = t_ladron - t_poli
        if margen >= margen_seguridad and anterior is not None:
            # Se queda con el último (el más cercano a casa) que cumpla.
            elegido = (p[0], p[1], orientacion_hacia(p, anterior), margen)
        anterior = p
    return elegido


def ordenar_busqueda(puntos, pos_poli, peso_distancia=0.1):
    """Orden de visita de los puntos del mapa de calor.

    puntos: lista de (x, y, peso). En cada paso se elige el punto que maximiza
    peso - peso_distancia * distancia_desde_donde_estoy (voraz): primero lo más
    probable, pero sin cruzar el mapa de un lado a otro sin necesidad.
    Devuelve la lista de (x, y) en el orden a recorrer.
    """
    pendientes = [tuple(p) for p in puntos]
    actual = (pos_poli[0], pos_poli[1])
    orden = []
    while pendientes:
        mejor = max(pendientes,
                    key=lambda q: q[2] - peso_distancia * rutas.distancia(actual, q))
        pendientes.remove(mejor)
        orden.append((mejor[0], mejor[1]))
        actual = (mejor[0], mejor[1])
    return orden

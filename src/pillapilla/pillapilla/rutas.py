"""Cálculo de la mejor ruta de escape del ladrón.

Este módulo es Python puro (sin ROS) para poder probarlo con tests sin lanzar nada.

Idea: para cada ruta candidata se recorre el camino en pasos pequeños. En cada
punto se compara cuánto tarda el ladrón en llegar a él con cuánto tardaría el
poli en ponerse a menos de `distancia_pillado` de ese punto. La diferencia es el
margen en ese punto. El margen de la ruta es el del PEOR punto (el más ajustado),
y el ladrón elige la ruta con más margen.

Los puntos que ya están dentro de la zona de casa no cuentan: ahí el ladrón ya
no puede ser pillado.

Simplificaciones (palancas para ajustar en simulación):
- El poli se mueve en línea recta multiplicada por `factor_rodeo` (> 1) para
  tener en cuenta que tiene que esquivar obstáculos.
- `t_reaccion_poli` es el tiempo que tarda el poli en recibir la posición,
  planificar y arrancar.
"""

import math

Punto = tuple  # (x, y)


def distancia(a, b):
    """Distancia euclídea entre dos puntos (x, y)."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def longitud(camino):
    """Longitud total de un camino dado como lista de puntos (x, y)."""
    return sum(distancia(a, b) for a, b in zip(camino, camino[1:]))


def muestrear(camino, paso):
    """Devuelve puntos cada `paso` metros a lo largo del camino.

    Cada elemento es (punto, s), donde s es la distancia recorrida desde el
    inicio del camino hasta ese punto. Incluye siempre el primer y último punto.
    """
    if not camino:
        return []
    muestras = [(tuple(camino[0]), 0.0)]
    s_acumulada = 0.0
    siguiente = paso
    for a, b in zip(camino, camino[1:]):
        tramo = distancia(a, b)
        if tramo == 0.0:
            continue
        while siguiente <= s_acumulada + tramo:
            t = (siguiente - s_acumulada) / tramo
            p = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            muestras.append((p, siguiente))
            siguiente += paso
        s_acumulada += tramo
    if muestras[-1][1] < s_acumulada:
        muestras.append((tuple(camino[-1]), s_acumulada))
    return muestras


def margen_ruta(camino, pos_poli, casa, radio_casa, v_ladron, v_poli,
                distancia_pillado=1.0, factor_rodeo=1.0, t_reaccion_poli=0.0,
                paso=0.25):
    """Margen en segundos del ladrón en el punto más ajustado de la ruta.

    Margen > 0: el ladrón pasa por todos los puntos antes de que el poli pueda
    llegar a cortarle. Margen < 0: el poli puede cortarle en algún punto.
    Devuelve math.inf si todo el camino está ya dentro de casa.
    """
    peor = math.inf
    for p, s in muestrear(camino, paso):
        if distancia(p, casa) <= radio_casa:
            # Al entrar en casa ya está a salvo: el resto no importa.
            break
        t_ladron = s / v_ladron
        d_poli = max(0.0, distancia(pos_poli, p) * factor_rodeo - distancia_pillado)
        t_poli = t_reaccion_poli + d_poli / v_poli
        peor = min(peor, t_poli - t_ladron)
    return peor


def elegir_ruta(caminos, pos_poli, casa, radio_casa, v_ladron, v_poli, **kwargs):
    """Elige la mejor ruta de escape.

    caminos: dict {nombre: lista de puntos (x, y)} desde la posición actual
             del ladrón hasta casa.
    pos_poli: (x, y) del poli o None si no se conoce.

    Devuelve (nombre_elegido, margenes) donde margenes es {nombre: margen} o
    None si no se conocía la posición del poli (entonces se elige la más corta).
    En caso de empate en el margen se elige la ruta más corta.
    """
    if not caminos:
        raise ValueError('No hay rutas de escape definidas')

    if pos_poli is None:
        nombre = min(caminos, key=lambda n: longitud(caminos[n]))
        return nombre, None

    margenes = {
        nombre: margen_ruta(camino, pos_poli, casa, radio_casa, v_ladron, v_poli,
                            **kwargs)
        for nombre, camino in caminos.items()
    }
    nombre = max(caminos, key=lambda n: (margenes[n], -longitud(caminos[n])))
    return nombre, margenes

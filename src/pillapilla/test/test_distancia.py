"""Tests del ángulo y la distancia al ladrón (no necesitan ROS en marcha)."""

import math

import numpy as np

from pillapilla import distancia


def test_angulo_centro_de_la_imagen_es_cero():
    assert distancia.angulo_desde_pixel(320, fx=570.0, cx=320.0) == 0.0


def test_angulo_izquierda_positivo_derecha_negativo():
    assert distancia.angulo_desde_pixel(100, 570.0, 320.0) > 0
    assert distancia.angulo_desde_pixel(500, 570.0, 320.0) < 0


def test_angulo_en_el_borde_coincide_con_el_campo_de_vision():
    # Con fx = (ancho/2) / tan(fov/2) el borde está a fov/2.
    fov = math.radians(60.0)
    fx = 320.0 / math.tan(fov / 2)
    assert abs(distancia.angulo_desde_pixel(0, fx, 320.0) - fov / 2) < 1e-9


# --- LIDAR

def scan_plano(valor, n=360):
    """LIDAR de 360 haces de 1° desde -180°, todos a `valor` m."""
    return [valor] * n, -math.pi, math.radians(1.0)


def test_lidar_distancia_en_la_direccion_pedida():
    rangos, amin, inc = scan_plano(5.0)
    for i in range(177, 184):               # un objeto de ±3° justo delante (haz 180 = 0°)
        rangos[i] = 2.0
    assert distancia.distancia_lidar(rangos, amin, inc, 0.0) == 2.0


def test_lidar_mediana_ignora_un_haz_espurio():
    rangos, amin, inc = scan_plano(3.0)
    rangos[180] = 0.4                       # un haz suelto mucho más cerca
    assert distancia.distancia_lidar(rangos, amin, inc, 0.0) == 3.0


def test_lidar_ignora_inf_y_nan():
    rangos, amin, inc = scan_plano(math.inf)
    for i in range(176, 185):
        rangos[i] = 1.5
    rangos[180] = math.nan
    assert distancia.distancia_lidar(rangos, amin, inc, 0.0) == 1.5


def test_lidar_sin_lecturas_validas_devuelve_none():
    rangos, amin, inc = scan_plano(math.inf)
    assert distancia.distancia_lidar(rangos, amin, inc, 0.0) is None


def test_lidar_fuera_de_su_campo_devuelve_none():
    # LIDAR frontal de 180° (-90°..90°): atrás no mide.
    rangos = [2.0] * 181
    assert distancia.distancia_lidar(rangos, -math.pi / 2, math.radians(1.0), math.pi) is None


def test_lidar_angulo_envuelve_correctamente():
    rangos, amin, inc = scan_plano(4.0)
    assert distancia.distancia_lidar(rangos, amin, inc, 2 * math.pi) == 4.0


# --- Profundidad

def test_profundidad_mediana_en_milimetros():
    prof = np.zeros((100, 100), dtype=np.uint16)
    prof[40:60, 40:60] = 800                # 0,8 m
    d = distancia.distancia_profundidad(prof, (40, 40, 20, 20), escala=0.001)
    assert abs(d - 0.8) < 1e-6


def test_profundidad_ignora_ceros():
    prof = np.zeros((100, 100), dtype=np.uint16)
    prof[45:55, 45:55] = 1500
    d = distancia.distancia_profundidad(prof, (40, 40, 20, 20))
    assert abs(d - 1.5) < 1e-6


def test_profundidad_sin_datos_o_fuera_de_imagen():
    prof = np.zeros((100, 100), dtype=np.uint16)
    assert distancia.distancia_profundidad(prof, (40, 40, 20, 20)) is None
    assert distancia.distancia_profundidad(prof, (200, 200, 20, 20)) is None


def test_profundidad_float_en_metros():
    prof = np.full((50, 50), 2.0, dtype=np.float32)
    assert distancia.distancia_profundidad(prof, (10, 10, 20, 20), escala=1.0) == 2.0


# --- Posición

def test_posicion_ladron_delante_del_poli():
    x, y = distancia.posicion_ladron((1.0, 2.0, 0.0), 0.0, 3.0)
    assert (round(x, 6), round(y, 6)) == (4.0, 2.0)


def test_posicion_ladron_con_giro_y_angulo():
    # Poli mirando al norte (+y), ladrón 90° a su izquierda -> hacia -x.
    x, y = distancia.posicion_ladron((0.0, 0.0, math.pi / 2), math.pi / 2, 2.0)
    assert abs(x + 2.0) < 1e-9 and abs(y) < 1e-9


def test_alto_aparente_baja_con_la_distancia():
    assert distancia.alto_aparente(554.0, 0.5, 1.0) == 277.0
    assert distancia.alto_aparente(554.0, 0.5, 2.0) == 138.5

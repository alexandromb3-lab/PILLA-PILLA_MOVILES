"""Tests de la estrategia del poli (no necesitan ROS en marcha)."""

import math

from pillapilla import intercepcion, rutas

CASA = (10.0, 0.0)
CAMINO = [(0.0, 0.0), (10.0, 0.0)]      # el ladrón va en recta hacia casa


def d_poli_desde(pos):
    return intercepcion.distancia_poli_recta(pos, factor_rodeo=1.0)


def corte(pos_poli, **kw):
    args = dict(casa=CASA, radio_casa=0.5, v_ladron=0.3, v_poli=0.3,
                t_reaccion_poli=0.0, margen_seguridad=0.0)
    args.update(kw)
    return intercepcion.punto_de_corte(CAMINO, d_poli_desde(pos_poli), **args)


def test_poli_cerca_de_casa_corta_cerca_de_la_entrada():
    r = corte((10.0, 3.0))
    assert r is not None
    x, y, yaw, margen = r
    assert margen >= 0
    assert 8.5 < x <= 9.5                 # cerca de casa pero fuera del radio
    assert abs(math.cos(yaw) + 1.0) < 0.1  # mira hacia atrás (hacia el ladrón)


def test_poli_lejos_de_casa_no_llega():
    assert corte((10.0, 100.0)) is None


def test_poli_en_el_camino_a_mitad_alcanza_un_punto():
    r = corte((6.0, 0.0))
    assert r is not None and r[0] > 5.0


def test_el_punto_elegido_esta_fuera_de_casa():
    r = corte((10.0, 1.0))
    assert rutas.distancia((r[0], r[1]), CASA) > 0.5


def test_mas_margen_exigido_acerca_el_punto_a_la_salida():
    holgado = corte((10.0, 3.0), margen_seguridad=0.0)
    estricto = corte((10.0, 3.0), margen_seguridad=20.0)
    assert holgado is not None and estricto is not None
    assert estricto[0] <= holgado[0]
    assert estricto[3] >= 20.0


def test_t_reaccion_grande_impide_el_corte():
    assert corte((10.0, 3.0), t_reaccion_poli=1000.0) is None


def test_camino_ya_dentro_de_casa_no_da_punto():
    r = intercepcion.punto_de_corte([(9.8, 0.0), (10.0, 0.0)], d_poli_desde((0, 0)),
                                    CASA, 0.5, 0.3, 0.3)
    assert r is None


def test_entrada_casa_esta_en_la_recta_hacia_el_ladron_y_mira_a_el():
    x, y, yaw = intercepcion.entrada_casa(CASA, (0.0, 0.0), radio_casa=0.5, holgura=0.3)
    assert abs(rutas.distancia((x, y), CASA) - 0.8) < 1e-9
    assert x < CASA[0] and abs(y) < 1e-9
    assert abs(abs(yaw) - math.pi) < 1e-9


def test_entrada_casa_con_ladron_encima_no_falla():
    x, y, yaw = intercepcion.entrada_casa(CASA, CASA, 0.5)
    assert math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)


def test_ordenar_busqueda_prioriza_peso():
    puntos = [(1.0, 0.0, 0.2), (2.0, 0.0, 0.9), (3.0, 0.0, 0.5)]
    orden = intercepcion.ordenar_busqueda(puntos, (0.0, 0.0), peso_distancia=0.0)
    assert orden == [(2.0, 0.0), (3.0, 0.0), (1.0, 0.0)]


def test_ordenar_busqueda_con_distancia_prefiere_lo_cercano():
    puntos = [(1.0, 0.0, 0.5), (20.0, 0.0, 0.6)]
    orden = intercepcion.ordenar_busqueda(puntos, (0.0, 0.0), peso_distancia=0.1)
    assert orden[0] == (1.0, 0.0)


def test_ordenar_busqueda_incluye_todos_una_vez():
    puntos = [(float(i), 0.0, 0.5) for i in range(6)]
    orden = intercepcion.ordenar_busqueda(puntos, (0.0, 0.0))
    assert sorted(orden) == sorted((p[0], p[1]) for p in puntos)

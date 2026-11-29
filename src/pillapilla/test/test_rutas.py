"""Tests del cálculo de rutas de escape (no necesitan ROS en marcha)."""

import math

from pillapilla import rutas


def test_longitud():
    assert rutas.longitud([(0, 0), (3, 0), (3, 4)]) == 7.0


def test_muestrear_incluye_extremos():
    muestras = rutas.muestrear([(0, 0), (1, 0)], 0.3)
    assert muestras[0] == ((0, 0), 0.0)
    assert muestras[-1][1] == 1.0
    assert len(muestras) == 5  # 0, 0.3, 0.6, 0.9, 1.0


def test_margen_poli_lejos_es_positivo():
    camino = [(0, 0), (5, 0)]
    margen = rutas.margen_ruta(camino, pos_poli=(0, 20), casa=(5, 0), radio_casa=0.5,
                               v_ladron=0.3, v_poli=0.3)
    assert margen > 0


def test_margen_poli_en_el_camino_es_negativo():
    camino = [(0, 0), (5, 0)]
    margen = rutas.margen_ruta(camino, pos_poli=(3, 0), casa=(5, 0), radio_casa=0.5,
                               v_ladron=0.3, v_poli=0.3)
    assert margen < 0


def test_camino_dentro_de_casa_es_infinito():
    margen = rutas.margen_ruta([(0, 0), (0.1, 0)], pos_poli=(0, 1), casa=(0, 0),
                               radio_casa=0.5, v_ladron=0.3, v_poli=0.3)
    assert margen == math.inf


def test_elige_la_ruta_lejos_del_poli():
    # Ladrón en (0, 0), casa en (4, 0). Poli arriba en (2, 3).
    caminos = {
        'norte': [(0, 0), (0, 2), (4, 2), (4, 0)],
        'sur': [(0, 0), (0, -2), (4, -2), (4, 0)],
    }
    nombre, margenes = rutas.elegir_ruta(caminos, (2, 3), casa=(4, 0), radio_casa=0.5,
                                         v_ladron=0.3, v_poli=0.3)
    assert nombre == 'sur'
    assert margenes['sur'] > margenes['norte']


def test_sin_poli_elige_la_mas_corta():
    caminos = {'larga': [(0, 0), (0, 5), (4, 0)], 'corta': [(0, 0), (4, 0)]}
    nombre, margenes = rutas.elegir_ruta(caminos, None, casa=(4, 0), radio_casa=0.5,
                                         v_ladron=0.3, v_poli=0.3)
    assert nombre == 'corta'
    assert margenes is None

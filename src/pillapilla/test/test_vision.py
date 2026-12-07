"""Tests de la detección del verde (no necesitan ROS en marcha)."""

import numpy as np

from pillapilla.vision import DetectorVerde, mascara_verde


def imagen(alto=120, ancho=160):
    return np.zeros((alto, ancho, 3), dtype=np.uint8)


def con_cuadrado(bgr, x, y, lado, color):
    bgr[y:y + lado, x:x + lado] = color
    return bgr


VERDE = (0, 200, 0)      # BGR
ROJO = (0, 0, 200)
AZUL = (200, 0, 0)


def test_sin_verde_no_detecta():
    det = DetectorVerde(fotogramas_seguidos=1)
    assert det.procesar(imagen()) is None


def test_detecta_cuadrado_verde_y_su_centro():
    det = DetectorVerde(area_minima=100, fotogramas_seguidos=1)
    d = det.procesar(con_cuadrado(imagen(), 40, 30, 20, VERDE))
    assert d is not None and d.confirmada
    assert abs(d.u - 49.5) < 1.0 and abs(d.v - 39.5) < 1.0
    assert d.bbox[2] >= 18 and d.bbox[3] >= 18


def test_ignora_otros_colores():
    det = DetectorVerde(area_minima=100, fotogramas_seguidos=1)
    img = con_cuadrado(imagen(), 10, 10, 30, ROJO)
    img = con_cuadrado(img, 80, 10, 30, AZUL)
    assert det.procesar(img) is None


def test_mancha_pequena_se_descarta():
    det = DetectorVerde(area_minima=300, fotogramas_seguidos=1)
    assert det.procesar(con_cuadrado(imagen(), 40, 30, 8, VERDE)) is None


def test_confirma_tras_varios_fotogramas_seguidos():
    det = DetectorVerde(area_minima=100, fotogramas_seguidos=3)
    img = con_cuadrado(imagen(), 40, 30, 20, VERDE)
    assert not det.procesar(img).confirmada
    assert not det.procesar(img).confirmada
    assert det.procesar(img).confirmada


def test_un_fotograma_sin_verde_reinicia_la_cuenta():
    det = DetectorVerde(area_minima=100, fotogramas_seguidos=3)
    img = con_cuadrado(imagen(), 40, 30, 20, VERDE)
    det.procesar(img)
    det.procesar(img)
    assert det.procesar(imagen()) is None
    assert not det.procesar(img).confirmada


def test_elige_la_mancha_mas_grande():
    det = DetectorVerde(area_minima=50, fotogramas_seguidos=1)
    img = con_cuadrado(imagen(), 10, 10, 12, VERDE)
    img = con_cuadrado(img, 100, 50, 30, VERDE)
    d = det.procesar(img)
    assert d.u > 100


def test_mascara_tiene_el_tamano_de_la_imagen():
    m = mascara_verde(imagen(), (35, 80, 50), (85, 255, 255))
    assert m.shape == (120, 160)


def test_demasiado_lejos_no_se_ve_ni_cuenta_fotogramas():
    det = DetectorVerde(area_minima=100, fotogramas_seguidos=2)
    img = con_cuadrado(imagen(), 40, 30, 20, VERDE)
    assert det.procesar(img, alto_minimo=30) is None
    assert not det.procesar(img, alto_minimo=15).confirmada
    assert det.procesar(img, alto_minimo=15).confirmada

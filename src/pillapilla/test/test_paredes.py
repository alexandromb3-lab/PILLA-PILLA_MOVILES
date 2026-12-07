import numpy as np
import pytest

from pillapilla.paredes import segmentos_paredes


def test_pared_recta_en_coordenadas_del_mapa():
    ocupado = np.zeros((10, 20), dtype=np.uint8)
    ocupado[9, 2:12] = 1                    # fila de abajo de la imagen = y mínima
    segmentos = segmentos_paredes(ocupado, 0.1, (-1.0, 5.0))
    xs = [p[0] for s in segmentos for p in s]
    ys = [p[1] for s in segmentos for p in s]
    assert min(xs) == pytest.approx(-0.75) and max(xs) == pytest.approx(0.15)
    assert ys == pytest.approx([5.05] * len(ys))


def test_celda_suelta_no_se_pierde():
    ocupado = np.zeros((5, 5), dtype=np.uint8)
    ocupado[2, 2] = 1
    (a, b), = segmentos_paredes(ocupado, 0.1, (0.0, 0.0))
    assert b[0] - a[0] == pytest.approx(0.1)


def test_mapa_sin_paredes():
    assert segmentos_paredes(np.zeros((5, 5), dtype=np.uint8), 0.1, (0.0, 0.0)) == []

"""Los dos equipos tienen su YAML: aquí se comprueba que hablan del mismo escenario."""

import os

import pytest
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


def leer(nombre):
    with open(os.path.join(CONFIG, nombre)) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def test_misma_casa_velocidades_y_topic():
    poli, ladron = leer('poli.yaml'), leer('ladron.yaml')
    for clave in ('casa', 'radio_casa', 'distancia_pillado', 'velocidad_poli',
                  'velocidad_ladron', 'topic_juego'):
        assert poli[clave] == ladron[clave], clave


def test_las_zonas_calientes_son_los_escondites():
    poli, ladron = leer('poli.yaml'), leer('ladron.yaml')
    puntos = poli['puntos_busqueda']
    zonas = [puntos[i:i + 2] for i in range(0, len(puntos), 3)]
    escondites = [ladron[f'escondite_{i}'][:2]
                  for i in range(1, ladron['numero_escondites'] + 1)]
    assert zonas == [pytest.approx(e) for e in escondites]

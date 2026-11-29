"""Comunicación entre el ladrón y el poli.

Se usa en los dos robots. Todos los mensajes van por un único topic compartido
(por defecto /pillapilla/juego, con ruta absoluta para que no le afecte el
namespace de cada robot).

Reglas del protocolo:
- Los mensajes importantes se reenvían cada `periodo_reenvio` segundos hasta
  recibir un "Recibido" con su id (`enviar_hasta_confirmar`).
- Cada mensaje recibido (salvo los "Recibido") se confirma SIEMPRE, también los
  duplicados: si nuestro "Recibido" se perdió, el otro robot seguirá reenviando
  y necesita otra confirmación.
- Los duplicados se confirman pero NO se procesan dos veces.
- Los mensajes propios que llegan por el topic se ignoran.

Los callbacks se ejecutan en el hilo del ejecutor de ROS, y la lógica del juego
en el hilo principal: por eso se usan threading.Event para esperar.
"""

import random
import threading
import time

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from pillapilla_interfaces.msg import MensajeJuego

NOMBRES = {
    MensajeJuego.ESCONDIDO: 'Escondido',
    MensajeJuego.RECIBIDO: 'Recibido',
    MensajeJuego.VISTO: 'Visto',
    MensajeJuego.POSICION: 'Posición',
    MensajeJuego.PILLADO: 'Pillado',
    MensajeJuego.CASA: 'Casa',
}


def nombre_tipo(tipo):
    return NOMBRES.get(tipo, f'Desconocido({tipo})')


class Comunicacion:
    """Envío y recepción de mensajes del juego con confirmación y sin duplicados."""

    def __init__(self, nodo, yo, topic='/pillapilla/juego', periodo_reenvio=0.5):
        self._nodo = nodo
        self._log = nodo.get_logger()
        self._yo = yo
        self._periodo = periodo_reenvio
        # Sesión aleatoria para distinguir reinicios del nodo.
        self._sesion = random.randint(1, 2**32 - 1)
        self._siguiente_id = 1

        self._lock = threading.Lock()
        self._pendientes = {}      # id propio -> Event que se activa con su "Recibido"
        self._procesados = set()   # (emisor, sesion, id) ya procesados
        self._eventos = {tipo: threading.Event() for tipo in NOMBRES}
        self._ultimo = {}          # tipo -> último mensaje procesado de ese tipo
        self._manejadores = {}     # tipo -> función(msg) llamada al procesar

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self._pub = nodo.create_publisher(MensajeJuego, topic, qos)
        self._sub = nodo.create_subscription(MensajeJuego, topic, self._al_recibir, qos)
        self._log.info(f'Comunicación lista en {topic} como "{yo}" (sesión {self._sesion})')

    # ------------------------------------------------------------------ envío

    def _crear(self, tipo, pose=None):
        msg = MensajeJuego()
        msg.tipo = tipo
        msg.emisor = self._yo
        msg.sesion = self._sesion
        with self._lock:
            msg.id = self._siguiente_id
            self._siguiente_id += 1
        if pose is not None:
            msg.pose = pose
        return msg

    def enviar(self, tipo, pose=None):
        """Envía un mensaje una sola vez, sin esperar confirmación."""
        msg = self._crear(tipo, pose)
        self._pub.publish(msg)
        return msg

    def enviar_hasta_confirmar(self, tipo, pose=None, timeout=None, abortar=None):
        """Reenvía el mensaje hasta recibir su "Recibido".

        timeout: segundos máximos esperando (None = sin límite).
        abortar: función sin argumentos; si devuelve True se deja de reenviar.
        Devuelve True si se confirmó, False si se agotó el tiempo o se abortó.
        """
        msg = self._crear(tipo, pose)
        confirmado = threading.Event()
        with self._lock:
            self._pendientes[msg.id] = confirmado

        nombre = nombre_tipo(tipo)
        inicio = time.monotonic()
        intentos = 0
        try:
            while rclpy.ok():
                self._pub.publish(msg)
                intentos += 1
                if intentos == 1:
                    self._log.info(f'Enviando "{nombre}" (id {msg.id}) hasta recibir "Recibido"...')
                elif intentos % 10 == 0:
                    self._log.warn(f'"{nombre}" sin confirmar tras {intentos} envíos')
                if confirmado.wait(self._periodo):
                    self._log.info(f'"{nombre}" confirmado tras {intentos} envío(s)')
                    return True
                if abortar is not None and abortar():
                    self._log.warn(f'Se deja de reenviar "{nombre}" (abortado)')
                    return False
                if timeout is not None and time.monotonic() - inicio > timeout:
                    self._log.error(f'"{nombre}" sin confirmar tras {timeout:.1f} s')
                    return False
            return False
        finally:
            with self._lock:
                self._pendientes.pop(msg.id, None)

    def _confirmar(self, msg):
        ack = self._crear(MensajeJuego.RECIBIDO)
        ack.sesion_confirmada = msg.sesion
        ack.id_confirmado = msg.id
        self._pub.publish(ack)

    # -------------------------------------------------------------- recepción

    def al_recibir(self, tipo, manejador):
        """Registra una función que se llama (una sola vez por mensaje) al llegar `tipo`.

        Se ejecuta en el hilo del ejecutor ANTES de despertar a quien esté en
        `esperar(tipo)`, así que sirve para decisiones que dependen del instante
        exacto de llegada (p. ej. el desempate entre "Casa" y "Pillado").
        """
        self._manejadores[tipo] = manejador

    def esperar(self, tipo, timeout=None):
        """Bloquea hasta haber recibido un mensaje de `tipo`. Devuelve el mensaje o None."""
        if self._eventos[tipo].wait(timeout):
            return self._ultimo.get(tipo)
        return None

    def ha_llegado(self, tipo):
        return self._eventos[tipo].is_set()

    def _al_recibir(self, msg):
        if msg.emisor == self._yo:
            return  # nuestro propio mensaje

        if msg.tipo == MensajeJuego.RECIBIDO:
            if msg.sesion_confirmada == self._sesion:
                with self._lock:
                    evento = self._pendientes.get(msg.id_confirmado)
                if evento is not None:
                    evento.set()
            return

        # Confirmar siempre, aunque sea un duplicado.
        self._confirmar(msg)

        clave = (msg.emisor, msg.sesion, msg.id)
        with self._lock:
            if clave in self._procesados:
                return  # duplicado: ya lo procesamos
            self._procesados.add(clave)

        self._log.info(f'Recibido "{nombre_tipo(msg.tipo)}" de {msg.emisor} (id {msg.id})')
        manejador = self._manejadores.get(msg.tipo)
        if manejador is not None:
            manejador(msg)
        self._ultimo[msg.tipo] = msg
        if msg.tipo in self._eventos:
            self._eventos[msg.tipo].set()

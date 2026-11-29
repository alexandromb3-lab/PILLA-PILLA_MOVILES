"""Nodo del ladrón (Robot 1) del juego pilla-pilla.

Flujo (ver CLAUDE.md):
 1. Cargar el mapa (lo hace Nav2 con map_server + AMCL) y esperar a que Nav2 esté activo.
 2. Mostrar la imagen del mapa con los escondites numerados y preguntar por
    terminal el número del escondite (o tomarlo del parámetro escondite_numero).
 3. Navegar hasta el escondite.
 4. Enviar "Escondido" hasta recibir "Recibido".
 5. Esperar "Visto" (que trae la posición del poli).
 6. Enviar UNA vez su posición (se reenvía el mismo mensaje hasta que lo confirman).
 7. Elegir la mejor ruta de escape predefinida y navegar a casa.
 8. Bucle hasta acabar:
    - "Pillado" -> (ya confirmado) girar antihorario: ha perdido.
    - Llega a casa -> enviar "Casa" hasta "Recibido", girar horario: ha ganado.

Desempate: gana "Casa". Si el "Pillado" llega cuando el ladrón ya está dentro de
la zona de casa, se ignora.

Hilos: el nodo `NodoLadron` (comunicación y suscripciones) se ejecuta en un hilo
aparte con su propio ejecutor. La lógica del juego y el BasicNavigator de Nav2
van en el hilo principal (BasicNavigator gira su propio nodo internamente).
"""

import math
import os
import subprocess
import sys
import threading

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from pillapilla_interfaces.msg import MensajeJuego
from pillapilla import rutas
from pillapilla.comunicacion import Comunicacion


# ---------------------------------------------------------------- utilidades

def crear_pose(x, y, yaw=0.0, frame='map'):
    """PoseStamped en el mapa. El stamp a cero significa 'la última transformada'."""
    pose = PoseStamped()
    pose.header.frame_id = frame
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def yaw_de(orientacion):
    """Ángulo yaw a partir de un cuaternio."""
    q = orientacion
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def poses_con_orientacion(puntos):
    """Convierte puntos (x, y) en poses orientadas hacia el punto siguiente."""
    poses = []
    for i, p in enumerate(puntos):
        if i + 1 < len(puntos):
            sig = puntos[i + 1]
            yaw = math.atan2(sig[1] - p[1], sig[0] - p[0])
        elif i > 0:
            ant = puntos[i - 1]
            yaw = math.atan2(p[1] - ant[1], p[0] - ant[0])
        else:
            yaw = 0.0
        poses.append(crear_pose(p[0], p[1], yaw))
    return poses


# ---------------------------------------------------------------- nodo ROS

class NodoLadron(Node):
    """Parámetros, comunicación con el poli y posición actual del ladrón."""

    def __init__(self):
        super().__init__('ladron')

        p = self.declare_parameter
        p('topic_juego', '/pillapilla/juego')
        p('periodo_reenvio', 0.5)
        p('fijar_pose_inicial', True)
        p('pose_inicial', [0.0, 0.0, 0.0])          # x, y, yaw
        p('imagen_escondites', '')                  # '' = config/escondites.png del paquete
        p('numero_escondites', 1)
        p('escondite_numero', 0)                    # 0 = preguntar por terminal
        p('casa', [0.0, 0.0])                       # x, y
        p('radio_casa', 0.5)
        p('rutas', ['ruta1'])
        p('velocidad_ladron', 0.3)
        p('velocidad_poli', 0.3)
        p('distancia_pillado', 1.0)
        p('factor_rodeo_poli', 1.3)
        p('tiempo_reaccion_poli', 1.0)
        p('paso_muestreo', 0.25)
        p('usar_planificador', True)
        p('max_reintentos_navegacion', 3)
        p('vueltas_final', 2.0)

        g = lambda nombre: self.get_parameter(nombre).value  # noqa: E731
        self.fijar_pose_inicial = g('fijar_pose_inicial')
        self.pose_inicial = list(g('pose_inicial'))
        self.imagen_escondites = g('imagen_escondites')
        self.escondite_numero = g('escondite_numero')
        self.casa = tuple(g('casa'))
        self.radio_casa = g('radio_casa')
        self.velocidad_ladron = g('velocidad_ladron')
        self.velocidad_poli = g('velocidad_poli')
        self.distancia_pillado = g('distancia_pillado')
        self.factor_rodeo_poli = g('factor_rodeo_poli')
        self.tiempo_reaccion_poli = g('tiempo_reaccion_poli')
        self.paso_muestreo = g('paso_muestreo')
        self.usar_planificador = g('usar_planificador')
        self.max_reintentos = g('max_reintentos_navegacion')
        self.vueltas_final = g('vueltas_final')

        # Rutas de escape: parámetro "rutas" con los nombres y, por cada nombre,
        # "ruta_<nombre>" con los waypoints aplanados [x1, y1, x2, y2, ...].
        # La casa se añade automáticamente al final de cada ruta.
        self.rutas = {}
        for nombre in g('rutas'):
            valores = list(self.declare_parameter(f'ruta_{nombre}', [0.0, 0.0]).value)
            if len(valores) % 2 != 0:
                raise ValueError(f'ruta_{nombre} debe tener un número par de valores (x, y)')
            self.rutas[nombre] = [(valores[i], valores[i + 1]) for i in range(0, len(valores), 2)]
        if not self.rutas:
            raise ValueError('Hay que definir al menos una ruta de escape')

        # Escondites numerados: "escondite_1", "escondite_2", ... con [x, y, yaw].
        # Los números coinciden con los pintados a mano en la imagen del mapa.
        self.escondites = {}
        for i in range(1, g('numero_escondites') + 1):
            valores = list(self.declare_parameter(f'escondite_{i}', [0.0, 0.0, 0.0]).value)
            if len(valores) != 3:
                raise ValueError(f'escondite_{i} debe ser [x, y, yaw]')
            self.escondites[i] = tuple(valores)
        if not self.escondites:
            raise ValueError('Hay que definir al menos un escondite')

        # Estado compartido entre hilos.
        self._lock = threading.Lock()
        self._pose = None                    # (x, y, yaw) según AMCL
        self.fase = 'inicio'                 # inicio, escondiendo, escondido, huida, fin
        self.pillado = threading.Event()

        qos_amcl = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._al_amcl, qos_amcl)

        self.com = Comunicacion(self, 'ladron', g('topic_juego'), g('periodo_reenvio'))
        self.com.al_recibir(MensajeJuego.PILLADO, self._al_pillado)

    # --- callbacks (hilo del ejecutor)

    def _al_amcl(self, msg):
        p = msg.pose.pose
        with self._lock:
            self._pose = (p.position.x, p.position.y, yaw_de(p.orientation))

    def _al_pillado(self, msg):
        # Desempate: se decide en el instante en que llega el mensaje.
        with self._lock:
            fase = self.fase
        if fase != 'huida':
            self.get_logger().warn(f'"Pillado" recibido en fase "{fase}": se ignora')
            return
        if self.en_casa():
            self.get_logger().warn('"Pillado" recibido estando ya en casa: se ignora (gana Casa)')
            return
        self.pillado.set()

    # --- consultas

    def pose_actual(self):
        with self._lock:
            return self._pose

    def en_casa(self):
        pose = self.pose_actual()
        return pose is not None and rutas.distancia(pose, self.casa) <= self.radio_casa

    def cambiar_fase(self, fase):
        with self._lock:
            self.fase = fase
        self.get_logger().info(f'--- Fase: {fase} ---')

    # --- elección del escondite

    def elegir_escondite(self):
        """Devuelve el número de escondite: del parámetro o preguntando por terminal."""
        total = len(self.escondites)
        if self.escondite_numero:
            if self.escondite_numero not in self.escondites:
                raise ValueError(f'escondite_numero={self.escondite_numero} no existe (1-{total})')
            return self.escondite_numero

        if not sys.stdin.isatty():
            raise RuntimeError(
                'No hay terminal para preguntar el escondite (ros2 launch no pasa el teclado). '
                'Usa "ros2 run pillapilla jugar_ladron" o pasa escondite:=N al launch.')

        self.mostrar_imagen()
        print('\nEscondites disponibles:')
        for num, (x, y, _) in self.escondites.items():
            print(f'  {num}: ({x:.2f}, {y:.2f})')
        while rclpy.ok():
            texto = input(f'¿En qué escondite me escondo? (1-{total}): ').strip()
            if texto.isdigit() and int(texto) in self.escondites:
                return int(texto)
            print(f'"{texto}" no es válido. Escribe un número del 1 al {total}.')
        raise KeyboardInterrupt

    def mostrar_imagen(self):
        """Abre la imagen del mapa con los escondites numerados en el visor del sistema."""
        ruta = self.imagen_escondites or os.path.join(
            get_package_share_directory('pillapilla'), 'config', 'escondites.png')
        if not os.path.isfile(ruta):
            self.get_logger().warn(f'No encuentro la imagen de escondites: {ruta}')
            return
        try:
            subprocess.Popen(['xdg-open', ruta],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as e:
            self.get_logger().warn(f'No he podido abrir la imagen ({e}). Ábrela a mano: {ruta}')


# ---------------------------------------------------------------- juego

class JuegoLadron:
    """Máquina de estados del ladrón. Se ejecuta en el hilo principal."""

    def __init__(self, nodo, navegador):
        self.nodo = nodo
        self.nav = navegador
        self.log = nodo.get_logger()

    def jugar(self):
        n = self.nodo
        n.cambiar_fase('inicio')

        # 2. Elegir escondite (se pregunta lo primero para no hacer esperar al usuario).
        numero = n.elegir_escondite()
        ex, ey, eyaw = n.escondites[numero]
        self.log.info(f'Escondite {numero}: ({ex:.2f}, {ey:.2f})')

        # 1. Mapa y localización (los carga Nav2). Esperar a que esté activo.
        if n.fijar_pose_inicial:
            x, y, yaw = n.pose_inicial
            self.log.info(f'Fijando pose inicial en ({x:.2f}, {y:.2f}, {yaw:.2f})')
            self.nav.setInitialPose(crear_pose(x, y, yaw))
        self.nav.waitUntilNav2Active()

        # 3. Ir al escondite.
        n.cambiar_fase('escondiendo')
        if not self.navegar([crear_pose(ex, ey, eyaw)], 'escondite'):
            self.log.error('No he podido llegar al escondite; me escondo donde estoy')

        # 4. Avisar de que está escondido.
        n.cambiar_fase('escondido')
        n.com.enviar_hasta_confirmar(MensajeJuego.ESCONDIDO)

        # 5. Esperar a que el poli lo vea.
        self.log.info('Escondido. Esperando a que el poli me vea...')
        visto = None
        while rclpy.ok() and visto is None:
            visto = n.com.esperar(MensajeJuego.VISTO, timeout=1.0)
        if visto is None:
            return
        pos_poli = None
        if visto.pose.header.frame_id:
            pos_poli = (visto.pose.pose.position.x, visto.pose.pose.position.y)
            self.log.info(f'Me han visto. Poli en ({pos_poli[0]:.2f}, {pos_poli[1]:.2f})')
        else:
            self.log.warn('Me han visto, pero "Visto" no trae la posición del poli')

        # 6. Enviar mi posición (una sola vez; se reenvía hasta que la confirman).
        pose = n.pose_actual()
        if pose is None:
            self.log.warn('Aún no tengo pose de AMCL; envío la del escondite')
            pose = (ex, ey, eyaw)
        n.com.enviar_hasta_confirmar(MensajeJuego.POSICION, crear_pose(*pose))

        # 7. Elegir ruta de escape y huir.
        nombre, waypoints = self.elegir_ruta(pos_poli)
        objetivos = poses_con_orientacion(waypoints + [n.casa])
        n.cambiar_fase('huida')
        self.huir(objetivos)

    # --- pasos del juego

    def elegir_ruta(self, pos_poli):
        n = self.nodo
        inicio = n.pose_actual()
        inicio_xy = (inicio[0], inicio[1]) if inicio else None

        caminos = {}
        for nombre, waypoints in n.rutas.items():
            caminos[nombre] = self.camino_estimado(inicio_xy, waypoints + [n.casa])

        nombre, margenes = rutas.elegir_ruta(
            caminos, pos_poli, n.casa, n.radio_casa,
            n.velocidad_ladron, n.velocidad_poli,
            distancia_pillado=n.distancia_pillado,
            factor_rodeo=n.factor_rodeo_poli,
            t_reaccion_poli=n.tiempo_reaccion_poli,
            paso=n.paso_muestreo,
        )

        for r, camino in caminos.items():
            margen = f'{margenes[r]:+.1f} s' if margenes else 'n/d'
            marca = '  <== ELEGIDA' if r == nombre else ''
            self.log.info(f'Ruta {r}: {rutas.longitud(camino):.1f} m, margen {margen}{marca}')
        if margenes is None:
            self.log.info('Sin posición del poli: elijo la ruta más corta')
        elif margenes[nombre] < 0:
            self.log.warn('Ninguna ruta es segura; elijo la de más margen')
        return nombre, n.rutas[nombre]

    def camino_estimado(self, inicio_xy, puntos):
        """Camino real del planificador de Nav2 o, si falla, la poligonal de waypoints."""
        if self.nodo.usar_planificador:
            # use_start=False: el planificador parte de la posición actual del robot,
            # así que la pose de inicio que se pasa no se usa.
            camino = self.nav.getPathThroughPoses(PoseStamped(), poses_con_orientacion(puntos))
            if camino is not None and camino.poses:
                return [(ps.pose.position.x, ps.pose.position.y) for ps in camino.poses]
            self.log.warn('El planificador no ha dado camino; uso líneas rectas')
        return ([inicio_xy] if inicio_xy else []) + list(puntos)

    def huir(self, objetivos):
        n = self.nodo
        casa_pose = objetivos[-1]
        reintentos = 0
        self.nav.goThroughPoses(objetivos)

        while rclpy.ok():
            # Primero Pillado: su validez ya se decidió al llegar el mensaje.
            if n.pillado.is_set():
                self.nav.cancelTask()
                self.perder()
                return
            if n.en_casa():
                self.nav.cancelTask()
                self.ganar()
                return
            # isTaskComplete espera hasta 0.1 s, así que el bucle no satura la CPU.
            if self.nav.isTaskComplete():
                resultado = self.nav.getResult()
                if resultado == TaskResult.SUCCEEDED:
                    # Nav2 da por alcanzada la casa: dentro de su tolerancia.
                    self.ganar()
                    return
                reintentos += 1
                if reintentos > n.max_reintentos:
                    self.log.error('No consigo llegar a casa; me quedo quieto')
                    while rclpy.ok() and not n.pillado.is_set() and not n.en_casa():
                        n.pillado.wait(0.5)
                    continue
                self.log.warn(f'Navegación fallida ({resultado}); voy directo a casa '
                              f'(intento {reintentos}/{n.max_reintentos})')
                self.nav.goToPose(casa_pose)

    def ganar(self):
        n = self.nodo
        n.cambiar_fase('fin')
        self.log.info('¡He llegado a casa! Aviso al poli.')
        n.com.enviar_hasta_confirmar(MensajeJuego.CASA)
        self.log.info('¡HE GANADO! Giro en sentido horario.')
        self.girar(-1.0)

    def perder(self):
        n = self.nodo
        n.cambiar_fase('fin')
        # El "Recibido" del "Pillado" ya lo envió la capa de comunicación.
        self.log.info('Me han pillado. HE PERDIDO. Giro en sentido antihorario.')
        self.girar(+1.0)

    def girar(self, sentido):
        """Gira `vueltas_final` vueltas. sentido=+1 antihorario, -1 horario."""
        angulo = sentido * 2.0 * math.pi * self.nodo.vueltas_final
        if not self.nav.spin(spin_dist=angulo, time_allowance=int(30 * self.nodo.vueltas_final) + 10):
            return
        while rclpy.ok() and not self.nav.isTaskComplete():
            pass

    def navegar(self, poses, descripcion):
        """Navega a una pose (o por varias) con reintentos. Devuelve True si llega."""
        for intento in range(1, self.nodo.max_reintentos + 1):
            if len(poses) == 1:
                aceptado = self.nav.goToPose(poses[0])
            else:
                aceptado = self.nav.goThroughPoses(poses)
            if aceptado is False:
                self.log.warn(f'Objetivo "{descripcion}" rechazado por Nav2')
                continue
            while rclpy.ok() and not self.nav.isTaskComplete():
                pass
            if self.nav.getResult() == TaskResult.SUCCEEDED:
                self.log.info(f'Llegado a {descripcion}')
                return True
            self.log.warn(f'Fallo navegando a {descripcion} (intento {intento})')
        return False


# ---------------------------------------------------------------- main

def main(args=None):
    rclpy.init(args=args)
    nodo = NodoLadron()

    ejecutor = MultiThreadedExecutor()
    ejecutor.add_node(nodo)
    hilo = threading.Thread(target=ejecutor.spin, daemon=True)
    hilo.start()

    navegador = BasicNavigator(node_name='ladron_navegador',
                               namespace=nodo.get_namespace())
    try:
        JuegoLadron(nodo, navegador).jugar()
        nodo.get_logger().info('Fin de la partida.')
    except KeyboardInterrupt:
        pass
    except (ValueError, RuntimeError) as e:
        nodo.get_logger().error(str(e))
    finally:
        ejecutor.shutdown()
        navegador.destroy_node()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

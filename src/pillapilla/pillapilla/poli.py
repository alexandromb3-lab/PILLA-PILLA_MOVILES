"""Nodo del poli (Robot 2) del juego pilla-pilla.

Flujo (ver CLAUDE.md):
 1. Cargar el mapa (Nav2 con map_server + AMCL) y esperar a que Nav2 esté activo.
 2. Girar sobre sí mismo hasta recibir "Escondido" (la capa de comunicación
    envía el "Recibido" sola). Durante el giro la detección está DESACTIVADA
    para no ver dónde se esconde el ladrón.
 3. Recorrer los puntos del mapa de calor buscando el verde con la cámara.
 4. Al detectarlo (confirmado en varios fotogramas): enviar "Visto" con SU pose
    hasta recibir "Recibido".
 5. Recibir la posición del ladrón ("Posición", una sola vez).
 6. Calcular el punto de corte y navegar hasta él mirando hacia donde vendrá el
    ladrón. Si no hay ningún punto alcanzable, plan B: entrada de casa.
 7. Vigilar (parado mirando al ladrón y luego girando) hasta el final:
    - Ladrón a menos de `distancia_pillado` -> "Pillado", gira horario (gana).
    - "Casa" -> gira antihorario (pierde).

Desempate: gana "Casa". Tras confirmar un "Pillado" se espera `espera_desempate`
segundos por si el ladrón ya estaba en casa y llega su "Casa".

Hilos: `NodoPoli` (comunicación, sensores y detección) se ejecuta en un hilo con
su propio ejecutor. La lógica del juego y el BasicNavigator de Nav2 van en el
hilo principal, igual que en el ladrón.
"""

import math
import threading
import time

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from pillapilla import distancia, intercepcion, rutas
from pillapilla.comunicacion import Comunicacion
from pillapilla.util import crear_pose, esperar_nav2, yaw_de
from pillapilla.vision import DetectorVerde, dibujar
from pillapilla_interfaces.msg import MensajeJuego


# ---------------------------------------------------------------- nodo ROS

class NodoPoli(Node):
    """Parámetros, comunicación, sensores y detección del verde."""

    def __init__(self):
        super().__init__('poli')

        p = self.declare_parameter
        # Comunicación y localización
        p('topic_juego', '/pillapilla/juego')
        p('periodo_reenvio', 0.5)
        p('fijar_pose_inicial', True)
        p('pose_inicial', [0.0, 0.0, 0.0])           # x, y, yaw
        # Mapa
        p('casa', [0.0, 0.0])
        p('radio_casa', 0.5)
        p('puntos_busqueda', [0.0, 0.0, 1.0])        # [x1, y1, peso1, x2, y2, peso2, ...]
        p('peso_distancia', 0.1)
        # Estimación del juego (palancas de equilibrado)
        p('velocidad_ladron', 0.3)
        p('velocidad_poli', 0.3)
        p('distancia_pillado', 1.0)
        p('factor_rodeo', 1.3)
        p('tiempo_reaccion', 1.0)
        p('margen_seguridad', 1.0)
        p('paso_muestreo', 0.25)
        p('holgura_entrada_casa', 0.3)
        # Comportamiento
        p('vueltas_busqueda', 1.0)                   # vueltas en cada punto del mapa de calor
        p('espera_vigilancia', 8.0)                  # s parado mirando al ladrón antes de girar
        p('espera_posicion', 5.0)                    # s esperando "Posición" antes de estimarla
        p('espera_desempate', 2.0)                   # s esperando un posible "Casa" tras "Pillado"
        p('max_reintentos_navegacion', 3)
        p('vueltas_final', 2.0)
        # Cámara y detección
        p('topic_imagen', 'oakd/rgb/preview/image_raw')
        p('topic_camera_info', 'oakd/rgb/preview/camera_info')
        p('topic_profundidad', 'oakd/rgb/preview/depth')
        p('imagen_fiable', False)                    # True = QoS reliable para la imagen
        p('topic_scan', 'scan')
        p('topic_debug', 'pillapilla/deteccion')
        p('fuente_distancia', 'lidar')               # lidar | profundidad
        p('fov_horizontal', 1.047)                   # rad, si no llega camera_info
        p('desfase_laser', 0.0)                      # rad: giro del LIDAR respecto a la cámara
        p('ventana_lidar', 0.07)                     # rad: semiancho de la ventana de haces
        p('escala_profundidad', 1.0)                 # 0.001 si la imagen es uint16 en mm
        p('hsv_bajo', [35, 80, 50])
        p('hsv_alto', [85, 255, 255])
        p('area_minima', 300.0)                      # px²
        p('alcance_vision', 3.0)                     # m. Más lejos no lo ve (0 = sin límite)
        p('alto_marcador', 0.5)                      # m. Alto real del marcador verde
        p('fotogramas_seguidos', 4)
        p('publicar_debug', True)

        g = lambda nombre: self.get_parameter(nombre).value  # noqa: E731
        self.fijar_pose_inicial = g('fijar_pose_inicial')
        self.pose_inicial = list(g('pose_inicial'))
        self.casa = tuple(g('casa'))
        self.radio_casa = g('radio_casa')
        self.peso_distancia = g('peso_distancia')
        self.velocidad_ladron = g('velocidad_ladron')
        self.velocidad_poli = g('velocidad_poli')
        self.distancia_pillado = g('distancia_pillado')
        self.factor_rodeo = g('factor_rodeo')
        self.tiempo_reaccion = g('tiempo_reaccion')
        self.margen_seguridad = g('margen_seguridad')
        self.paso_muestreo = g('paso_muestreo')
        self.holgura_entrada = g('holgura_entrada_casa')
        self.vueltas_busqueda = g('vueltas_busqueda')
        self.espera_vigilancia = g('espera_vigilancia')
        self.espera_posicion = g('espera_posicion')
        self.espera_desempate = g('espera_desempate')
        self.max_reintentos = g('max_reintentos_navegacion')
        self.vueltas_final = g('vueltas_final')
        self.fuente_distancia = g('fuente_distancia')
        self.fov_horizontal = g('fov_horizontal')
        self.desfase_laser = g('desfase_laser')
        self.ventana_lidar = g('ventana_lidar')
        self.escala_profundidad = g('escala_profundidad')
        self.publicar_debug = g('publicar_debug')
        self.alcance_vision = g('alcance_vision')
        self.alto_marcador = g('alto_marcador')

        if self.fuente_distancia not in ('lidar', 'profundidad'):
            raise ValueError('fuente_distancia debe ser "lidar" o "profundidad"')

        valores = list(g('puntos_busqueda'))
        if len(valores) % 3 != 0 or not valores:
            raise ValueError('puntos_busqueda debe ser [x, y, peso, x, y, peso, ...]')
        self.puntos_busqueda = [(valores[i], valores[i + 1], valores[i + 2])
                                for i in range(0, len(valores), 3)]

        # Estado compartido entre hilos.
        self._lock = threading.Lock()
        self._pose = None                 # (x, y, yaw) según AMCL
        self._scan = None
        self._profundidad = None
        self._info = None                 # (fx, cx)
        self._ancho_imagen = None
        self._deteccion = None            # última Deteccion
        self._t_deteccion = 0.0           # time.monotonic() de la última detección
        self._detectando = False
        self.fase = 'inicio'

        self.detector = DetectorVerde(g('hsv_bajo'), g('hsv_alto'), g('area_minima'),
                                      g('fotogramas_seguidos'))
        self.bridge = CvBridge()

        qos_amcl = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._al_amcl, qos_amcl)
        # En simulación, con best effort se pierden casi todas las imágenes. Reliable solo
        # funciona si quien publica también lo es (ros2 topic info -v <topic>).
        qos_imagen = (QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
                      if g('imagen_fiable') else qos_profile_sensor_data)
        self.create_subscription(Image, g('topic_imagen'), self._al_imagen, qos_imagen)
        self.create_subscription(CameraInfo, g('topic_camera_info'), self._al_info,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, g('topic_scan'), self._al_scan, qos_profile_sensor_data)
        if self.fuente_distancia == 'profundidad':
            self.create_subscription(Image, g('topic_profundidad'), self._al_profundidad,
                                     qos_profile_sensor_data)
        self._pub_debug = self.create_publisher(Image, g('topic_debug'), 1)

        self.com = Comunicacion(self, 'poli', g('topic_juego'), g('periodo_reenvio'))

    # --- callbacks (hilo del ejecutor)

    def _al_amcl(self, msg):
        p = msg.pose.pose
        with self._lock:
            self._pose = (p.position.x, p.position.y, yaw_de(p.orientation))

    def _al_info(self, msg):
        with self._lock:
            self._info = (msg.k[0], msg.k[2])

    def _al_scan(self, msg):
        with self._lock:
            self._scan = msg

    def _al_profundidad(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Imagen de profundidad ilegible: {e}', throttle_duration_sec=5.0)
            return
        with self._lock:
            self._profundidad = img

    def _al_imagen(self, msg):
        with self._lock:
            activa = self._detectando
        if not activa:
            return
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Imagen ilegible: {e}', throttle_duration_sec=5.0)
            return
        with self._lock:
            self._ancho_imagen = bgr.shape[1]
        # El alcance se mide por el alto con que se ve el marcador, no con el LIDAR: mientras
        # el robot gira, la imagen y el barrido no son del mismo instante.
        alto_minimo = 0.0
        if self.alcance_vision > 0.0:
            alto_minimo = distancia.alto_aparente(self._parametros_camara()[0],
                                                  self.alto_marcador, self.alcance_vision)
        deteccion = self.detector.procesar(bgr, alto_minimo)
        with self._lock:
            self._deteccion = deteccion
            if deteccion is not None:
                self._t_deteccion = time.monotonic()
        if self.publicar_debug and self._pub_debug.get_subscription_count() > 0:
            salida = self.bridge.cv2_to_imgmsg(dibujar(bgr, deteccion), encoding='bgr8')
            salida.header = msg.header
            self._pub_debug.publish(salida)

    # --- consultas

    def pose_actual(self):
        with self._lock:
            return self._pose

    def cambiar_fase(self, fase):
        with self._lock:
            self.fase = fase
        self.get_logger().info(f'--- Fase: {fase} ---')

    def activar_deteccion(self, activa):
        """Enciende o apaga la detección del verde. Al apagarla se olvida lo visto."""
        with self._lock:
            self._detectando = activa
            if not activa:
                self._deteccion = None
        if not activa:
            self.detector.reiniciar()

    def _parametros_camara(self):
        """(fx, cx) de camera_info o, si no ha llegado, aproximados con el campo de visión."""
        with self._lock:
            info, ancho = self._info, self._ancho_imagen
        if info is not None:
            return info
        if ancho is None:
            return None
        return ((ancho / 2.0) / math.tan(self.fov_horizontal / 2.0), ancho / 2.0)

    def medir_ladron(self, max_edad=0.6):
        """(ángulo, distancia, pose_poli) del ladrón si se ve ahora; si no, None.

        Solo vale si la detección está confirmada (varios fotogramas seguidos) y es
        reciente. `distancia` puede ser None si el sensor no tiene lectura.
        """
        with self._lock:
            det = self._deteccion
            edad = time.monotonic() - self._t_deteccion
            pose = self._pose
            scan = self._scan
            prof = self._profundidad
            ancho = self._ancho_imagen
        if det is None or not det.confirmada or edad > max_edad:
            return None
        cam = self._parametros_camara()
        if cam is None:
            return None
        angulo = distancia.angulo_desde_pixel(det.u, cam[0], cam[1])

        dist = None
        if self.fuente_distancia == 'lidar' and scan is not None:
            dist = distancia.distancia_lidar(
                scan.ranges, scan.angle_min, scan.angle_increment,
                angulo + self.desfase_laser, self.ventana_lidar,
                scan.range_min, scan.range_max)
        elif self.fuente_distancia == 'profundidad' and prof is not None and ancho:
            # La caja se da en coordenadas de la imagen de color; si la de profundidad
            # tiene otro tamaño, se reescala.
            k = prof.shape[1] / float(ancho)
            x, y, w, h = det.bbox
            bbox = (int(x * k), int(y * k), max(1, int(w * k)), max(1, int(h * k)))
            dist = distancia.distancia_profundidad(prof, bbox, self.escala_profundidad)
        return angulo, dist, pose


# ---------------------------------------------------------------- juego

class JuegoPoli:
    """Máquina de estados del poli. Se ejecuta en el hilo principal."""

    def __init__(self, nodo, navegador):
        self.nodo = nodo
        self.nav = navegador
        self.log = nodo.get_logger()
        self._final = None       # 'casa' | 'pillado': se recuerda aunque deje de verse

    def jugar(self):
        n = self.nodo
        n.cambiar_fase('inicio')

        # 1. Mapa y localización (los carga Nav2).
        pose_inicial = None
        if n.fijar_pose_inicial:
            x, y, yaw = n.pose_inicial
            self.log.info(f'Fijando pose inicial en ({x:.2f}, {y:.2f}, {yaw:.2f})')
            pose_inicial = crear_pose(x, y, yaw)
        esperar_nav2(self.nav, n, pose_inicial)

        # 2. Girar hasta que el ladrón esté escondido.
        self.esperar_escondido()
        if not rclpy.ok():
            return

        # 3. Buscarlo por el mapa de calor.
        visto, medicion = self.buscar()
        if not visto:
            return

        # 4-5. Avisar de que lo he visto y recibir su posición.
        pos_ladron = self.avisar_visto(medicion)
        if pos_ladron is None:
            return

        # 6-7. Cortarle el paso y vigilar.
        resultado = self.interceptar(pos_ladron)
        if resultado == 'pillado':
            self.ganar()
        elif resultado == 'casa':
            self.perder()

    # --- 2. esperar al ladrón

    def esperar_escondido(self):
        n = self.nodo
        n.cambiar_fase('esperando')
        n.activar_deteccion(False)
        self.log.info('Girando hasta que el ladrón avise de que está escondido...')
        while rclpy.ok() and not n.com.ha_llegado(MensajeJuego.ESCONDIDO):
            self.girar_vigilando(2.0 * math.pi,
                                 lambda: n.com.ha_llegado(MensajeJuego.ESCONDIDO))
        self.log.info('El ladrón está escondido. Empiezo a buscar.')

    # --- 3. búsqueda

    def buscar(self):
        """Recorre los puntos del mapa de calor.

        Devuelve (True, medicion) al ver al ladrón (medicion puede ser None si ya no
        se ve al parar) o (False, None) si se cierra ROS antes.
        """
        n = self.nodo
        n.cambiar_fase('buscando')
        n.activar_deteccion(True)

        def lo_veo():
            return n.medir_ladron() is not None

        ronda = 0
        while rclpy.ok():
            ronda += 1
            pose = n.pose_actual() or (n.pose_inicial[0], n.pose_inicial[1], 0.0)
            orden = intercepcion.ordenar_busqueda(n.puntos_busqueda, pose, n.peso_distancia)
            self.log.info(f'Ronda de búsqueda {ronda}: {len(orden)} zonas calientes')
            for (x, y) in orden:
                if lo_veo():
                    return True, self.fijar_visto()
                self.log.info(f'Voy a la zona caliente ({x:.2f}, {y:.2f})')
                pose = n.pose_actual() or pose
                destino = crear_pose(x, y, intercepcion.orientacion_hacia(pose[:2], (x, y)))
                estado = self.navegar(destino, 'zona caliente', cortar_si=lo_veo)
                if estado == 'cortado':
                    return True, self.fijar_visto()
                # Miro a mi alrededor desde este punto.
                if self.girar_vigilando(2.0 * math.pi * n.vueltas_busqueda, lo_veo) == 'cortado':
                    return True, self.fijar_visto()
        return False, None

    def fijar_visto(self):
        """Para el robot y devuelve una medición estable del ladrón."""
        self.nav.cancelTask()
        medicion = self.nodo.medir_ladron()
        self.log.info('¡Detectado el marcador verde!')
        return medicion

    # --- 4-5. visto y posición

    def avisar_visto(self, medicion):
        n = self.nodo
        n.cambiar_fase('visto')
        pose = n.pose_actual()
        if pose is None:
            self.log.warn('Aún no tengo pose de AMCL; no puedo decir dónde estoy')
            mensaje_pose = None
        else:
            mensaje_pose = crear_pose(*pose)
            self.log.info(f'Aviso "Visto" desde ({pose[0]:.2f}, {pose[1]:.2f})')
        if not n.com.enviar_hasta_confirmar(MensajeJuego.VISTO, mensaje_pose,
                                            abortar=lambda: n.com.ha_llegado(MensajeJuego.CASA)):
            self.log.warn('No se confirmó "Visto"')

        posicion = n.com.esperar(MensajeJuego.POSICION, timeout=n.espera_posicion)
        if posicion is not None and posicion.pose.header.frame_id:
            p = posicion.pose.pose.position
            self.log.info(f'Posición del ladrón recibida: ({p.x:.2f}, {p.y:.2f})')
            return (p.x, p.y)

        # Sin "Posición": se estima con lo que vio la cámara.
        angulo, dist, pose_deteccion = medicion if medicion else (None, None, None)
        if dist is not None and pose_deteccion is not None:
            estimada = distancia.posicion_ladron(pose_deteccion, angulo, dist)
            self.log.warn(f'No llega "Posición"; la estimo con la cámara: '
                          f'({estimada[0]:.2f}, {estimada[1]:.2f})')
            return estimada
        self.log.warn('No llega "Posición" ni puedo estimarla; asumo que está en casa')
        return n.casa

    # --- 6-7. intercepción y vigilancia

    def interceptar(self, pos_ladron):
        n = self.nodo
        n.cambiar_fase('interceptando')
        corte = self.planificar_corte(pos_ladron)
        if corte is None:
            x, y, yaw = intercepcion.entrada_casa(n.casa, pos_ladron, n.radio_casa,
                                                  n.holgura_entrada)
            self.log.warn(f'Ningún punto de corte alcanzable: voy a la entrada de casa '
                          f'({x:.2f}, {y:.2f})')
        else:
            x, y, yaw, margen = corte
            self.log.info(f'Punto de corte ({x:.2f}, {y:.2f}), margen {margen:+.1f} s')

        estado = self.navegar(crear_pose(x, y, yaw), 'punto de corte',
                              cortar_si=self.comprobar_final)
        if estado == 'cortado':
            return self._final

        # Vigilar: parado mirando hacia donde vendrá el ladrón, y luego girando.
        n.cambiar_fase('vigilando')
        final = self.esperar_quieto(n.espera_vigilancia)
        while final is None and rclpy.ok():
            self.girar_vigilando(2.0 * math.pi, self.comprobar_final)
            final = self.comprobar_final()
        return final

    def planificar_corte(self, pos_ladron):
        """Punto de corte (x, y, yaw, margen) o None. Ajusta el rodeo con el planificador."""
        n = self.nodo
        camino = self.camino_ladron(pos_ladron)
        pose = n.pose_actual()
        if pose is None:
            return None
        pos_poli = (pose[0], pose[1])
        factor = n.factor_rodeo
        corte = None
        for _ in range(2):
            d_poli = intercepcion.distancia_poli_recta(pos_poli, factor)
            corte = intercepcion.punto_de_corte(
                camino, d_poli, n.casa, n.radio_casa, n.velocidad_ladron,
                n.velocidad_poli, n.tiempo_reaccion, n.margen_seguridad, n.paso_muestreo)
            if corte is None:
                break
            # Con la longitud real del camino del poli se corrige el factor de rodeo.
            real = self.longitud_camino(pos_poli, (corte[0], corte[1]))
            recta = rutas.distancia(pos_poli, corte[:2])
            if real is None or recta < 0.5:
                break
            nuevo = max(1.0, real / recta)
            if abs(nuevo - factor) < 0.05:
                break
            factor = nuevo
        return corte

    def camino_ladron(self, pos_ladron):
        """Camino previsto del ladrón hasta casa (planificador de Nav2) o recta."""
        n = self.nodo
        # Se pide al revés (de casa al ladrón) y se le da la vuelta: el LIDAR ve al ladrón como
        # un obstáculo y Nav2 no planifica DESDE un obstáculo, pero sí hasta cerca de uno.
        ruta = self.nav.getPath(crear_pose(*n.casa), crear_pose(*pos_ladron), use_start=True)
        if ruta is not None and ruta.poses:
            return [(ps.pose.position.x, ps.pose.position.y) for ps in reversed(ruta.poses)]
        self.log.warn('El planificador no da camino del ladrón; uso línea recta')
        return [tuple(pos_ladron), tuple(n.casa)]

    def longitud_camino(self, origen, destino):
        """Longitud del camino real del poli entre dos puntos o None si no hay camino."""
        ruta = self.nav.getPath(crear_pose(*origen), crear_pose(*destino), use_start=True)
        if ruta is None or not ruta.poses:
            return None
        return rutas.longitud([(ps.pose.position.x, ps.pose.position.y) for ps in ruta.poses])

    def comprobar_final(self):
        """'casa' | 'pillado' | None. 'Casa' tiene prioridad (desempate).

        El resultado se recuerda: si ya se decidió 'pillado' no se pierde porque el
        ladrón deje de verse un instante después.
        """
        n = self.nodo
        if n.com.ha_llegado(MensajeJuego.CASA):
            self._final = 'casa'
            return 'casa'
        if self._final is not None:
            return self._final
        m = n.medir_ladron()
        if m is not None and m[1] is not None and m[1] < n.distancia_pillado:
            self.log.info(f'Ladrón a {m[1]:.2f} m (ángulo {math.degrees(m[0]):+.0f}°)')
            self._final = 'pillado'
        return self._final

    # --- final

    def ganar(self):
        n = self.nodo
        n.cambiar_fase('fin')
        self.nav.cancelTask()
        self.log.info('Lo tengo a menos de 1 m: aviso "Pillado".')
        n.com.enviar_hasta_confirmar(MensajeJuego.PILLADO,
                                     abortar=lambda: n.com.ha_llegado(MensajeJuego.CASA))
        # Si el ladrón ya estaba en casa ignora el "Pillado" y manda "Casa".
        if n.com.esperar(MensajeJuego.CASA, timeout=n.espera_desempate) is not None:
            self.log.warn('El ladrón ya estaba en casa: gana "Casa".')
            self.perder()
            return
        self.log.info('¡HE GANADO! Giro en sentido horario.')
        self.girar(-1.0)

    def perder(self):
        n = self.nodo
        n.cambiar_fase('fin')
        self.nav.cancelTask()
        # El "Recibido" del "Casa" ya lo envió la capa de comunicación.
        self.log.info('El ladrón ha llegado a casa. HE PERDIDO. Giro en sentido antihorario.')
        self.girar(+1.0)

    def girar(self, sentido):
        """Gira `vueltas_final` vueltas. sentido=+1 antihorario, -1 horario."""
        angulo = sentido * 2.0 * math.pi * self.nodo.vueltas_final
        self.girar_vigilando(angulo, None)

    # --- navegación

    def navegar(self, pose, descripcion, cortar_si=None):
        """Navega a `pose` con reintentos.

        Devuelve 'llegado', 'cortado' (cortar_si devolvió algo verdadero; se cancela
        la navegación) o 'fallo'.
        """
        for intento in range(1, self.nodo.max_reintentos + 1):
            if self.nav.goToPose(pose) is False:
                self.log.warn(f'Objetivo "{descripcion}" rechazado por Nav2')
                continue
            while rclpy.ok() and not self.nav.isTaskComplete():
                if cortar_si is not None and cortar_si():
                    self.nav.cancelTask()
                    return 'cortado'
            if self.nav.getResult() == TaskResult.SUCCEEDED:
                self.log.info(f'Llegado a {descripcion}')
                return 'llegado'
            self.log.warn(f'Fallo navegando a {descripcion} (intento {intento})')
        return 'fallo'

    def girar_vigilando(self, angulo, cortar_si):
        """Gira `angulo` rad (positivo = antihorario) mirando `cortar_si` mientras gira.

        Devuelve 'cortado' si cortar_si lo interrumpió o 'completo' si terminó el giro.
        """
        tiempo = int(abs(angulo) * 8.0 + 10)     # margen holgado: Nav2 gira lento
        if not self.nav.spin(spin_dist=angulo, time_allowance=tiempo):
            return 'completo'
        while rclpy.ok() and not self.nav.isTaskComplete():
            if cortar_si is not None and cortar_si():
                self.nav.cancelTask()
                return 'cortado'
        return 'completo'

    def esperar_quieto(self, segundos):
        """Espera parado hasta `segundos` o hasta que haya 'casa'/'pillado'."""
        fin = time.monotonic() + segundos
        while rclpy.ok() and time.monotonic() < fin:
            final = self.comprobar_final()
            if final is not None:
                return final
            time.sleep(0.05)
        return None


# ---------------------------------------------------------------- main

def main(args=None):
    rclpy.init(args=args)
    nodo = NodoPoli()

    ejecutor = MultiThreadedExecutor()
    ejecutor.add_node(nodo)
    hilo = threading.Thread(target=ejecutor.spin, daemon=True)
    hilo.start()

    navegador = BasicNavigator(node_name='poli_navegador',
                               namespace=nodo.get_namespace())
    try:
        JuegoPoli(nodo, navegador).jugar()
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

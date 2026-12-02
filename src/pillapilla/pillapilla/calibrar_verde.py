"""Herramienta para calibrar el rango HSV del verde del ladrón.

Muestra la imagen de la cámara junto a la máscara, con barras para ajustar los
límites en directo. Al pulsar 'p' (o al salir) imprime las líneas listas para
pegar en config/poli.yaml.

Uso:
  ros2 run pillapilla calibrar_verde                       # simulación, en el namespace /poli
  ros2 run pillapilla calibrar_verde --ros-args -p topic:=/camera/rgb/image_raw   # TB2 real

Teclas: p = imprimir valores, q / Esc = salir.
Hace falta un entorno gráfico (OpenCV abre ventanas).
"""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from pillapilla.vision import HSV_ALTO_DEFECTO, HSV_BAJO_DEFECTO, mascara_verde, mayor_mancha

VENTANA = 'calibrar_verde'


class Calibrador(Node):
    def __init__(self):
        super().__init__('calibrar_verde')
        self.declare_parameter('topic', '/poli/oakd/rgb/preview/image_raw')
        self.declare_parameter('area_minima', 300.0)
        self.area_minima = self.get_parameter('area_minima').value
        self.bridge = CvBridge()
        self.ultimo = None
        self.create_subscription(Image, self.get_parameter('topic').value,
                                 self._al_imagen, qos_profile_sensor_data)

        cv2.namedWindow(VENTANA, cv2.WINDOW_NORMAL)
        for nombre, valor, maximo in (
                ('H bajo', HSV_BAJO_DEFECTO[0], 179), ('H alto', HSV_ALTO_DEFECTO[0], 179),
                ('S bajo', HSV_BAJO_DEFECTO[1], 255), ('S alto', HSV_ALTO_DEFECTO[1], 255),
                ('V bajo', HSV_BAJO_DEFECTO[2], 255), ('V alto', HSV_ALTO_DEFECTO[2], 255)):
            cv2.createTrackbar(nombre, VENTANA, valor, maximo, lambda _: None)

    def _al_imagen(self, msg):
        try:
            self.ultimo = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Imagen ilegible: {e}', throttle_duration_sec=5.0)

    def limites(self):
        t = lambda n: cv2.getTrackbarPos(n, VENTANA)  # noqa: E731
        return ((t('H bajo'), t('S bajo'), t('V bajo')),
                (t('H alto'), t('S alto'), t('V alto')))

    def imprimir(self):
        bajo, alto = self.limites()
        print('\n# Pega esto en config/poli.yaml (o poli_real.yaml):')
        print(f'    hsv_bajo: {list(bajo)}')
        print(f'    hsv_alto: {list(alto)}\n')

    def paso(self):
        """Dibuja un fotograma. Devuelve False cuando hay que salir."""
        if self.ultimo is not None:
            bajo, alto = self.limites()
            mascara = mascara_verde(self.ultimo, bajo, alto)
            det = mayor_mancha(mascara, self.area_minima)
            vista = self.ultimo.copy()
            if det is not None:
                x, y, w, h = det.bbox
                cv2.rectangle(vista, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.putText(vista, f'area {det.area:.0f}', (x, max(15, y - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            mascara_bgr = cv2.cvtColor(mascara, cv2.COLOR_GRAY2BGR)
            cv2.imshow(VENTANA, np.hstack([vista, mascara_bgr]))
        tecla = cv2.waitKey(30) & 0xFF
        if tecla == ord('p'):
            self.imprimir()
        return tecla not in (ord('q'), 27)


def main(args=None):
    rclpy.init(args=args)
    nodo = Calibrador()
    try:
        while rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.01)
            if not nodo.paso():
                break
    except KeyboardInterrupt:
        pass
    finally:
        nodo.imprimir()
        cv2.destroyAllWindows()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

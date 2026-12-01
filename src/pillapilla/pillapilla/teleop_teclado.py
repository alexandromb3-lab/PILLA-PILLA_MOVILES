"""Teleoperación por teclado del TurtleBot 2 (base Kobuki) para hacer el mapa.

Publica geometry_msgs/Twist en "cmd_vel" con velocidades suaves (rampa de
aceleración), que es lo que conviene para que SLAM haga un buen mapa: si el
robot da tirones o gira deprisa, el mapa sale torcido o duplicado.

Uso (tiene que ser con ros2 run, ros2 launch no pasa el teclado al nodo):
  ros2 run pillapilla teleop_teclado
  ros2 run pillapilla teleop_teclado --ros-args -p velocidad_lineal:=0.15
  ros2 run pillapilla teleop_teclado --ros-args -r cmd_vel:=/commands/velocity

Teclas:
        q    w    e
        a    s    d
        z    x    c

  w / x : avanzar / retroceder        a / d : girar izquierda / derecha
  q / e : avanzar girando             z / c : retroceder girando
  s o espacio : parar                 + / - : subir / bajar velocidad un 10 %
  Ctrl+C : parar y salir
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

AYUDA = """
---------------------------------------------------------
 Teleoperación del TurtleBot 2 (para hacer el mapa)
---------------------------------------------------------
        q    w    e
        a    s    d
        z    x    c

  w / x : avanzar / retroceder      a / d : girar izq. / dcha.
  q / e : avanzar girando           z / c : retroceder girando
  s o espacio : PARAR               + / - : velocidad +-10 %
  Ctrl+C : parar y salir

 Consejo para el mapa: ve despacio, gira despacio y vuelve
 a pasar por zonas ya vistas para que SLAM cierre bucles.
---------------------------------------------------------
"""

# tecla -> (sentido lineal, sentido angular)
MOVIMIENTOS = {
    'w': (1, 0), 'x': (-1, 0),
    'a': (0, 1), 'd': (0, -1),
    'q': (1, 1), 'e': (1, -1),
    'z': (-1, -1), 'c': (-1, 1),  # al retroceder se invierte el giro, como un coche
    's': (0, 0), ' ': (0, 0),
}


def acercar(actual, objetivo, paso):
    """Mueve "actual" hacia "objetivo" como mucho "paso" (rampa de aceleración)."""
    if actual < objetivo:
        return min(actual + paso, objetivo)
    return max(actual - paso, objetivo)


class TeleopTeclado(Node):

    def __init__(self):
        super().__init__('teleop_teclado')

        # Velocidades pensadas para mapear (el Kobuki llega a 0.7 m/s, pero
        # para SLAM es mejor ir despacio).
        self.declare_parameter('velocidad_lineal', 0.20)     # m/s
        self.declare_parameter('velocidad_angular', 0.60)    # rad/s
        self.declare_parameter('maxima_lineal', 0.50)        # tope al pulsar "+"
        self.declare_parameter('maxima_angular', 1.50)
        self.declare_parameter('aceleracion_lineal', 0.40)   # m/s^2
        self.declare_parameter('aceleracion_angular', 1.50)  # rad/s^2
        self.declare_parameter('frecuencia', 20.0)           # Hz

        self.v = self.get_parameter('velocidad_lineal').value
        self.w = self.get_parameter('velocidad_angular').value
        self.v_max = self.get_parameter('maxima_lineal').value
        self.w_max = self.get_parameter('maxima_angular').value
        frecuencia = self.get_parameter('frecuencia').value
        self.dt = 1.0 / frecuencia
        self.paso_v = self.get_parameter('aceleracion_lineal').value * self.dt
        self.paso_w = self.get_parameter('aceleracion_angular').value * self.dt

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.sentido = (0, 0)       # lo que pide el teclado
        self.v_actual = 0.0         # lo que se está mandando (con rampa)
        self.w_actual = 0.0

        self.create_timer(self.dt, self.publicar)

    # --- teclado -----------------------------------------------------------

    def procesar_tecla(self, tecla):
        if tecla in MOVIMIENTOS:
            self.sentido = MOVIMIENTOS[tecla]
        elif tecla == '+':
            self.v = min(self.v * 1.1, self.v_max)
            self.w = min(self.w * 1.1, self.w_max)
            self.mostrar_velocidades()
        elif tecla == '-':
            self.v *= 0.9
            self.w *= 0.9
            self.mostrar_velocidades()

    def mostrar_velocidades(self):
        print(f'\rVelocidad: lineal {self.v:.2f} m/s, angular {self.w:.2f} rad/s   ')

    # --- publicación -------------------------------------------------------

    def publicar(self):
        v_obj = self.sentido[0] * self.v
        w_obj = self.sentido[1] * self.w
        self.v_actual = acercar(self.v_actual, v_obj, self.paso_v)
        self.w_actual = acercar(self.w_actual, w_obj, self.paso_w)

        msg = Twist()
        msg.linear.x = self.v_actual
        msg.angular.z = self.w_actual
        self.pub.publish(msg)

    def parar(self):
        """Manda velocidad cero varias veces (por si se pierde algún mensaje)."""
        for _ in range(5):
            self.pub.publish(Twist())


def leer_tecla(timeout):
    """Devuelve la tecla pulsada o None si no se pulsa nada en "timeout" s."""
    listo, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.read(1) if listo else None


def main():
    if not sys.stdin.isatty():
        print('Este nodo necesita una terminal: lánzalo con "ros2 run", no con "ros2 launch".')
        return

    # Sin el manejador de señales de ROS: así Ctrl+C no cierra el contexto antes
    # de que podamos mandar la orden de parar al robot.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = TeleopTeclado()
    ajustes_terminal = termios.tcgetattr(sys.stdin)

    print(AYUDA)
    nodo.mostrar_velocidades()

    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            tecla = leer_tecla(0.05)
            if tecla == '\x03':  # Ctrl+C en modo cbreak puede llegar como carácter
                break
            if tecla is not None:
                nodo.procesar_tecla(tecla.lower())
            rclpy.spin_once(nodo, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.parar()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, ajustes_terminal)
        print('\nRobot parado. Saliendo.')
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

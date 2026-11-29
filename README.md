# PILLA-PILLA_MOVILES

Juego del escondite y pilla-pilla con dos TurtleBot 4 (ladrón y poli), con ROS 2 Jazzy y Nav2.
Proyecto de la asignatura de Robótica Móvil.

La idea completa del juego está en [CLAUDE.md](CLAUDE.md).

## Contenido

| Paquete | Qué hay |
|---|---|
| [`src/pillapilla_interfaces`](src/pillapilla_interfaces) | Mensaje del juego `MensajeJuego` (Escondido, Recibido, Visto, Posición, Pillado, Casa) |
| [`src/pillapilla`](src/pillapilla) | Comunicación entre robots, robot ladrón y elección de ruta de escape |

Estado: el ladrón está hecho; el poli está pendiente.

## Uso rápido

Este repositorio es un workspace de ROS 2:

```bash
git clone https://github.com/<usuario>/PILLA-PILLA_MOVILES.git ~/pillapilla_ws
cd ~/pillapilla_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 run pillapilla jugar_ladron
```

Si tenéis un entorno de conda activo, desactivadlo antes de compilar (`conda deactivate`).

Instrucciones detalladas (simulación, parámetros, escondites): [src/pillapilla/README.md](src/pillapilla/README.md).

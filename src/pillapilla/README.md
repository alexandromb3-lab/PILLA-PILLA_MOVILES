# pillapilla: ladrón (Robot 1)

Código del robot que se esconde. ROS 2 Jazzy + Nav2. Robots reales: TurtleBot 2 (base Kobuki).

## Estructura

```
pillapilla_ws/src/
├── pillapilla_interfaces/       Mensaje del juego (MensajeJuego.msg)
└── pillapilla/
    ├── pillapilla/
    │   ├── ladron.py            Nodo y máquina de estados del ladrón
    │   ├── comunicacion.py      Protocolo con confirmación y sin duplicados (lo usará también el poli)
    │   └── rutas.py             Elección de la ruta de escape (Python puro, con tests)
    ├── config/ladron.yaml       Escondites, casa, rutas y palancas de equilibrado
    ├── config/escondites.png    Imagen del mapa con los escondites numerados (la ponéis vosotros)
    ├── scripts/jugar_ladron     Arranca el ladrón preguntando el escondite por terminal
    ├── launch/ladron.launch.py  Arranca el ladrón con el escondite como argumento (sin teclado)
    └── test/test_rutas.py
```

## Compilar

> **Ojo con conda:** si tienes un entorno de conda activo, la compilación falla con
> `No module named 'em'`. Desactívalo antes (`conda deactivate`, las veces que haga
> falta hasta que no quede ninguno) o abre una terminal sin conda.

```bash
cd ~/pillapilla_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select pillapilla && colcon test-result --verbose
```

## Probar en simulación (un solo robot, en el namespace `ladron`)

Cada comando en una terminal distinta, con los dos `source` hechos:

```bash
# 1. Gazebo con el TurtleBot 4
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py namespace:=ladron world:=warehouse

# 2. Localización con el mapa conocido (AMCL + map_server)
ros2 launch turtlebot4_navigation localization.launch.py namespace:=ladron use_sim_time:=true \
    map:=/opt/ros/jazzy/share/turtlebot4_navigation/maps/warehouse.yaml

# 3. Nav2
ros2 launch turtlebot4_navigation nav2.launch.py namespace:=ladron use_sim_time:=true

# 4. RViz (opcional, para ver el robot y elegir puntos)
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=ladron

# 5. El ladrón: abre la imagen de escondites y pregunta el número
ros2 run pillapilla jugar_ladron
```

## Escondites numerados

Al arrancar con `jugar_ladron` se abre la imagen del mapa con los escondites
numerados y se pregunta por terminal:

```
Escondites disponibles:
  1: (2.00, 2.00)
  2: (3.00, -1.50)
  3: (-1.00, 2.50)
¿En qué escondite me escondo? (1-3): 2
```

Para preparar los escondites:

1. Haced la imagen del mapa con los números pintados y guardadla como
   `config/escondites.png` (o poned otra ruta en `imagen_escondites`).
2. En `config/ladron.yaml`, poned `numero_escondites` y un `escondite_N: [x, y, yaw]`
   por cada número de la imagen. Para sacar las coordenadas, usad "Publish Point" en
   RViz y mirad `ros2 topic echo /ladron/clicked_point`.
3. Volved a compilar (`colcon build --symlink-install`) si añadís la imagen nueva.

Sin teclado (por ejemplo, para lanzar muchas partidas seguidas en simulación) se usa
el launch con el número como argumento. `ros2 launch` no pasa el teclado al nodo, por
eso para jugar se usa `ros2 run`:

```bash
ros2 launch pillapilla ladron.launch.py escondite:=3
```

Todas las coordenadas de `config/ladron.yaml` son **de ejemplo**: ajustadlas al mapa.

### Simular al poli a mano (mientras no esté su código)

```bash
# "Visto" con la posición del poli (el ladrón confirma con "Recibido")
ros2 topic pub --once /pillapilla/juego pillapilla_interfaces/msg/MensajeJuego \
  "{tipo: 3, emisor: poli, sesion: 1, id: 1, pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 3.0}}}}"

# "Pillado"
ros2 topic pub --once /pillapilla/juego pillapilla_interfaces/msg/MensajeJuego \
  "{tipo: 5, emisor: poli, sesion: 1, id: 2}"

# Ver todo lo que pasa por el topic del juego
ros2 topic echo /pillapilla/juego
```

## Robot real

```bash
ros2 run pillapilla jugar_ladron real
```

## Parámetros principales (`config/ladron.yaml`)

| Parámetro | Para qué sirve |
|---|---|
| `numero_escondites`, `escondite_N` | Escondites numerados como en la imagen (`[x, y, yaw]`) |
| `imagen_escondites` | Imagen que se abre al arrancar (por defecto `config/escondites.png`) |
| `escondite_numero` | 0 = preguntar por terminal; N = usar el escondite N sin preguntar |
| `casa`, `radio_casa` | Zona de casa. Dentro ya no te pueden pillar |
| `rutas`, `ruta_<nombre>` | Rutas de escape (waypoints `[x1, y1, x2, y2, ...]`; la casa se añade sola) |
| `velocidad_ladron`, `velocidad_poli` | Para estimar tiempos. Deben coincidir con las velocidades máx. de Nav2 |
| `factor_rodeo_poli`, `tiempo_reaccion_poli` | Cómo de "listo" suponemos al poli al elegir ruta |

La velocidad real del robot la limita Nav2 (`max_vel_x` del controlador), no este nodo.

## Hacer el mapa en modo multi-máquina (guía del laboratorio, RECOMENDADO)

El hardware se arranca en el robot por ssh; SLAM, RViz y el teclado van en el PC.
Comandos para copiar: `COMANDOS_TURTLEBOT.txt`, en la raíz del repo.
No hay que compilar ningún driver. PC en la wifi `labrobot5-1` o `labrobot5-2`.

```bash
# ROBOT: cada comando en una sesión ssh distinta (ssh turtlebot@IP_DEL_ROBOT)
ros2 launch kobuki kobuki.launch.py
ros2 launch urg_node2 urg_node2.launch.py scan_topic_name:=scan_filtered
ros2 run tf2_ros static_transform_publisher 0 0 0 1 0 0 0 base_link laser

# PC: en todas las terminales, N = número del robot
export ROS_DOMAIN_ID=N
source ~/pillapilla_ws/install/setup.bash

ros2 topic list                          # deben verse los topics del robot
ros2 topic hz /scan_filtered             # deben llegar datos
ros2 run tf2_ros tf2_echo odom laser     # la cadena de TF debe estar completa
ros2 topic list -t | grep -iE "vel|Twist"  # topic de velocidad de la base

ros2 launch pillapilla mapeo_pc.launch.py
ros2 run pillapilla teleop_teclado --ros-args -r cmd_vel:=TOPIC_DE_VELOCIDAD
ros2 run pillapilla guardar_mapa escenario
```

- **No uséis `mapeo_tb2.launch.py` en este modo**: duplicaría drivers y TF.
- PC y robot deben tener la hora sincronizada (comparad `date`), o fallarán las TF.
- Para ver el láser en RViz: Add > By topic > `/scan_filtered` (si no sale, Reliability = Best Effort).
- Navegación, en el robot: `ros2 launch kobuki-mod navigation-mod.launch.py map:=MAPA.yaml rviz:=false`
  (antes hay que copiar allí el `.yaml` y el `.pgm` con `scp`).

## Alternativa: todo desde nuestro launch (si el robot no tuviera los drivers)

Se conduce el robot con el teclado por todo el escenario mientras `slam_toolbox`
construye el mapa, y al final se guarda en `mapas/`.

### Qué se lanza y dónde

| Dónde | Qué | Comando |
|---|---|---|
| Portátil del robot | Base Kobuki + LIDAR + TF + SLAM | `ros2 launch pillapilla mapeo_tb2.launch.py` |
| Portátil del robot (por `ssh`) o PC | Teleoperación por teclado | `ros2 run pillapilla teleop_teclado` |
| PC de sobremesa | RViz para ver el mapa | `rviz2 -d $(ros2 pkg prefix slam_toolbox)/share/slam_toolbox/config/slam_toolbox_default.rviz` |
| Donde esté SLAM | Guardar el mapa | `ros2 run pillapilla guardar_mapa escenario` |

Todos los ordenadores en la misma red y con el mismo `ROS_DOMAIN_ID`. Para que el
teleop no sufra cortes de wifi, mejor lanzarlo en el portátil del robot por `ssh`.

### Instalación (una vez, en el portátil del robot)

En Jazzy el driver de la base Kobuki (`kobuki_node`) **no** viene como paquete, hay
que compilarlo. Si el portátil del laboratorio ya lo tiene, saltad este paso
(comprobad con `ros2 pkg executables kobuki_node`).

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
    ros-jazzy-rplidar-ros ros-jazzy-urg-node      # el que corresponda a vuestro LIDAR

cd ~/pillapilla_ws/src
git clone https://github.com/kobuki-base/kobuki_core.git
git clone https://github.com/kobuki-base/kobuki_ros.git
git clone https://github.com/stonier/ecl_core.git
git clone https://github.com/stonier/ecl_lite.git
cd ~/pillapilla_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

Permisos de los puertos USB: `sudo usermod -aG dialout $USER` (y volver a entrar).
Para que la base aparezca como `/dev/kobuki`, copiad la regla udev que trae
`kobuki_core` (`find src/kobuki_core -name "*.rules"`) a `/etc/udev/rules.d/` y
ejecutad `sudo udevadm control --reload-rules && sudo udevadm trigger`. Si no,
pasad el puerto a mano: `puerto_base:=/dev/ttyUSB0`.

### Paso a paso

1. **Ajustar el LIDAR** (solo la primera vez). Medid a qué altura (`laser_z`) y a qué
   distancia por delante del centro (`laser_x`) está montado. Arrancad el launch con
   `rviz:=true` (o RViz en el PC), poned `Fixed Frame = base_footprint` y poneos
   **delante** del robot: el bulto tiene que salir delante (eje X rojo). Si sale
   detrás, `laser_yaw:=3.1416`.

   ```bash
   ros2 launch pillapilla mapeo_tb2.launch.py lidar:=rplidar laser_z:=0.40
   ```

   Opciones: `lidar:=rplidar|hokuyo|externo`, `baudios_lidar:=256000` (RPLidar A2M12/A3),
   `puerto_lidar:=...`, `puerto_base:=...`, `base:=false` (si la base la lanzáis aparte).
   Si la base y el RPLidar compiten por `/dev/ttyUSB0`, usad los nombres fijos de
   `ls -l /dev/serial/by-id/`.

2. **Conducir el robot** en otra terminal:

   ```bash
   ros2 run pillapilla teleop_teclado
   ```

   `w/x` avanzar/retroceder, `a/d` girar, `q/e/z/c` en diagonal, `s` o espacio para
   parar, `+/-` velocidad, Ctrl+C para salir (el robot se para). Por defecto va a
   0,20 m/s y 0,6 rad/s, con rampa de aceleración. Si el teleop se cae, la base se
   para sola a los 0,6 s.

   También vale el teleop estándar:
   `ros2 run teleop_twist_keyboard teleop_twist_keyboard`.

3. **Consejos para un buen mapa:** id despacio, girad despacio (los giros rápidos son
   lo que más estropea el mapa), recorred todo el perímetro y alrededor de cada
   obstáculo, y **volved al punto de partida** al final para que SLAM cierre el bucle.
   Que no haya gente moviéndose cerca del robot.

4. **Guardar el mapa** (sin cerrar el launch):

   ```bash
   ros2 run pillapilla guardar_mapa escenario
   ```

   Crea `src/pillapilla/mapas/escenario.yaml` y `.pgm` (el mapa que cargarán AMCL y
   Nav2) y `escenario.posegraph`/`.data` (para seguir ampliando el mapa otro día). Tras
   `colcon build`, el mapa queda instalado en `share/pillapilla/mapas/`. El `.pgm` es
   una imagen normal: sobre ella podéis pintar el mapa de calor y los escondites.

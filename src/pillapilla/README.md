# pillapilla: ladrón (Robot 1)

Código del robot que se esconde. ROS 2 Jazzy + Nav2 + TurtleBot 4.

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

# Proyecto: Pilla-pilla con TurtleBots (Ladrón y Poli)

Proyecto universitario de robótica móvil. Dos TurtleBots reales juegan al escondite y a la persecución en un entorno con obstáculos. Primero se desarrolla todo en simulación (Gazebo) y después se pasa a los robots reales con el mismo código.

Idioma del proyecto: español (comentarios, documentación y mensajes de log).

## Robots y roles

- **Robot 1, Ladrón:** se esconde y, cuando lo ven, intenta llegar a casa sin que lo pillen. Lleva un marcador de **color verde** para que el poli lo detecte con la cámara.
- **Robot 2, Poli:** busca al ladrón y, cuando lo ve, intenta llegar antes que él a la zona de casa para cortarle el paso y pillarlo.

## Objetivo de diseño

El juego tiene que estar **equilibrado**: unas veces debe ganar el ladrón y otras el poli. El ladrón debe tener opciones reales de despistar al poli. Por eso:

- El poli **no** recibe la posición del ladrón de forma continua: solo **una vez**, en el momento en que lo detecta.
- El poli **sabe dónde está la casa** y su estrategia es llegar antes a la zona de casa o a un punto de la ruta para cortarle el paso, no perseguirlo a ciegas.
- El ladrón tiene **varias rutas de escape predefinidas** y elige la que más le conviene.

Palancas para equilibrar el juego: el escondite elegido, el número y trazado de las rutas de escape, y la velocidad máxima de cada robot. Se ajustan probando muchas partidas en simulación.

## Flujo del juego

### Mapa
- Mapa **compartido y conocido** por ambos robots, hecho previamente con SLAM. Los dos lo cargan al inicio.
- **Mapa de calor fijo**, hecho a mano por el equipo, con las posiciones más probables del escondite. El robot **no** lo modifica.

### Ladrón (Robot 1)
1. Cargar el mapa.
2. Recibir del usuario la posición del escondite: al arrancar se abre una imagen del mapa con los escondites numerados (hecha a mano por el equipo) y el usuario escribe el número por terminal. Cada número corresponde a unas coordenadas definidas en la configuración.
3. Trazar la trayectoria al escondite y moverse hasta él.
4. Enviar "Escondido" (repetir hasta recibir "Recibido").
5. Esperar "Visto".
6. Enviar "Recibido" y enviar **una vez** su posición en el mapa al poli.
7. Elegir la mejor ruta de escape entre las predefinidas y moverse a casa.
8. Bucle hasta acabar:
   - Si recibe "Pillado": enviar "Recibido", girar en sentido antihorario (ha perdido) y terminar.
   - Si llega a casa: enviar "Casa" (repetir hasta recibir "Recibido"), girar en sentido horario (ha ganado) y terminar.

### Poli (Robot 2)
1. Cargar el mapa.
2. Girar sobre sí mismo hasta recibir "Escondido", y entonces enviar "Recibido".
3. Navegar por las posiciones más probables del mapa de calor buscando con la cámara.
4. Cuando detecta el color verde: enviar "Visto" (repetir hasta recibir "Recibido").
5. Recibir la posición del ladrón (una sola vez).
6. Trazar la trayectoria de intercepción hacia la zona de casa o el punto de corte de la ruta.
7. Bucle mientras se mueve:
   - Si el ladrón está a **menos de 1 m**: enviar "Pillado", girar en sentido horario (ha ganado) y terminar.
   - Si recibe "Casa": enviar "Recibido", girar en sentido antihorario (ha perdido) y terminar.

## Detección y medida de distancia

- **Detección:** con la cámara del poli, buscando la mancha **verde** del ladrón. Para evitar falsos positivos con otros objetos verdes, conviene exigir un tamaño mínimo de mancha y que se vea varios fotogramas seguidos.
- **Distancia para "pillado":** se mide combinando **cámara y LIDAR**. La cámara da el ángulo al ladrón según la posición de la mancha en la imagen, y el LIDAR da la distancia en ese ángulo. Pillado si es menor de 1 m.
- Limitación: la cámara solo ve hacia delante (unos 60°), así que el poli tiene que estar mirando al ladrón para poder pillarlo.

## Comunicación entre robots

Mensajes: "Escondido", "Recibido", "Visto", posición del ladrón, "Pillado", "Casa".

- Cada mensaje importante se **repite hasta recibir "Recibido"**.
- Cada robot debe **ignorar los duplicados** de un mensaje que ya ha procesado, para no reaccionar dos veces.
- **Desempate:** gana "Casa". En cuanto el ladrón entra en la zona de casa ya no se le puede pillar: envía "Casa" y el poli se detiene. Si el ladrón recibe un "Pillado" estando ya en casa, lo ignora.
- **Un único topic compartido** para todos los mensajes del juego. Cada mensaje lleva un identificador para poder detectar duplicados.
- **Cada robot se ejecuta desde un ordenador distinto** (uno lanza el código del poli y otro el del ladrón). Los dos PCs deben estar en la misma red, pero **no** pueden usar el mismo `ROS_DOMAIN_ID`: según la guía del laboratorio, el dominio de cada PC es el número de su robot (cada robot tiene el suyo fijo), así que el topic del juego necesita un puente entre dominios (ver Pendiente).

## Stack técnico

- ROS 2 + Nav2 (navegación y planificación de trayectorias) + AMCL (localización en el mapa conocido).
- Cada robot en su propio namespace, lanzado desde su propio ordenador.
- Gazebo para la simulación con los dos robots.
- Modelo de TurtleBot: **TurtleBot 2 (base Kobuki) en los robots reales del laboratorio** (corregido el 01-12-2026; antes ponía TurtleBot 4). En Jazzy el driver `kobuki_node` no viene como paquete: hay que compilar `kobuki_core`, `kobuki_ros`, `ecl_core` y `ecl_lite` desde el código. No hay URDF del TB2: las TF base_footprint -> base_link -> laser se publican fijas. LIDAR: Hokuyo con `urg_node2` (según la guía del profesor, 02-12-2026). Los drivers ya están en el robot: no hace falta compilarlos. La simulación con TurtleBot 4 en Gazebo sigue valiendo para probar la lógica, porque el código del juego solo depende de Nav2.
- Distribución de ROS 2: Jazzy
- Código en el workspace `~/pillapilla_ws` (fuera de esta carpeta): paquetes `pillapilla_interfaces` (mensaje `MensajeJuego`) y `pillapilla` (nodos). Topic del juego: `/pillapilla/juego`.
- Si hay un entorno de conda activo, `colcon build` falla (`No module named 'em'`): hay que desactivarlo antes.

## Decisiones pendientes

- **Cómo elige el ladrón su ruta de escape.** Para elegir bien necesita saber dónde está el poli. Propuesta: el poli envía su propia posición junto con "Visto", y el ladrón elige la ruta con más margen entre su tiempo de llegada a casa y el tiempo que tardaría el poli en cortarle el paso, a ser posible alejándose del campo de visión del poli.

## Estado actual (actualizado el 02-12-2026)

**Hecho** (en `~/pillapilla_ws`, subido al repositorio privado de GitHub `alexandromb3-lab/PILLA-PILLA_MOVILES`, rama `main`):
- `pillapilla_interfaces`: mensaje `MensajeJuego` (tipo, emisor, sesión, id, id confirmado y pose).
- `pillapilla/comunicacion.py`: reenvío hasta "Recibido", confirmación también de duplicados (sin procesarlos dos veces) e ignorar los mensajes propios. Pensado para usarlo también en el poli.
- `pillapilla/rutas.py`: elección de la ruta de escape (Python puro, con tests).
- `pillapilla/ladron.py`: máquina de estados completa del ladrón con Nav2 (BasicNavigator).
- `scripts/jugar_ladron`: abre la imagen de escondites y pregunta el número por terminal.
- Compila, pasan los tests y la comunicación está probada entre dos nodos. **Sin probar todavía en Gazebo con Nav2.**
- Mapeo con el TurtleBot 2 real: `launch/mapeo_tb2.launch.py` (Kobuki + LIDAR + TF + slam_toolbox), `config/slam_tb2.yaml`, `pillapilla/teleop_teclado.py` (`ros2 run pillapilla teleop_teclado`, publica en `cmd_vel`, rampa de aceleración y para al salir) y `scripts/guardar_mapa` (guarda en `src/pillapilla/mapas/`). Probado sin hardware (SLAM, TF y teleop arrancan); **sin probar en el robot real**. Instrucciones en el README. Subido a `main` el 01-12-2026.

- Mapeo multi-máquina: `launch/mapeo_pc.launch.py` (solo SLAM + RViz en el PC, láser en `/scan_filtered`). Es el método recomendado; `mapeo_tb2.launch.py` queda como alternativa. Probado con un robot falso, **no con el real**.

**Pendiente:**
- **Comunicación entre robots con dominios distintos:** en el laboratorio cada robot tiene `ROS_DOMAIN_ID` = su número, así que los dos PCs no se ven por DDS. Propuesta sin decidir: que solo `/pillapilla/juego` pase de un dominio a otro (`domain_bridge`, o un contexto de rclpy en un dominio común). No juntar los robots en un dominio: sin namespaces chocarían `/tf` y el topic de velocidad.
- Comprobar en el robot: topic de velocidad de la base, versión de ROS 2 y si sus nodos usan namespace (la guía no lo usa; nuestro código del ladrón usa `/ladron`).
- Código del poli. Debe enviar su propia posición dentro de "Visto" (el ladrón la usa para elegir ruta) y usar `comunicacion.py`.
- Probar en Gazebo, primero el ladrón solo y después los dos robots a la vez.
- Hacer el mapa real con el TB2 (medir `laser_z`/`laser_x` y comprobar `laser_yaw` del LIDAR), imagen `config/escondites.png` y coordenadas reales en `config/ladron.yaml` (ahora son de ejemplo).
- Comprobar en clase que la red deja pasar el multicast (`ros2 multicast send` / `receive`).
- Idea ofrecida: un script que dibuje los números de los escondites sobre el mapa a partir del YAML.

**Notas técnicas:**
- `ros2 launch` no pasa el teclado al nodo: para jugar se usa `ros2 run pillapilla jugar_ladron [sim|real]`. El launch solo sirve con `escondite:=N`.
- En el launch no hay que poner `name=` al nodo: renombraría también el nodo del navegador de Nav2.
- La posición del ladrón se envía una sola vez, pero ese mensaje se repite hasta recibir "Recibido".
- El desempate se decide en el momento en que llega "Pillado": si el ladrón ya está en casa, se ignora.
- El poli real se lanza **sin namespace** (`ros2 launch pillapilla poli.launch.py modo:=real`) porque el Nav2 de la guía no lo usa; en simulación vive en `/poli`. El LIDAR es `/scan_filtered` (no `/laser1`).
- Guía del laboratorio (multi-máquina): por ssh en el robot se lanzan `kobuki kobuki.launch.py` (`astra:=true` para la cámara), `urg_node2` con `scan_topic_name:=scan_filtered` y la TF `base_link -> laser`; en el PC, `ROS_DOMAIN_ID` = número del robot. Navegación: `kobuki-mod navigation-mod.launch.py map:=... rviz:=false`.
- El ladrón pasa a la fase `visto` en el instante en que llega "Visto" (no cuando la lógica principal lo procesa) y acepta "Pillado" desde ahí: si el poli lo pilla mientras elige ruta, no huye (antes se ignoraba aunque se confirmase y el poli creía haber ganado).
- Tras confirmarse un "Pillado", el poli espera `espera_desempate` s por si llega "Casa" (el ladrón ya en casa ignora el "Pillado" pero lo confirma). Solución por tiempo, no por protocolo.
- Las utilidades de poses (`crear_pose`, `yaw_de`, `poses_con_orientacion`) están en `pillapilla/util.py`, compartidas por ladrón y poli.
- Los giros finales usan la acción Spin de Nav2 (positivo = antihorario).
- Los drivers del Kobuki (`kobuki_core`, `kobuki_ros`, `ecl_core`, `ecl_lite`) se clonan en `src/` pero están en `.gitignore`: no se suben al repo.
- Los mapas guardados con `guardar_mapa` (`src/pillapilla/mapas/`) sí se suben, para que los dos robots carguen el mismo.
- Copia de este CLAUDE.md en la raíz del repo: mantenerlas iguales.

## Decisiones tomadas

- **Si el poli no ve clara ninguna ruta de corte** (o llega al punto de corte y no ve al ladrón): va a la entrada de casa y se queda vigilando girando. Si llega antes que el ladrón, tiene ventaja.

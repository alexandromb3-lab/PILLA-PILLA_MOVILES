# Mensaje del juego pilla-pilla.
# Todos los mensajes viajan por un único topic compartido (por defecto /pillapilla/juego).

# --- Tipos de mensaje ---
uint8 ESCONDIDO = 1   # ladrón -> poli: ya estoy escondido
uint8 RECIBIDO  = 2   # confirmación de cualquier otro mensaje (ver id_confirmado)
uint8 VISTO     = 3   # poli -> ladrón: te he visto (lleva la posición del poli en "pose")
uint8 POSICION  = 4   # ladrón -> poli: mi posición en el mapa (en "pose"), una sola vez
uint8 PILLADO   = 5   # poli -> ladrón: te he pillado
uint8 CASA      = 6   # ladrón -> poli: he llegado a casa

uint8 tipo

# Quién envía el mensaje: "ladron" o "poli".
string emisor

# Identificador de la ejecución del emisor (se elige al arrancar el nodo).
# Sirve para que, si un nodo se reinicia, sus mensajes nuevos no se confundan
# con duplicados de la ejecución anterior.
uint32 sesion

# Número de secuencia del mensaje dentro de la sesión. Los reenvíos de un mismo
# mensaje llevan el mismo id; así el receptor puede ignorar los duplicados.
uint32 id

# Solo en RECIBIDO: sesión e id del mensaje que se está confirmando.
uint32 sesion_confirmada
uint32 id_confirmado

# Posición en el mapa (frame "map"). Solo se usa en VISTO y POSICION.
geometry_msgs/PoseStamped pose

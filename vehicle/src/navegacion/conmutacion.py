"""Conmutacion de sensores durante un movimiento externo.

Movimiento externo cuando alguien levanta el vehiculo y despues lo lleva paralelo al piso
(sobre el eje vertical), para cuando lo deja de nuevo en el piso. Mientras dura el movimiento,
la posicion se estima con la doble integracion de la aceleracion horizontal de la IMU. 
Cuando el vehiculo queda quieto en el piso, la posicion vuelve a salir de los encoders

Se supone que el vehiculo va plano (paralelo al piso): las lecturas no
compensan inclinacion.

Distancias en metros, angulos en grados (sentido antihorario), aceleraciones en m/s2 y
velocidad angular en rad/s.
"""
import math

# Fuentes de la posicion
ENCODERS = "encoders"
IMU = "imu"

ACTIVA = True  # False: la posicion siempre sale de los encoders

# Direccion del eje X de la IMU respecto al frente del vehiculo
# sentido antihorario: 0 al frente, 90 a la izquierda, 180 atras y -90 a la derecha
ORIENTACION_IMU = 0.0

# Inicio del movimiento externo: lo levantan
ACELERACION_SUBIDA = 1.0         # m/s2 hacia arriba (eje Z de la IMU)
TIEMPO_PARA_CONFIRMAR_S = 0.1    # tiempo que debe mantenerse; filtra golpes cortos como un bache

# Fin del movimiento externo: quieto en el piso
ACELERACION_QUIETO = 0.5         # m/s2: por debajo, y con poco giro, el vehiculo esta quieto.
GIRO_QUIETO = 0.05               # rad/s, cargado en las manos el vehiculo gira mas que esto
TIEMPO_EN_REPOSO_S = 0.5         # sin comandos de movimiento ni giro de las ruedas durante este
                                 # tiempo, el vehiculo esta en reposo (lo calcula main.py)
TIEMPO_ESTABLE_S = 1.0           # tiempo seguido en el piso para volver a los encoders

# Integracion
PASO_MAXIMO_S = 0.1              # paso maximo de integracion entre dos lecturas, por si
                                 # la IMU se reinicio
TIEMPO_MAXIMO_S = 20.0           # despues de este tiempo la posicion estimada deja de avanzar,
                                 # porque el error de la doble integracion crece rapido


def girar(x, y, angulo):
    """Gira el vector (x, y) 'angulo' grados en sentido antihorario."""
    a = math.radians(angulo)
    return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


class ConmutadorDeSensores:
    """Decide de donde sale la posicion y la estima con la IMU durante un movimiento externo.

    Atributos que usa la odometria:
    - fuente: ENCODERS, o IMU desde que levantan el vehiculo hasta que queda quieto en el piso.
    - desplazamiento: (x, y) en metros, en los ejes de la mision, acumulado de todos los
      movimientos externos. La odometria suma a la posicion lo que cambio desde la ultima
      lectura.
    - inicio: hora en que empezo el movimiento externo actual.
    """

    def __init__(self):
        self.fuente = ENCODERS
        self.desplazamiento = (0.0, 0.0)
        self.inicio = 0.0

        self._hora = None              # hora de la lectura anterior
        self._subida_desde = None      # desde cuando la aceleracion hacia arriba pasa el umbral
        self._estable_desde = None     # desde cuando esta en el piso

        # Integracion del movimiento externo actual, en los ejes de la mision
        self._aceleracion = (0.0, 0.0)  # de la lectura anterior
        self._velocidad = (0.0, 0.0)
        self._posicion = (0.0, 0.0)     # m desde que empezo el movimiento externo
        self._final = None              # posicion final estimada mientras esta en el piso
        self._anteriores = (0.0, 0.0)   # desplazamiento de los movimientos externos terminados

    def actualizar(self, ahora, theta, aceleracion, giro, velocidad_ruedas, en_reposo):
        """Procesa una lectura de la IMU.

        - theta: rumbo relativo al inicial, en grados.
        - aceleracion: (x, y, z) lineal, sin gravedad, en los ejes de la IMU.
        - giro: velocidad angular total, en rad/s.
        - velocidad_ruedas: velocidad de la odometria en m/s, negativa en reversa.
        - en_reposo: True si lleva TIEMPO_EN_REPOSO_S sin comandos de movimiento y con las
          ruedas quietas.
        """
        if not ACTIVA:
            return

        paso = 0.0 if self._hora is None else min(max(ahora - self._hora, 0.0), PASO_MAXIMO_S)
        self._hora = ahora

        # Aceleracion horizontal en los ejes de la mision
        ax, ay, az = aceleracion
        horizontal = girar(ax, ay, theta + ORIENTACION_IMU)

        if self.fuente == ENCODERS:
            self._esperar_subida(ahora, az, horizontal)
            return

        # Con las ruedas quietas, esta en el piso si casi no acelera ni gira. Con las ruedas
        # girando se supone que avanza por el piso
        quieto = math.hypot(ax, ay, az) < ACELERACION_QUIETO and giro < GIRO_QUIETO
        self._seguir_movimiento(ahora, paso, horizontal, girar(velocidad_ruedas, 0.0, theta),
                                quieto or not en_reposo)

    def _esperar_subida(self, ahora, vertical, horizontal):
        """Detecta que levantan el vehiculo: la aceleracion hacia arriba pasa
        ACELERACION_SUBIDA en todas las lecturas de TIEMPO_PARA_CONFIRMAR_S."""
        if vertical <= ACELERACION_SUBIDA:
            self._subida_desde = None
        elif self._subida_desde is None:
            self._subida_desde = ahora
        elif ahora - self._subida_desde >= TIEMPO_PARA_CONFIRMAR_S:
            self._empezar(ahora, horizontal)

    def _empezar(self, ahora, horizontal):
        """Inicia el movimiento externo: desde aqui la posicion sale de la IMU."""
        self.inicio = ahora
        self._aceleracion = horizontal
        self._velocidad = (0.0, 0.0)  # al levantarlo todavia no se mueve en horizontal
        self._posicion = (0.0, 0.0)
        self._estable_desde = self._final = None
        self.fuente = IMU
        self._publicar(self._posicion)

    def _seguir_movimiento(self, ahora, paso, horizontal, velocidad_ruedas, en_el_piso):
        """Integra la lectura y revisa si el vehiculo ya quedo en el piso."""
        if ahora - self.inicio <= TIEMPO_MAXIMO_S:
            self._integrar(paso, horizontal)
        else:
            # Pasado TIEMPO_MAXIMO_S la posicion estimada deja de avanzar
            self._velocidad = (0.0, 0.0)

        if not en_el_piso:
            # Todavia lo cargan: se publica la posicion integrada
            self._estable_desde = self._final = None
            self._publicar(self._posicion)
            return

        if self._final is None:
            # Acaba de quedar en el piso
            self._estable_desde = ahora
            self._final = self._posicion_corregida(ahora, velocidad_ruedas)
        else:
            # Mientras se confirma que sigue en el piso, solo lo mueven sus ruedas
            self._final = (self._final[0] + velocidad_ruedas[0] * paso,
                           self._final[1] + velocidad_ruedas[1] * paso)
        self._publicar(self._final)

        if ahora - self._estable_desde >= TIEMPO_ESTABLE_S:
            self._terminar()

    def _integrar(self, paso, aceleracion):
        """Doble integracion con la regla del trapecio: de aceleracion a velocidad y de
        velocidad a posicion."""
        (ax_anterior, ay_anterior), (ax, ay) = self._aceleracion, aceleracion
        (vx_anterior, vy_anterior), (px, py) = self._velocidad, self._posicion

        vx = vx_anterior + (ax_anterior + ax) / 2 * paso
        vy = vy_anterior + (ay_anterior + ay) / 2 * paso
        self._posicion = (px + (vx_anterior + vx) / 2 * paso, py + (vy_anterior + vy) / 2 * paso)
        self._velocidad = (vx, vy)
        self._aceleracion = aceleracion

    def _posicion_corregida(self, ahora, velocidad_ruedas):
        """Posicion integrada sin la deriva que se mide al quedar en el piso.

        En el piso la velocidad real es la de las ruedas (0 si esta quieto) y la diferencia
        con la velocidad integrada es deriva. Con un error constante en la aceleracion, la
        posicion se desvia deriva * duracion / 2.
        """
        duracion = ahora - self.inicio
        if duracion > TIEMPO_MAXIMO_S:
            return self._posicion  # la integracion ya se habia detenido
        deriva_x = self._velocidad[0] - velocidad_ruedas[0]
        deriva_y = self._velocidad[1] - velocidad_ruedas[1]
        return (self._posicion[0] - deriva_x * duracion / 2,
                self._posicion[1] - deriva_y * duracion / 2)

    def _publicar(self, posicion):
        """Actualiza el desplazamiento acumulado con la posicion del movimiento actual."""
        self.desplazamiento = (self._anteriores[0] + posicion[0], self._anteriores[1] + posicion[1])

    def _terminar(self):
        """Termina el movimiento externo: la posicion vuelve a los encoders."""
        self._anteriores = self.desplazamiento  # ya incluye la posicion final de este movimiento
        self._subida_desde = None
        self.fuente = ENCODERS

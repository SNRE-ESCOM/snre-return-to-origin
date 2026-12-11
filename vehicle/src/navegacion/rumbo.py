"""Control de rumbo PI para avanzar o retroceder en linea recta.

- P: corrige en proporcion al error de rumbo.
- I: acumula el error; su valor final es el desbalance constante de los motores.
- D: usa el giroscopio para frenar el giro. Esta desactivado (0)

Se usa en la teleoperacion y en el retorno al origen.

Angulos en grados (sentido antihorario), velocidad angular en rad/s y velocidades en mm/s.
"""
import math

from src.navegacion.odometria import diferencia_angular

ACTIVO = True  # False: sin correccion, los dos lados reciben la misma velocidad

# Ganancias (valores de partida, se ajustan en el vehiculo)
KP = 4.0   # mm/s por grado de error
KI = 2.0   # mm/s por grado*s de error acumulado
KD = 0.0   # mm/s por grado/s de giro (giroscopio); 0 = sin termino derivativo

# Limites
CORRECCION_MAXIMA = 40.0  # mm/s; por si el IMU falla (de nuevo)
INTEGRAL_MAXIMA = 20.0    # mm/s; alcanza para una deriva de unos 18°/m a 400 mm/s
PASO_MAXIMO_S = 0.1       # paso maximo de integracion entre dos correcciones
ERROR_MAXIMO = 20.0       # grados; en teleoperacion, un error mayor indica que algo externo
                          # giro al vehiculo y el rumbo actual pasa a ser el objetivo


def limitar(valor, maximo):
    """Recorta 'valor' al rango [-maximo, maximo]."""
    return max(-maximo, min(maximo, valor))


class ControladorDeRumbo:
    """Control PI del rumbo.

    El error es rumbo - objetivo, positivo si el vehiculo apunta a la izquierda del
    objetivo. Una correccion positiva acelera el lado izquierdo y frena el derecho, de modo
    que el vehiculo gira a la derecha. El signo es el mismo en reversa.

    Atributos que muestra el dashboard:
    - objetivo: rumbo que se mantiene en teleoperacion (None sin tramo en curso).
    - integral: termino integral en mm/s.
    - correccion_actual: ultima correccion en mm/s.
    """

    def __init__(self):
        self.reiniciar()

    def reiniciar(self):
        """Empieza un tramo recto nuevo: sin objetivo y con la integral en 0."""
        self.objetivo = None
        self.integral = 0.0
        self.correccion_actual = 0.0
        self._sentido = 0      # sentido del tramo en teleoperacion: 1 adelante, -1 en reversa
        self._hora = None      # hora de la correccion anterior

    def correccion(self, rumbo, objetivo, gyro_z, ahora):
        """Correccion en mm/s que se suma al lado izquierdo y se resta al derecho.

        rumbo y objetivo en grados; gyro_z en rad/s, positivo en sentido antihorario.
        """
        if not ACTIVO:
            self.correccion_actual = 0.0
            return 0.0

        error = diferencia_angular(rumbo, objetivo)
        paso = 0.0 if self._hora is None else min(max(ahora - self._hora, 0.0), PASO_MAXIMO_S)
        self._hora = ahora

        self.integral = limitar(self.integral + KI * error * paso, INTEGRAL_MAXIMA)
        salida = KP * error + self.integral + KD * math.degrees(gyro_z)
        self.correccion_actual = limitar(salida, CORRECCION_MAXIMA)
        return self.correccion_actual

    def mantener_rumbo(self, velocidad, rumbo, gyro_z, ahora):
        """Velocidades (izquierda, derecha) para avanzar en linea recta.

        velocidad en mm/s, distinta de 0: positiva hacia adelante y negativa en reversa. El
        objetivo es el rumbo al empezar el tramo. Se toma uno nuevo, si
        no hay tramo en curso, si cambia el sentido o si el error pasa de ERROR_MAXIMO.
        """
        sentido = 1 if velocidad > 0 else -1
        if (self.objetivo is None or sentido != self._sentido
                or abs(diferencia_angular(rumbo, self.objetivo)) > ERROR_MAXIMO):
            self.reiniciar()
            self.objetivo, self._sentido = rumbo, sentido

        correccion = self.correccion(rumbo, self.objetivo, gyro_z, ahora)
        return velocidad + correccion, velocidad - correccion

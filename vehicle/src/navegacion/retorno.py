"""Retorno al origen: activacion, ruta de regreso y seguimiento de la ruta.

Distancias en metros, angulos en grados (sentido antihorario), velocidad angular en rad/s
y velocidades en mm/s, como el comando $spd de la placa de motores.
"""
import math

from src.navegacion.odometria import diferencia_angular
from src.navegacion.rumbo import ControladorDeRumbo

# Activacion del retorno
TIEMPO_SIN_SENAL_S = 5.0        # segundos sin paquetes de la estacion
TIEMPO_INACTIVIDAD_S = 60.0     # segundos de inactividad maxima
    
# Ruta  
TOLERANCIA_RUTA_M = 0.05        # se quitan los puntos a menos de 5 cm de la recta entre esquinas
RADIO_ORIGEN_M = 0.15           # la ruta empieza la ultima vez que el vehiculo paso a esta distancia del origen

# Seguimiento: girar, esperar a que deje de girar y avanzar
TOLERANCIA_LLEGADA_M = 0.05     # distancia a la que se considera alcanzado un punto
ANGULO_ALINEADO = 3.0           # grados de error para dejar de girar y empezar a avanzar
ANGULO_REGIRAR = 11.0           # grados de error para dejar de avanzar y volver a girar
VELOCIDAD_AVANCE = 400          # mm/s
VELOCIDAD_GIRO = 50             # mm/s de cada lado al girar en el lugar
PAUSA_DESPUES_DE_GIRAR_S = 2.0  # tiempo minimo con los motores en 0 despues de girar
GIRO_RESIDUAL_MAXIMO = 0.1      # rad/s; la pausa sigue hasta que gyro_z baja de este valor

# Seguridad
TIEMPO_MAXIMO_SIN_IMU_S = 0.25      # sin lecturas de la IMU, el retorno se pausa
TIEMPO_MAXIMO_SIN_ENCODERS_S = 0.5  # sin reportes $MAll, el retorno se pausa
TIEMPO_SIN_PROGRESO_S = 5.0         # si en este tiempo no se acerca PROGRESO_MINIMO_M al punto
PROGRESO_MINIMO_M = 0.05            # no gira PROGRESO_MINIMO_GRADOS hacia el, el
PROGRESO_MINIMO_GRADOS = 10.0       # vehiculo esta atorado

# Causas del retorno
PERDIDA_DE_ENLACE = "perdida de enlace"
INACTIVIDAD = "inactividad"


def causa_de_retorno(ahora, ultimo_paquete, ultima_actividad):
    """Causa por la que debe empezar el retorno, o None si todavia no.

    - ultimo_paquete: hora del ultimo paquete recibido de la estacion.
    - ultima_actividad: hora del ultimo paquete en que el operador movio el joystick presiono un boton.
    Si se cumplen las dos causas, gana la perdida de enlace.
    """
    if ahora - ultimo_paquete >= TIEMPO_SIN_SENAL_S:
        return PERDIDA_DE_ENLACE
    if ahora - ultima_actividad >= TIEMPO_INACTIVIDAD_S:
        return INACTIVIDAD
    return None


def distancia_a_segmento(punto, a, b):
    """Distancia de 'punto' al segmento a-b, no a la recta que pasa por a y b."""
    px, py = punto
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    largo_al_cuadrado = dx * dx + dy * dy
    if largo_al_cuadrado == 0:
        return math.hypot(px - ax, py - ay)

    # Proyeccion del punto sobre el segmento, limitada a sus extremos
    t = ((px - ax) * dx + (py - ay) * dy) / largo_al_cuadrado
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def simplificar(puntos, tolerancia=TOLERANCIA_RUTA_M):
    """Algoritmo de Ramer-Douglas-Peucker: conserva las esquinas de una trayectoria.

    Conserva los extremos y quita los puntos que quedan a menos de 'tolerancia' del
    segmento entre los puntos conservados. Usa una pila de tramos pendientes en lugar de
    recursion para no llegar al limite de recursion en trayectorias largas.
    """
    if len(puntos) < 3:
        return list(puntos)

    conservar = [False] * len(puntos)
    conservar[0] = conservar[-1] = True
    pendientes = [(0, len(puntos) - 1)]
    while pendientes:
        inicio, fin = pendientes.pop()

        # Punto del tramo mas alejado del segmento entre sus extremos
        mayor_distancia, indice_mayor = 0.0, None
        for i in range(inicio + 1, fin):
            distancia = distancia_a_segmento(puntos[i], puntos[inicio], puntos[fin])
            if distancia > mayor_distancia:
                mayor_distancia, indice_mayor = distancia, i

        # Si pasa de la tolerancia es una esquina: se conserva y se revisan los dos lados
        if indice_mayor is not None and mayor_distancia > tolerancia:
            conservar[indice_mayor] = True
            pendientes.append((inicio, indice_mayor))
            pendientes.append((indice_mayor, fin))

    return [punto for punto, se_conserva in zip(puntos, conservar) if se_conserva]


def ruta_de_retorno(puntos):
    """Puntos (x, y) que debe seguir el vehiculo para regresar al origen.

    'puntos' son las posiciones registradas de la mision, del origen a la posicion actual.
    La ruta recorre la trayectoria en sentido inverso desde la ultima vez que el vehiculo
    paso cerca del origen. No incluye la posicion actual y siempre termina en el origen (0, 0).
    """
    if not puntos:
        return [(0.0, 0.0)]

    # 1. Ultima vez cerca del origen (el primer punto siempre es el origen)
    inicio = 0
    for i, (x, y) in enumerate(puntos):
        if math.hypot(x, y) <= RADIO_ORIGEN_M:
            inicio = i

    # 2. De la posicion actual hasta ese punto, al reves, y al final el origen
    tramo = list(reversed(puntos[inicio:])) + [(0.0, 0.0)]

    # 3. Solo las esquinas, sin la posicion actual
    return simplificar(tramo)[1:]


class SeguidorDeRuta:
    """Lleva al vehiculo por los puntos de la ruta con la estrategia "girar y luego avanzar".

    Para cada punto:
    1. Gira en el lugar hasta que el error de rumbo es menor o igual a ANGULO_ALINEADO.
    2. Se detiene al menos PAUSA_DESPUES_DE_GIRAR_S y hasta que |gyro_z| baja de
       GIRO_RESIDUAL_MAXIMO, para no avanzar con la inercia del giro. Si no tuvo que
       girar, no hay pausa.
    3. Avanza en linea recta con el control de rumbo. El objetivo es el rumbo del vehiculo
       al empezar a avanzar y queda fijo durante el tramo.

    Si el error respecto al rumbo hacia el punto pasa de ANGULO_REGIRAR, se detiene y
    vuelve a girar. La diferencia entre los dos angulos evita que cambie entre girar y
    avanzar en cada ciclo.
    """

    def __init__(self, ruta, ahora):
        self.ruta = list(ruta)
        self.indice = 0                     # punto objetivo
        self.girando = True                 # True: gira en el lugar; False: avanza
        self.esperando = False              # en la pausa despues de un giro
        self.ultimo_giro = None             # hora del ultimo comando de giro en el lugar
        self.rumbo = ControladorDeRumbo()
        self.objetivo_tramo = None          # rumbo objetivo del tramo recto en curso
        self._reiniciar_progreso(ahora)

    def terminado(self):
        """True si ya recorrio todos los puntos de la ruta."""
        return self.indice >= len(self.ruta)

    def atorado(self, ahora):
        """True si en TIEMPO_SIN_PROGRESO_S no se acerco al punto objetivo ni giro hacia el."""
        return not self.terminado() and ahora - self.ultimo_progreso > TIEMPO_SIN_PROGRESO_S

    def reanudar(self, ahora):
        """Sigue hacia el mismo punto desde donde quedo el vehiculo tras un movimiento externo.

        Primero vuelve a girar hacia el punto y el avance se mide desde la nueva posicion.
        """
        self.girando = True
        self.objetivo_tramo = None
        self._reiniciar_progreso(ahora)

    def velocidades(self, x, y, theta, gyro_z, ahora):
        """Velocidades (izquierda, derecha) en mm/s para la pose actual, positivas hacia adelante.

        theta en grados, relativo al rumbo inicial; gyro_z en rad/s. Ambos en sentido
        antihorario. Regresa (0, 0) al terminar la ruta y durante la pausa despues de girar.
        """
        # Puntos alcanzados
        while not self.terminado() and self._distancia_al_objetivo(x, y) <= TOLERANCIA_LLEGADA_M:
            self.indice += 1
            self._reiniciar_progreso(ahora)
            self.objetivo_tramo = None
        if self.terminado():
            return 0, 0

        # Error de rumbo: positivo si el punto queda a la izquierda
        objetivo_x, objetivo_y = self.ruta[self.indice]
        rumbo_al_objetivo = math.degrees(math.atan2(objetivo_y - y, objetivo_x - x))
        error = diferencia_angular(rumbo_al_objetivo, theta)

        # Progreso: se acerco al punto o giro hacia el, porque al girar en el lugar la
        # distancia no cambia
        distancia = self._distancia_al_objetivo(x, y)
        if distancia < self.mejor_distancia - PROGRESO_MINIMO_M:
            self.mejor_distancia = distancia
            self.ultimo_progreso = ahora
        if abs(error) < self.mejor_error - PROGRESO_MINIMO_GRADOS:
            self.mejor_error = abs(error)
            self.ultimo_progreso = ahora

        if self.girando and abs(error) <= ANGULO_ALINEADO:
            self.girando = False
        elif not self.girando and abs(error) > ANGULO_REGIRAR:
            self.girando = True

        if self.girando:
            # Giro en el lugar; en sentido antihorario el lado izquierdo va hacia atras
            giro = VELOCIDAD_GIRO if error > 0 else -VELOCIDAD_GIRO
            self.ultimo_giro = ahora
            self.esperando = True
            self.objetivo_tramo = None
            return -giro, giro

        if self.esperando:
            # Pausa despues del giro, hasta que deja de girar en cualquier sentido.
            if ahora - self.ultimo_giro < PAUSA_DESPUES_DE_GIRAR_S or abs(gyro_z) > GIRO_RESIDUAL_MAXIMO:
                return 0, 0
            self.esperando = False

        if self.objetivo_tramo is None:
            # Inicio del tramo recto: el objetivo queda fijo
            #self.objetivo_tramo = rumbo_al_objetivo
            self.objetivo_tramo = theta
            self.rumbo.reiniciar()

        # Avance en linea recta con el control de rumbo
        correccion = self.rumbo.correccion(theta, self.objetivo_tramo, gyro_z, ahora)
        return VELOCIDAD_AVANCE + correccion, VELOCIDAD_AVANCE - correccion

    def _distancia_al_objetivo(self, x, y):
        """Distancia de (x, y) al punto objetivo."""
        objetivo_x, objetivo_y = self.ruta[self.indice]
        return math.hypot(objetivo_x - x, objetivo_y - y)

    def _reiniciar_progreso(self, ahora):
        """Reinicia la medicion del progreso hacia el punto objetivo."""
        self.mejor_distancia = math.inf
        self.mejor_error = math.inf
        self.ultimo_progreso = ahora

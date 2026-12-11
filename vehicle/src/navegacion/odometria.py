"""Odometria del vehiculo: distancia con los encoders y rumbo con la IMU.

Distancias en metros y angulos en grados, en sentido antihorario.
"""
import math

# Calibracion de las ruedas. CUENTAS_POR_VUELTA = 11 lineas del encoder x 4 flancos x reduccion 40
DIAMETRO_RUEDA_M = 0.065
CUENTAS_POR_VUELTA = 1760
METROS_POR_CUENTA = math.pi * DIAMETRO_RUEDA_M / CUENTAS_POR_VUELTA

# Cambio maximo de cuentas entre dos lecturas para considerar quieta una rueda; detenida
# puede oscilar una cuenta
CUENTAS_RUEDA_QUIETA = 2


def distancia_recorrida(cuentas_anteriores, cuentas_actuales):
    """Metros que avanzo el vehiculo entre dos lecturas de los encoders.

    Promedia las 4 ruedas, por lo que un giro en el lugar da casi 0. En reversa es negativa.
    """
    diferencias = [actual - anterior for anterior, actual in zip(cuentas_anteriores, cuentas_actuales)]
    return sum(diferencias) / len(diferencias) * METROS_POR_CUENTA


def ruedas_en_movimiento(cuentas_anteriores, cuentas_actuales):
    """True si alguna rueda giro entre dos lecturas de los encoders.

    Revisa cada rueda por separado, ya que en un giro en el lugar el promedio es casi 0.
    """
    return any(abs(actual - anterior) > CUENTAS_RUEDA_QUIETA
               for anterior, actual in zip(cuentas_anteriores, cuentas_actuales))


def diferencia_angular(a, b):
    """Diferencia a - b en grados, en el rango (-180, 180].

    Por ejemplo, diferencia_angular(1, 359) = 2.
    """
    diferencia = (a - b) % 360.0
    if diferencia > 180.0:
        diferencia -= 360.0
    return diferencia


def avanzar(x, y, theta_anterior, theta_actual, distancia):
    """Posicion (x, y) despues de avanzar 'distancia' metros.

    Usa el angulo medio entre el rumbo anterior y el actual.
    """
    theta_medio = theta_anterior + diferencia_angular(theta_actual, theta_anterior) / 2
    rad = math.radians(theta_medio)
    return x + distancia * math.cos(rad), y + distancia * math.sin(rad)

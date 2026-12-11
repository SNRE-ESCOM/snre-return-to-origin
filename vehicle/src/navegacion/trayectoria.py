"""Registro de la trayectoria de una mision, en memoria y en un archivo CSV."""
import csv
import math
import os
import time

from src.navegacion.conmutacion import ENCODERS, IMU
from src.navegacion.odometria import diferencia_angular

# Se guarda un punto cada 5 cm de avance o cada 10° de giro
DISTANCIA_MINIMA_M = 0.05
GIRO_MINIMO_GRADOS = 10.0

COLUMNAS = ["t", "x", "y", "theta", "distancia", "m1", "m2", "m3", "m4", "yaw", "estado", "fuente"]


class RegistroTrayectoria:
    """Guarda las poses de la mision en memoria y en registros/trayectoria_AAAAMMDD-HHMMSS.csv."""

    def __init__(self, carpeta="registros"):
        os.makedirs(carpeta, exist_ok=True)
        self.ruta = os.path.join(carpeta, time.strftime("trayectoria_%Y%m%d-%H%M%S.csv"))
        # buffering=1: cada fila se escribe al completarse, para no perder datos si el programa se detiene de golpe
        self.archivo = open(self.ruta, "w", newline="", buffering=1)
        self.escritor = csv.writer(self.archivo)
        self.escritor.writerow(COLUMNAS)
        self.puntos = []  # (t, x, y, theta) de los puntos que sigue el retorno al origen
        self.inicio = time.monotonic()
        self._ultimo = None                # (x, y, theta) del ultimo punto guardado en el CSV
        self._ultimo_provisional = False   # True si ese punto vino de la IMU

    def agregar(self, x, y, theta, distancia, cuentas, yaw, estado="", fuente=ENCODERS):
        """Guarda la pose si es la primera o si el vehiculo avanzo o giro lo suficiente
        desde el ultimo punto guardado. Regresa True si la guardo.

        - estado: estado del vehiculo; separa la ida del regreso.
        - fuente: ENCODERS o IMU. Los puntos con IMU son provisionales (movimiento externo):
          se escriben en el CSV pero no se agregan a 'puntos'. Asi, la ruta de regreso une
          en linea recta el punto donde dejaron el vehiculo con el punto donde lo levantaron.
        """
        if self.archivo.closed:
            return False

        provisional = fuente == IMU
        # El primer punto de un movimiento externo y el primero despues de el se guardan siempre
        cambio_de_fuente = provisional != self._ultimo_provisional
        if self._ultimo is not None and not cambio_de_fuente:
            x_ultimo, y_ultimo, theta_ultimo = self._ultimo
            avance = math.hypot(x - x_ultimo, y - y_ultimo)
            giro = abs(diferencia_angular(theta, theta_ultimo))
            if avance < DISTANCIA_MINIMA_M and giro < GIRO_MINIMO_GRADOS:
                return False

        t = time.monotonic() - self.inicio
        self._ultimo, self._ultimo_provisional = (x, y, theta), provisional
        if not provisional:
            self.puntos.append((t, x, y, theta))
        self.escritor.writerow([f"{t:.3f}", f"{x:.4f}", f"{y:.4f}", f"{theta:.2f}",
                                f"{distancia:.4f}", *cuentas, f"{yaw:.2f}", estado, fuente])
        return True

    def cerrar(self):
        """Cierra el CSV."""
        self.archivo.close()

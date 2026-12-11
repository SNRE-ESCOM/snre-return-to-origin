"""Confirmacion de objetos y registro de su ubicacion"""
import csv
import math
import os
import time
from collections import namedtuple

FRECUENCIA_MAXIMA_HZ = 5           # cuadros analizados por segundo, como maximo
CUADROS_PARA_CONFIRMAR = 3
CUADROS_FUERA_DE_VISTA = 5
CAMPO_VISION_SENSOR_GRADOS = 62.2  # horizontal, RPi Camera v2

COLUMNAS = ["t", "clase", "confianza", "x", "y", "theta", "angulo", "estado"]
Objeto = namedtuple("Objeto", COLUMNAS)


def mejores_por_clase(clases, confianzas, centros_x, nombres, conf_minima, conf_por_clase):
    """Caja con mas confianza de cada clase que pasa su umbral: {nombre: (confianza, centro_x)}."""
    mejores = {}
    for clase, confianza, centro_x in zip(clases, confianzas, centros_x):
        clase = int(clase)
        if confianza < conf_por_clase.get(clase, conf_minima):
            continue
        nombre = nombres.get(clase, f"clase_{clase}")
        if nombre not in mejores or confianza > mejores[nombre][0]:
            mejores[nombre] = (confianza, centro_x)
    return mejores


def campo_vision_efectivo(ancho_recorte, ancho_sensor, campo_sensor=CAMPO_VISION_SENSOR_GRADOS):
    """Campo de vision horizontal, en grados, cuando la camara usa solo una parte del sensor."""
    mitad = math.tan(math.radians(campo_sensor) / 2) * ancho_recorte / ancho_sensor
    return math.degrees(2 * math.atan(mitad))


def angulo_horizontal(centro_x, campo_vision):
    """Angulo del objeto respecto al frente, en grados: 0 al centro y positivo a la izquierda."""
    tangente = (0.5 - centro_x) * 2 * math.tan(math.radians(campo_vision) / 2)
    return math.degrees(math.atan(tangente))


class ConfirmadorDeObjetos:
    """Confirma una clase cuando aparece en varios cuadros seguidos.

    Si una clase confirmada no se ve por varios cuadros, se puede volver a confirmar.
    """

    def __init__(self):
        self.seguidos = {}        # cuadros seguidos en que aparece cada clase
        self.confirmadas = set()
        self.sin_ver = {}         # cuadros seguidos sin ver cada clase confirmada

    def actualizar(self, clases_del_cuadro):
        """Recibe las clases detectadas en un cuadro y regresa las que se acaban de confirmar."""
        vistas = list(dict.fromkeys(clases_del_cuadro))

        for clase in list(self.seguidos):
            if clase not in vistas:
                del self.seguidos[clase]
        for clase in vistas:
            self.seguidos[clase] = self.seguidos.get(clase, 0) + 1

        for clase in list(self.confirmadas):
            if clase in vistas:
                self.sin_ver[clase] = 0
                continue
            self.sin_ver[clase] += 1
            if self.sin_ver[clase] >= CUADROS_FUERA_DE_VISTA:
                self.confirmadas.remove(clase)
                del self.sin_ver[clase]

        confirmadas_ahora = []
        for clase in vistas:
            if clase not in self.confirmadas and self.seguidos[clase] >= CUADROS_PARA_CONFIRMAR:
                self.confirmadas.add(clase)
                self.sin_ver[clase] = 0
                confirmadas_ahora.append(clase)
        return confirmadas_ahora


class RegistroObjetos:
    """Guarda cada objeto confirmado en memoria y en registros/objetos_*.csv."""

    def __init__(self, carpeta="registros"):
        os.makedirs(carpeta, exist_ok=True)
        self.ruta = os.path.join(carpeta, time.strftime("objetos_%Y%m%d-%H%M%S.csv"))
        self.archivo = open(self.ruta, "w", newline="", buffering=1)
        self.escritor = csv.writer(self.archivo)
        self.escritor.writerow(COLUMNAS)
        self.objetos = []
        self.inicio = time.monotonic()

    def agregar(self, clase, confianza, x, y, theta, angulo, estado=""):
        """Guarda un objeto con la pose del vehiculo; regresa False si el CSV ya se cerro."""
        if self.archivo.closed:
            return False

        t = time.monotonic() - self.inicio
        self.objetos.append(Objeto(t, clase, confianza, x, y, theta, angulo, estado))
        self.escritor.writerow([f"{t:.3f}", clase, f"{confianza:.2f}", f"{x:.4f}", f"{y:.4f}",
                                f"{theta:.2f}", f"{angulo:.1f}", estado])
        return True

    def cerrar(self):
        self.archivo.close()

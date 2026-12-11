"""IMU BNO085 conectada por I2C: orientacion, aceleracion lineal y giroscopio."""
import time
import board
import math
from adafruit_bno08x import (
    BNO_REPORT_GAME_ROTATION_VECTOR,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_LINEAR_ACCELERATION,
    BNO_REPORT_ROTATION_VECTOR,
    BNO_REPORT_STABILITY_CLASSIFIER,
)
from adafruit_bno08x.i2c import BNO08X_I2C

# Reporte de orientacion:
# - True: rotation vector, magnetometro.
# - False: game rotation vector, sin magnetometro (giroscopio/acelerometro). 
USAR_MAGNETOMETRO = True

ESPERA_PRIMER_REPORTE_S = 1.0  # tiempo maximo para recibir la primera orientacion al iniciar

def cuaternion(sensor):
    """Cuaternion (i, j, k, real) del reporte de orientacion activo."""
    if USAR_MAGNETOMETRO:
        return sensor.quaternion
    return sensor.game_quaternion

class IMU:
    def __init__(self):
        self.sensor = None
        # Con el game rotation vector, el yaw del sensor vuelve a 0 cada vez que se reinicia.
        # Para que el yaw entregado sea continuo, se le suma un ajuste que se calcula con la
        # primera lectura despues del reinicio.
        self.ultimo_yaw = None     # ultimo yaw entregado, en grados
        self.ajuste_yaw = 0.0      # grados que se suman al yaw del sensor
        self.empatar_yaw = False   # la siguiente lectura continua desde ultimo_yaw
        self.iniciar()

    def iniciar(self):
        """Inicia el sensor y activa los reportes.

        Mientras no termina, self.sensor es None y lectura() regresa None.
        """
        self.sensor = None
        sensor = BNO08X_I2C(board.I2C(), address=0x4b)

        # Orientacion y aceleracion lineal cada 20 ms (50 Hz), el periodo de tareaImu
        orientacion = BNO_REPORT_ROTATION_VECTOR if USAR_MAGNETOMETRO else BNO_REPORT_GAME_ROTATION_VECTOR
        sensor.enable_feature(orientacion, report_interval=20000)
        sensor.enable_feature(BNO_REPORT_LINEAR_ACCELERATION, report_interval=20000)
        sensor.enable_feature(BNO_REPORT_GYROSCOPE)
        sensor.enable_feature(BNO_REPORT_STABILITY_CLASSIFIER)

        # Hasta que llega el primer reporte, la libreria regresa (0, 0, 0, 0)
        limite = time.monotonic() + ESPERA_PRIMER_REPORTE_S
        while not any(cuaternion(sensor)):
            if time.monotonic() > limite:
                raise RuntimeError("La IMU no envio la orientacion")
            time.sleep(0.01)
        self.sensor = sensor

    def reiniciar(self):
        """Reinicia el sensor manteniendo el yaw continuo.

        La primera lectura despues del reinicio continua desde el ultimo yaw. Lo que gire
        el vehiculo durante el reinicio no se mide.
        """
        self.empatar_yaw = True
        self.iniciar()

    def cuaterniones_a_euler(self, i, j, k, real):
        """Convierte un cuaternion a (yaw, pitch, roll) en grados, con el yaw de 0 a 360."""
        # Roll (inclinacion lateral)
        sinr_cosp = 2 * (real * i + j * k)
        cosr_cosp = 1 - 2 * (i * i + j * j)
        roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

        # Pitch (inclinacion frontal o trasera)
        sinp = 2 * (real * j - k * i)
        if abs(sinp) >= 1:
            pitch = math.degrees(math.copysign(math.pi / 2, sinp))
        else:
            pitch = math.degrees(math.asin(sinp))

        # Yaw (giro alrededor del eje Z)
        siny_cosp = 2 * (real * k + i * j)
        cosy_cosp = 1 - 2 * (j * j + k * k)
        yaw = math.degrees(math.atan2(siny_cosp, cosy_cosp))

        # Yaw de 0 a 360 grados
        if yaw < 0:
            yaw += 360

        return yaw, pitch, roll

    def continuar_yaw(self, yaw):
        """Yaw del sensor mas el ajuste que lo mantiene continuo tras un reinicio, de 0 a 360."""
        if self.empatar_yaw and self.ultimo_yaw is not None:
            self.ajuste_yaw = self.ultimo_yaw - yaw
        self.empatar_yaw = False
        self.ultimo_yaw = (yaw + self.ajuste_yaw) % 360
        return self.ultimo_yaw

    def lectura(self):
        """Lee la IMU.

        Regresa (yaw, pitch, roll, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z,
        estado_estabilidad), con los angulos en grados, la aceleracion lineal en m/s2 y el
        giroscopio en rad/s, o None si la lectura falla.
        """
        try:
            # Orientacion en grados
            yaw, pitch, roll = self.cuaterniones_a_euler(*cuaternion(self.sensor))
            yaw = self.continuar_yaw(yaw)

            # Aceleracion lineal en m/s2, sin la gravedad
            accel_x, accel_y, accel_z = self.sensor.linear_acceleration

            # Giroscopio en rad/s
            gyro_x, gyro_y, gyro_z = self.sensor.gyro

            # Estado de estabilidad (en reposo o en movimiento)
            estado_estabilidad = self.sensor.stability_classification

            return yaw, pitch, roll, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, estado_estabilidad

        except Exception:
            return None

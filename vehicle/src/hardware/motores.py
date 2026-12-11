"""Controlador de motores Yahboom por puerto serie."""
import time
import serial


class Motores:
    # Hora (time.monotonic) del ultimo comando de movimiento.
    ultimo_movimiento = 0.0

    def __init__(self):
        # Datos que reporta la placa: 0 ninguno, 1 cuentas acumuladas de los encoders ($MAll),
        # 2 cuentas en tiempo real ($MTEP), 3 velocidad de cada motor en mm/s ($MSPD)
        self.UPLOAD_DATA = 1

        # Tipo de motor: 1 motor 520, 2 motor 310, 3 motor TT con disco de encoder,
        # 4 motor TT DC con reductor, 5 motor 520 en L
        self.MOTOR_TYPE = 5

        self.ser = serial.Serial(
            port='/dev/ttyUSB0',
            baudrate=115200,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            bytesize=serial.EIGHTBITS,
            timeout=1  # segundos
        )

    def setup(self):
        """Configura los datos que reporta la placa y los parametros de los motores."""
        print("espere, configurando motores...")
        self.send_upload_command(self.UPLOAD_DATA)
        time.sleep(0.2)

        self.set_motor_parameter(self.MOTOR_TYPE)
        time.sleep(0.2)
        print("motores configurados")

    def send_data(self, data):
        """Envia un comando y espera 10 ms a que se transmita."""
        self.ser.write(data.encode())
        time.sleep(0.01)

    def receive_data(self):
        """Regresa un mensaje completo ("$...#") o None si no hay datos.

        Lee solo hasta el primer "#"; lo que llegue despues queda en el buffer del puerto
        para la siguiente llamada.
        """
        if self.ser.in_waiting == 0:
            return None

        recv_buffer = self.ser.read_until(b"#").decode(errors="replace")

        # Si se agota el timeout sin recibir "#", el mensaje esta incompleto
        if not recv_buffer.endswith("#"):
            return None

        return recv_buffer

    def leer_encoders(self):
        """Regresa las cuentas acumuladas [m1, m2, m3, m4] del siguiente mensaje de la placa.

        Regresa None si el mensaje no es un reporte $MAll valido o si se agota el timeout
        del puerto (1 s). Bloquea mientras espera.
        """
        mensaje = self.ser.read_until(b"#").decode(errors="replace").strip()
        if not (mensaje.startswith("$MAll:") and mensaje.endswith("#")):
            return None

        try:
            cuentas = [int(valor) for valor in mensaje[6:-1].split(",")]
        except ValueError:
            return None

        return cuentas if len(cuentas) == 4 else None

    def set_motor_type(self, data):
        """Configura el tipo de motor."""
        TYPE = data
        self.send_data("$mtype:{}#".format(TYPE))

    def set_motor_deadzone(self, data):
        """Configura la zona muerta de los motores."""
        DZ = data
        self.send_data("$deadzone:{}#".format(DZ))

    def set_pluse_line(self, data):
        """Configura el numero de lineas del encoder."""
        LINE = data
        self.send_data("$mline:{}#".format(LINE))

    def set_pluse_phase(self, data):
        """Configura la relacion de reduccion."""
        PHASE = data
        self.send_data("$mphase:{}#".format(PHASE))

    def set_wheel_dis(self, data):
        """Configura el diametro de la rueda en mm."""
        WHEEL = data
        self.send_data("$wdiameter:{}#".format(WHEEL))

    def control_speed(self, m1, m2, m3, m4):
        """Fija la velocidad de cada motor en mm/s."""
        if m1 or m2 or m3 or m4:
            self.ultimo_movimiento = time.monotonic()
        self.send_data("$spd:{},{},{},{}#".format(m1, m2, m3, m4))

    def control_pwm(self, m1, m2, m3, m4):
        """Fija el PWM de cada motor."""
        if m1 or m2 or m3 or m4:
            self.ultimo_movimiento = time.monotonic()
        self.send_data("$pwm:{},{},{},{}#".format(m1, m2, m3, m4))

    def detener(self):
        """Detiene los motores con PWM 0.

        Con $spd:0,0,0,0# el control de velocidad de la placa sigue corrigiendo con el error
        acumulado. Con PWM 0 los motores se detienen y el siguiente $spd empieza sin ese error.
        """
        self.control_pwm(0, 0, 0, 0)

    def parse_data(self, data):
        """Convierte un reporte $MAll, $MTEP o $MSPD en el texto "M1:valor, M2:valor, ..."."""
        data = data.strip()

        if data.startswith("$MAll:"):
            values_str = data[6:-1]  # sin "$MAll:" ni "#"
            values = list(map(int, values_str.split(',')))
            parsed = ', '.join([f"M{i+1}:{value}" for i, value in enumerate(values)])
            return parsed
        elif data.startswith("$MTEP:"):
            values_str = data[6:-1]
            values = list(map(int, values_str.split(',')))
            parsed = ', '.join([f"M{i+1}:{value}" for i, value in enumerate(values)])
            return parsed
        elif data.startswith("$MSPD:"):
            values_str = data[6:-1]
            values = [float(value) if '.' in value else int(value) for value in values_str.split(',')]
            parsed = ', '.join([f"M{i+1}:{value}" for i, value in enumerate(values)])
            return parsed

    def send_upload_command(self, mode):
        """Elige los datos que reporta la placa (ver UPLOAD_DATA)."""
        if mode == 0:
            self.send_data("$upload:0,0,0#")
        elif mode == 1:
            self.send_data("$upload:1,0,0#")
        elif mode == 2:
            self.send_data("$upload:0,1,0#")
        elif mode == 3:
            self.send_data("$upload:0,0,1#")

    def set_motor_parameter(self,MOTOR_TYPE):
        """Envia a la placa la configuracion del tipo de motor.

        Incluye la reduccion, las lineas del encoder, el diametro de la rueda y la zona muerta.
        """

        if MOTOR_TYPE == 1:
            self.set_motor_type(1)
            time.sleep(0.1)
            self.set_pluse_phase(30)
            time.sleep(0.1)
            self.set_pluse_line(11)
            time.sleep(0.1)
            self.set_wheel_dis(67.00)
            time.sleep(0.1)
            self.set_motor_deadzone(1600)
            time.sleep(0.1)

        elif MOTOR_TYPE == 2:
            self.set_motor_type(2)
            time.sleep(0.1)
            self.set_pluse_phase(20)
            time.sleep(0.1)
            self.set_pluse_line(13)
            time.sleep(0.1)
            self.set_wheel_dis(48.00)
            time.sleep(0.1)
            self.set_motor_deadzone(1300)
            time.sleep(0.1)

        elif MOTOR_TYPE == 3:
            self.set_motor_type(3)
            time.sleep(0.1)
            self.set_pluse_phase(45)
            time.sleep(0.1)
            self.set_pluse_line(13)
            time.sleep(0.1)
            self.set_wheel_dis(68.00)
            time.sleep(0.1)
            self.set_motor_deadzone(1250)
            time.sleep(0.1)

        elif MOTOR_TYPE == 4:
            self.set_motor_type(4)
            time.sleep(0.1)
            self.set_pluse_phase(48)
            time.sleep(0.1)
            self.set_motor_deadzone(1000)
            time.sleep(0.1)

        elif MOTOR_TYPE == 5:
            # Motores del vehiculo: reduccion 40, encoder de 11 lineas y rueda de 65 mm
            self.set_motor_type(1)
            time.sleep(0.1)
            self.set_pluse_phase(40)
            time.sleep(0.1)
            self.set_pluse_line(11)
            time.sleep(0.1)
            self.set_wheel_dis(65.00)
            time.sleep(0.1)
            self.set_motor_deadzone(1600)
            time.sleep(0.1)

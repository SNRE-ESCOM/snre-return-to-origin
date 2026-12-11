"""Programa principal del SNRE.

Lanza un hilo por cada componente o tarea (IMU, odometria, motores, dashboard, mapa y
deteccion de objetos) y lee la radio en el hilo principal. Los hilos comparten el estado
con variables globales.

Ejecucion en la Raspberry Pi, desde la raiz del repositorio:

    source venv/bin/activate
    python3 main.py
"""
import time
import threading
import math
import multiprocessing
import queue
import pygame
import serial
from src.hardware.nrf24 import RadioReceptor
from src.hardware.oled import PantallaOLED
from src.hardware.imu import IMU
from src.telemetria.rich_display import RichDisplay
from src.hardware.motores import Motores
from src.navegacion import conmutacion, odometria, retorno, rumbo
from src.navegacion.trayectoria import RegistroTrayectoria
from src.ia import deteccion
from src.ia.Detector_objetos import ejecutar_detector

# Datos de la radio y de la IMU
val_x, val_y, btn1, btn2 = 0, 0, 0, 0
yaw, pitch, roll = 0, 0, 0
accel_x, accel_y, accel_z = 0, 0, 0
gyro_x, gyro_y, gyro_z = 0, 0, 0
estado_estabilidad = ""

# Pose del vehiculo (la actualiza tareaOdometria)
posicion_x = 0.0                # m desde el origen de la mision
posicion_y = 0.0        
theta = 0.0                     # grados respecto al rumbo inicial, sentido antihorario
orientacion_inicial = 0.0       # yaw de la IMU al iniciar la mision
distancia_total = 0.0           # m recorridos
velocidad = 0.0                 # m/s, negativa en reversa
imu_lista = threading.Event()   # se activa con la primera lectura valida de la IMU
registro = None                 # RegistroTrayectoria de la mision

# Conmutacion de sensores: durante un movimiento externo la posicion sale de la IMU
conmutador = None                   # ConmutadorDeSensores
fuente_pose = conmutacion.ENCODERS  # fuente de la posicion en el ultimo paso de la odometria
ultimo_giro_ruedas = 0.0            # hora del ultimo reporte $MAll con alguna rueda girando
posicion_al_pausar = (0.0, 0.0)     # posicion al pausar el retorno por un movimiento externo

# Maquina de estados del vehiculo (la lleva tareaMotores)
TELEOPERACION = "TELEOPERACION"
RETORNO = "RETORNO"
DETENIDO = "DETENIDO"
estado = TELEOPERACION
detalle_estado = ""         # causa del retorno o motivo de la detencion
pausa_retorno = ""          # motivo de la pausa del retorno ("" si no esta en pausa)
MOVIMIENTO_EXTERNO = "movimiento externo"
seguidor = None             # SeguidorDeRuta del retorno en curso
control_rumbo = rumbo.ControladorDeRumbo()  # control de rumbo de la teleoperacion
apagando = threading.Event()  # indica a tareaMotores que detenga los motores y termine

# Tiempos en segundos de time.monotonic()
ultimo_comando_recibido = 0.0  # ultimo paquete de la estacion
ultima_actividad = 0.0         # ultimo paquete con el joystick fuera del centro o un boton presionado
ultima_lectura_imu = 0.0       # ultima lectura valida de la IMU
ultima_lectura_encoders = 0.0  # ultimo reporte $MAll de la placa de motores
arranque = 0.0                 # inicio de los hilos

# Deteccion de objetos (proceso aparte)
detector = None                # multiprocessing.Process del detector
cola_detector = None           # mensajes del detector
fin_detector = None            # multiprocessing.Event para detener el detector
estado_detector = "iniciando"  # "cargando modelo", "activo", "error: ..."
cuadros_por_segundo = 0.0      # cuadros recibidos del detector por segundo
latencia_detector = 0.0        # s desde la captura de un cuadro hasta que llega a main.py
vistos = {}                    # ultimo cuadro: {clase: (confianza, cuadros seguidos, confirmada)}
registro_objetos = None        # RegistroObjetos de la mision

start = time.time()

radio = RadioReceptor()
#oled = PantallaOLED()
imu = IMU()
interfaz = RichDisplay()
motores = Motores()

def inicializar():
    """Inicia la radio, los motores y el dashboard."""
    print("Iniciando sistemas...\n")
    while not radio.setup():
        print("ERROR: El hardware nRF24 no responde.")
        time.sleep(1)

    print("--- Receptor nRF24 Iniciado ---\n")

    motores.setup()

    #oled.setup()
    print("OLED iniciado\n")
    time.sleep(.5)
    
    interfaz.setup()
    # El dashboard ocupa toda la terminal: no se debe usar print() despues

VELOCIDAD_MOTORES = 400       # mm/s en teleoperacion
PARO_SIN_PAQUETES_S = 0.16    # sin paquetes durante este tiempo se detienen los motores

# Zona muerta del joystick (lecturas de 0 a 1023, centro en 512)
JOYSTICK_BAJO = 300
JOYSTICK_ALTO = 800

def operador_activo():
    """True si el ultimo paquete trae el joystick fuera de la zona muerta o un boton presionado."""
    return (val_x > JOYSTICK_ALTO or val_x < JOYSTICK_BAJO or
            val_y > JOYSTICK_ALTO or val_y < JOYSTICK_BAJO or btn1 or btn2)

def vehiculo_en_reposo(ahora):
    """True si no hay comandos de movimiento y las ruedas estan quietas."""
    return ahora - max(motores.ultimo_movimiento, ultimo_giro_ruedas) > conmutacion.TIEMPO_EN_REPOSO_S

def mandar_lados(izquierda, derecha):
    """Manda la velocidad de cada lado en mm/s: M1 y M2 a la izquierda, M3 y M4 a la derecha."""
    # La placa recibe enteros
    izquierda, derecha = round(izquierda), round(derecha)
    if izquierda == derecha == 0:
        motores.detener()
    else:
        motores.control_speed(izquierda, izquierda, derecha, derecha)

def avanzar_recto(velocidad, ahora):
    """Avanza (velocidad > 0) o retrocede en linea recta con el control de rumbo.

    Sin lecturas recientes de la IMU o durante un movimiento externo, los dos lados
    reciben la misma velocidad.
    """
    rumbo_confiable = (ahora - ultima_lectura_imu <= retorno.TIEMPO_MAXIMO_SIN_IMU_S
                       and fuente_pose != conmutacion.IMU)
    if rumbo_confiable:
        # Rumbo de la IMU, mas reciente que theta de la odometria
        theta_imu = odometria.diferencia_angular(yaw, orientacion_inicial)
        izquierda, derecha = control_rumbo.mantener_rumbo(velocidad, theta_imu, gyro_z, ahora)
    else:
        control_rumbo.reiniciar()
        izquierda, derecha = velocidad, velocidad
    mandar_lados(izquierda, derecha)



def teleoperar(ahora):
    """Mueve los motores segun el joystick.

    Detiene los motores si no llegan paquetes. Al avanzar o retroceder usa el control de
    rumbo; al girar o detenerse termina el tramo recto.
    """
    if ahora - ultimo_comando_recibido > PARO_SIN_PAQUETES_S:
        control_rumbo.reiniciar()
        motores.detener()
    elif val_y > JOYSTICK_ALTO:
        avanzar_recto(VELOCIDAD_MOTORES, ahora)
    elif val_y < JOYSTICK_BAJO:
        avanzar_recto(-VELOCIDAD_MOTORES, ahora)
    elif val_x > JOYSTICK_ALTO:
        control_rumbo.reiniciar()
        mandar_lados(VELOCIDAD_MOTORES / 4, -VELOCIDAD_MOTORES / 4)  # gira a la derecha
    elif val_x < JOYSTICK_BAJO:
        control_rumbo.reiniciar()
        mandar_lados(-VELOCIDAD_MOTORES / 4, VELOCIDAD_MOTORES / 4)  # gira a la izquierda
    else:
        control_rumbo.reiniciar()
        motores.detener()

def iniciar_retorno(causa, ahora):
    """Calcula la ruta de regreso con la trayectoria registrada y empieza a seguirla."""
    global estado, detalle_estado, pausa_retorno, seguidor
    if registro is None:
        # Sin trayectoria registrada no hay ruta de regreso
        estado, detalle_estado = DETENIDO, "sin trayectoria"
        return

    # Copia de la lista: tareaOdometria sigue agregando puntos
    puntos = [(x, y) for _, x, y, _ in list(registro.puntos)]
    seguidor = retorno.SeguidorDeRuta(retorno.ruta_de_retorno(puntos), ahora)
    estado, detalle_estado, pausa_retorno = RETORNO, causa, ""

def conducir_retorno(ahora):
    """Ejecuta un paso del retorno al origen con la pose actual."""
    global estado, detalle_estado, pausa_retorno, gyro_z, posicion_al_pausar
    pausa_anterior = pausa_retorno

    # El retorno se pausa si la IMU o los encoders dejan de responder, o mientras alguien carga el vehiculo
    if ahora - ultima_lectura_imu > retorno.TIEMPO_MAXIMO_SIN_IMU_S:
        pausa_retorno = "sin IMU"
    elif ahora - ultima_lectura_encoders > retorno.TIEMPO_MAXIMO_SIN_ENCODERS_S:
        pausa_retorno = "sin encoders"
    elif fuente_pose == conmutacion.IMU:
        pausa_retorno = MOVIMIENTO_EXTERNO
    else:
        pausa_retorno = ""

    if pausa_retorno == MOVIMIENTO_EXTERNO and pausa_anterior != MOVIMIENTO_EXTERNO:
        posicion_al_pausar = (posicion_x, posicion_y)
    elif pausa_anterior == MOVIMIENTO_EXTERNO and pausa_retorno != MOVIMIENTO_EXTERNO:
        # Si al terminar el movimiento externo el vehiculo quedo en otro lugar, el avance
        # hacia el punto se mide desde ahi
        movido = math.hypot(posicion_x - posicion_al_pausar[0], posicion_y - posicion_al_pausar[1])
        if movido > retorno.PROGRESO_MINIMO_M:
            seguidor.reanudar(ahora)

    if pausa_retorno:
        izquierda, derecha = 0, 0
    else:
        # Rumbo de la IMU, mas reciente que theta de la odometria
        theta_imu = odometria.diferencia_angular(yaw, orientacion_inicial)
        izquierda, derecha = seguidor.velocidades(posicion_x, posicion_y, theta_imu, gyro_z, ahora)

    if seguidor.terminado():
        estado, detalle_estado = DETENIDO, "llego al origen"
    elif seguidor.atorado(ahora):
        # Incluye una pausa que no termina
        estado, detalle_estado = DETENIDO, "sin avance"
        izquierda, derecha = 0, 0

    mandar_lados(izquierda, derecha)

def actualizar_estado(ahora):
    """Cambia entre teleoperacion, retorno al origen y detenido."""
    global estado, detalle_estado, seguidor
    if estado == TELEOPERACION:
        # Antes del primer paquete, el tiempo sin señal se cuenta desde el arranque
        causa = retorno.causa_de_retorno(ahora, max(ultimo_comando_recibido, arranque), ultima_actividad)
        if causa is not None:
            iniciar_retorno(causa, ahora)
    elif ahora - ultima_actividad <= PARO_SIN_PAQUETES_S:
        # El operador movio el joystick o presiono un boton: recupera el control
        estado, detalle_estado, seguidor = TELEOPERACION, "", None

def tareaMotores():
    """Hilo de la maquina de estados. Es el unico que manda comandos a los motores."""
    while not apagando.is_set():
        ahora = time.monotonic()
        actualizar_estado(ahora)
        
        if estado == TELEOPERACION:
            teleoperar(ahora)
        elif estado == RETORNO:
            conducir_retorno(ahora)
        else:
            motores.detener()

        time.sleep(0.016)

    # La placa mantiene la ultima velocidad que recibe
    motores.control_speed(0, 0, 0, 0)

def tareaPantalla():
    """Hilo que actualiza la OLED."""
    while True:
        oled.actualizar_datos(val_x, val_y, btn1, btn2)
        time.sleep(0.2)

def tareaImu():
    """Hilo que lee la IMU y pasa cada lectura a la conmutacion de sensores."""
    global yaw, pitch, roll, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, estado_estabilidad, ultima_lectura_imu
    while True:
        try:
            yaw, pitch, roll, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, estado_estabilidad = imu.lectura()
            ultima_lectura_imu = time.monotonic()
            imu_lista.set()
        except Exception:
            # Si la lectura falla se reinicia la IMU; si el reinicio tambien falla, se
            # vuelve a intentar en el siguiente ciclo
            try:
                imu.reiniciar()
            except Exception:
                pass
        else:
            actualizar_conmutador(ultima_lectura_imu)
        time.sleep(0.02)

def actualizar_conmutador(ahora):
    """Pasa la ultima lectura de la IMU al conmutador de sensores."""
    if conmutador is None:
        return  
    try:
        conmutador.actualizar(ahora, odometria.diferencia_angular(yaw, orientacion_inicial),
                              (accel_x, accel_y, accel_z), math.hypot(gyro_x, gyro_y, gyro_z),
                              velocidad, vehiculo_en_reposo(ahora))
    except Exception:
        # Un error aqui no debe detener la lectura de la IMU
        pass

def tareaOdometria():
    """Hilo que calcula la pose (x, y, theta) con los encoders y el rumbo de la IMU.

    Es el unico hilo que lee el puerto serie de los motores.
    """
    global posicion_x, posicion_y, theta, distancia_total, velocidad, orientacion_inicial, registro
    global ultima_lectura_encoders, conmutador, fuente_pose, ultimo_giro_ruedas

    # La mision empieza con la primera lectura valida de la IMU y de los encoders
    imu_lista.wait()
    orientacion_inicial = yaw
    cuentas_anteriores = None
    tiempo_anterior = 0.0
    desplazamiento_anterior = (0.0, 0.0)  # desplazamiento del conmutador ya sumado a la posicion

    while True:
        try:
            cuentas = motores.leer_encoders()
        except Exception:
            # Error del puerto serie: se reintenta despues de una pausa
            time.sleep(0.1)
            continue
        if cuentas is None:
            continue

        ahora = time.monotonic()
        ultima_lectura_encoders = ahora
        if cuentas_anteriores is None:
            # Primera lectura: cuentas de referencia en el origen
            cuentas_anteriores, tiempo_anterior = cuentas, ahora
            registro = RegistroTrayectoria()
            registro.agregar(posicion_x, posicion_y, theta, distancia_total, cuentas, yaw, estado)
            conmutador = conmutacion.ConmutadorDeSensores()
            continue

        distancia = odometria.distancia_recorrida(cuentas_anteriores, cuentas)
        if odometria.ruedas_en_movimiento(cuentas_anteriores, cuentas):
            ultimo_giro_ruedas = ahora
        if ahora > tiempo_anterior:
            velocidad = distancia / (ahora - tiempo_anterior)  # velocidad de las ruedas
        cuentas_anteriores, tiempo_anterior = cuentas, ahora

        # Durante un movimiento externo la posicion avanza con el desplazamiento que estima la IMU y no con los encoders
        fuente = conmutador.fuente
        desplazamiento = conmutador.desplazamiento
        if fuente == conmutacion.IMU:
            distancia = 0.0

        theta_actual = odometria.diferencia_angular(yaw, orientacion_inicial)
        x, y = odometria.avanzar(posicion_x, posicion_y, theta, theta_actual, distancia)
        posicion_x = x + desplazamiento[0] - desplazamiento_anterior[0]
        posicion_y = y + desplazamiento[1] - desplazamiento_anterior[1]
        desplazamiento_anterior = desplazamiento
        theta = theta_actual
        distancia_total += abs(distancia)
        fuente_pose = fuente

        registro.agregar(posicion_x, posicion_y, theta, distancia_total, cuentas, yaw, estado, fuente)

def iniciar_detector():
    """Crea el proceso del detector con fork. Se llama antes de lanzar los hilos."""
    global detector, cola_detector, fin_detector
    contexto = multiprocessing.get_context("fork")
    cola_detector = contexto.Queue(maxsize=10)
    fin_detector = contexto.Event()
    detector = contexto.Process(target=ejecutar_detector, args=(cola_detector, fin_detector),
                                name="detector", daemon=True)
    detector.start()

def detener_detector():
    """Detiene el proceso del detector; si no termina en 3 s, lo termina a la fuerza."""
    fin_detector.set()
    detector.join(timeout=3)
    if detector.is_alive():
        detector.kill()

def registrar_objetos(confirmador, objetos):
    """Confirma los objetos de un cuadro y registra la ubicacion de los confirmados."""
    global vistos
    for clase in confirmador.actualizar(objetos):
        confianza, angulo = objetos[clase]
        theta_imu = odometria.diferencia_angular(yaw, orientacion_inicial)
        registro_objetos.agregar(clase, confianza, posicion_x, posicion_y, theta_imu, angulo, estado)

    vistos = {clase: (confianza, confirmador.seguidos.get(clase, 0), clase in confirmador.confirmadas)
              for clase, (confianza, _) in objetos.items()}

def tareaDeteccion():
    """Hilo que recibe los mensajes del detector, actualiza su estado y registra los objetos."""
    global estado_detector, cuadros_por_segundo, latencia_detector
    confirmador = deteccion.ConfirmadorDeObjetos()
    ultimo_cuadro = inicio_conteo = time.monotonic()
    cuadros = 0

    while True:
        try:
            mensaje = cola_detector.get(timeout=1.0)
        except queue.Empty:
            if not detector.is_alive():
                if not estado_detector.startswith("error"):
                    estado_detector = f"detenido (codigo {detector.exitcode})"
            elif estado_detector == "activo" and time.monotonic() - ultimo_cuadro > 2.0:
                estado_detector, cuadros_por_segundo = "sin cuadros", 0.0
            continue

        if mensaje["tipo"] == "estado":
            estado_detector = mensaje["texto"]
            continue

        ahora = time.monotonic()
        estado_detector, latencia_detector, ultimo_cuadro = "activo", ahora - mensaje["t"], ahora
        cuadros += 1
        if ahora - inicio_conteo >= 2.0:
            cuadros_por_segundo = cuadros / (ahora - inicio_conteo)
            cuadros, inicio_conteo = 0, ahora

        try:
            registrar_objetos(confirmador, mensaje["objetos"])
        except Exception:
            pass

def resumen_deteccion():
    """Datos de la deteccion que muestra el dashboard."""
    return {
        "estado": estado_detector,
        "cuadros_por_segundo": cuadros_por_segundo,
        "latencia": latencia_detector,
        "vistos": vistos,
        "cuadros_para_confirmar": deteccion.CUADROS_PARA_CONFIRMAR,
        "objetos": list(registro_objetos.objetos) if registro_objetos is not None else [],
    }

def texto_estado():
    """Estado para el dashboard"""
    seguidor_actual = seguidor  # copia local
    control_actual = None       # control de rumbo en uso, si avanza en linea recta
    if estado == RETORNO and seguidor_actual is not None:
        if seguidor_actual.girando:
            fase = "girando"
        elif seguidor_actual.esperando:
            fase = "esperando"  # pausa despues de girar
        else:
            fase = "avanzando"
        total = len(seguidor_actual.ruta)
        punto = min(seguidor_actual.indice + 1, total)
        texto = f"RETORNO ({detalle_estado}) {fase}, punto {punto}/{total}"
        if pausa_retorno:
            texto += f", en pausa: {pausa_retorno}"
        elif fase == "avanzando":
            control_actual = seguidor_actual.rumbo
    elif estado == DETENIDO:
        texto = f"DETENIDO ({detalle_estado})"
    else:
        texto = estado
        if control_rumbo.objetivo is not None:
            control_actual = control_rumbo

    if control_actual is not None:
        texto += (f" | rumbo: correccion {control_actual.correccion_actual:+.0f} mm/s "
                  f"(integral {control_actual.integral:+.0f})")

    if fuente_pose == conmutacion.IMU:
        # Movimiento externo
        segundos = time.monotonic() - conmutador.inicio
        texto += f" | posicion con la IMU ({segundos:.0f} s)"
    return texto

def tareaInterfaz():
    """Hilo que actualiza el dashboard de la terminal"""
    while True:
        try:
            interfaz.actualizar_dashboard(
                val_x, val_y, btn1, btn2,
                yaw, pitch, roll,
                accel_x, accel_y, accel_z,
                gyro_x, gyro_y, gyro_z,
                posicion_x, posicion_y, theta, distancia_total, velocidad,
                texto_estado(), time.monotonic() - max(ultimo_comando_recibido, arranque),
                (time.time() - start), resumen_deteccion()
            )
        except Exception as e:
            # Si falla, se reinicia la interfaz
            interfaz.setup()
        time.sleep(0.1)

def tareaMapa():
    """Hilo que dibuja el mapa 2D con pygame: pose, trayectoria, ruta de regreso y objetos."""
    pygame.init()
    ANCHO_PANTALLA = 600
    ALTO_PANTALLA = 600

    # Sin monitor no se puede abrir la ventana y el hilo termina
    try:
        pantalla = pygame.display.set_mode((ANCHO_PANTALLA, ALTO_PANTALLA))
        pygame.display.set_caption("Trayectoria 2D")
    except pygame.error:
        return
        
    ANCHO_MAPA_M = 18.0  # el mapa abarca 18 x 18 m con el origen al centro
    PIXELES_POR_METRO = ANCHO_PANTALLA / ANCHO_MAPA_M
    TAMANO_CUADRO_M = 0.5  # cuadricula de 50 x 50 cm
    CENTRO_X = ANCHO_PANTALLA // 2
    CENTRO_Y = ALTO_PANTALLA // 2
    NARANJA = (255, 150, 0)
    MAGENTA = (255, 0, 255)

    def a_pixeles(x_m, y_m):
        # La Y de la pantalla crece hacia abajo, por eso se resta
        return CENTRO_X + round(x_m * PIXELES_POR_METRO), CENTRO_Y - round(y_m * PIXELES_POR_METRO)
    
    reloj = pygame.time.Clock()
    fuente = pygame.font.SysFont("Consolas", 18)
    
    ejecutando_mapa = True
    while ejecutando_mapa:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                ejecutando_mapa = False
                
        px_x, px_y = a_pixeles(posicion_x, posicion_y)
        
        pantalla.fill((10, 10, 15))
        
        # Cuadricula y ejes
        color_lineas = (40, 40, 40)
        color_ejes = (100, 100, 100)
        paso_px = TAMANO_CUADRO_M * PIXELES_POR_METRO
        lineas = int(max(CENTRO_X, CENTRO_Y) / paso_px) + 1
        for k in range(-lineas, lineas + 1):
            desplazamiento = round(k * paso_px)
            pygame.draw.line(pantalla, color_lineas, (CENTRO_X + desplazamiento, 0), (CENTRO_X + desplazamiento, ALTO_PANTALLA))
            pygame.draw.line(pantalla, color_lineas, (0, CENTRO_Y + desplazamiento), (ANCHO_PANTALLA, CENTRO_Y + desplazamiento))
        pygame.draw.line(pantalla, color_ejes, (CENTRO_X, 0), (CENTRO_X, ALTO_PANTALLA), 2)
        pygame.draw.line(pantalla, color_ejes, (0, CENTRO_Y), (ANCHO_PANTALLA, CENTRO_Y), 2)

        # Trayectoria registrada hasta la posicion actual
        if registro is not None:
            puntos_px = [a_pixeles(x_m, y_m) for _, x_m, y_m, _ in list(registro.puntos)]
            puntos_px.append((px_x, px_y))
            if len(puntos_px) >= 2:
                pygame.draw.lines(pantalla, (0, 150, 255), False, puntos_px, 2)

        # Durante el retorno: ruta pendiente y punto objetivo
        seguidor_actual = seguidor
        if estado == RETORNO and seguidor_actual is not None:
            pendientes = [a_pixeles(x_m, y_m) for x_m, y_m in seguidor_actual.ruta[seguidor_actual.indice:]]
            if pendientes:
                pygame.draw.lines(pantalla, NARANJA, False, [(px_x, px_y)] + pendientes, 2)
                pygame.draw.circle(pantalla, NARANJA, pendientes[0], 6, 2)

        # Objetos confirmados, en la posicion del vehiculo al confirmarlos
        if registro_objetos is not None:
            for objeto in list(registro_objetos.objetos):
                pygame.draw.circle(pantalla, MAGENTA, a_pixeles(objeto.x, objeto.y), 8, 2)

        # Vehiculo
        pygame.draw.circle(pantalla, (0, 255, 0), (px_x, px_y), 10)
        
        # Flecha del rumbo: 0° apunta a +X y el angulo crece en sentido antihorario
        rad_theta = math.radians(theta)
        fin_x = px_x + int(25 * math.cos(rad_theta))
        fin_y = px_y - int(25 * math.sin(rad_theta))
        pygame.draw.line(pantalla, (255, 50, 50), (px_x, px_y), (fin_x, fin_y), 4)
        
        # Textos
        texto = fuente.render(f"X: {posicion_x:.2f}m | Y: {posicion_y:.2f}m", True, (255, 255, 255))
        texto_rumbo = fuente.render(f"Rumbo: {theta:.1f}°", True, (200, 200, 255))
        texto_modo = fuente.render(estado, True, NARANJA if estado == RETORNO else (200, 200, 200))
        pantalla.blit(texto, (10, 10))
        pantalla.blit(texto_rumbo, (10, 30))
        pantalla.blit(texto_modo, (10, 50))
        if fuente_pose == conmutacion.IMU:
            pantalla.blit(fuente.render("Posicion con la IMU", True, NARANJA), (10, 70))
        
        pygame.display.flip()
        reloj.tick(15)
        time.sleep(.1)

    pygame.quit()

def main():
    """Inicia el detector, el hardware y los hilos, y lee la radio en el hilo principal."""
    global val_x, val_y, btn1, btn2, ultimo_comando_recibido, ultima_actividad, arranque, registro_objetos

    # El detector se crea con fork antes de iniciar cualquier hilo
    iniciar_detector()
    inicializar()

    # Hasta que llega el primer paquete, los tiempos del retorno cuentan desde aqui.
    # ultimo_comando_recibido se queda en 0 para que los motores sigan detenidos hasta el primer paquete.
    arranque = time.monotonic()
    ultima_actividad = arranque

    # Se crea despues del detector para que el proceso del detector no herede el archivo
    registro_objetos = deteccion.RegistroObjetos()

    # Lanzar hilos
    #threading.Thread(target=tareaPantalla, daemon=True).start()
    threading.Thread(target=tareaImu, daemon=True).start()
    threading.Thread(target=tareaOdometria, daemon=True).start()
    threading.Thread(target=tareaInterfaz, daemon=True).start()
    threading.Thread(target=tareaMapa, daemon=True).start()
    threading.Thread(target=tareaDeteccion, daemon=True).start()
    hilo_motores = threading.Thread(target=tareaMotores, daemon=True)
    hilo_motores.start()

    try:
        # Bucle principal: lectura de la radio
        while True:
            unpacked = radio.read()
            if unpacked is not None:
                ultimo_comando_recibido = time.monotonic()
                val_x, val_y, btn1, btn2 = unpacked
                if operador_activo():
                    ultima_actividad = ultimo_comando_recibido
            time.sleep(0.01)

    except KeyboardInterrupt:
        # Primero se detienen los motores, la placa mantiene la ultima velocidad
        apagando.set()
        hilo_motores.join(timeout=0.5)
        detener_detector()
        if registro is not None:
            registro.cerrar()
        registro_objetos.cerrar()
        interfaz.detener()
        print("\n[!] Sistema apagado correctamente. Consola restaurada.")

if __name__ == "__main__":
    main()
"""Detector de objetos con la camara y el modelo YOLO.

main.py lo ejecuta en un proceso aparte con ejecutar_detector. Tambien se puede ejecutar solo
"""
import multiprocessing
import os
import queue
import signal
import sys
import time
import traceback
from pathlib import Path

# Para poder importar src al ejecutar este archivo directamente
if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from src.ia import deteccion

RUTA_MODELO = Path(__file__).resolve().parent / "best.pt"
IMGSZ = 640                    # tamaño con el que se entreno el modelo
CONF_MINIMA = 0.75
CONF_POR_CLASE = {}            # ej: {0: 0.60, 3: 0.70}
BLANCO_Y_NEGRO = True          # debe coincidir con el entrenamiento del modelo

ANCHO_IMAGEN = 640
ROTAR_180 = True               # la camara va montada de cabeza

MOSTRAR_VENTANA = None         # None: solo si hay escritorio
TITULO_VENTANA = "SNRE - Detector de objetos"

# Solo al ejecutarlo sin main.py
SEGUNDOS_ENTRE_AVISOS = 3
SEGUNDOS_ENTRE_REPORTES_FPS = 10


def iniciar_camara():
    """Inicia la camara sin zoom y con los cuadros en BGR."""
    from libcamera import Transform, controls
    from picamera2 import Picamera2

    try:
        camara = Picamera2()
    except (IndexError, RuntimeError) as error:
        raise RuntimeError("No se detecto la camara. Revisa el cable y ejecuta: "
                           "rpicam-hello --list-cameras") from error

    modo = modo_sin_zoom(camara.sensor_modes)
    config = camara.create_preview_configuration(
        main={"size": tamano_imagen(modo["size"]), "format": "RGB888"},
        sensor={"output_size": modo["size"], "bit_depth": modo["bit_depth"]},
        transform=Transform(hflip=ROTAR_180, vflip=ROTAR_180),
    )
    camara.configure(config)
    print(f"Camara {camara.camera_properties.get('Model', '?')}: modo del sensor {modo['size']}, "
          f"imagen {config['main']['size']}")
    if "AfMode" in camara.camera_controls:
        camara.set_controls({"AfMode": controls.AfModeEnum.Continuous})
    camara.start()
    return camara


def modo_sin_zoom(modos):
    """Elige el modo del sensor con el recorte mas ancho y, de esos, el de menor resolucion."""
    ancho_maximo = max(modo["crop_limits"][2] for modo in modos)
    completos = [modo for modo in modos if modo["crop_limits"][2] == ancho_maximo]
    return min(completos, key=lambda modo: modo["size"][0] * modo["size"][1])


def tamano_imagen(tamano_modo):
    """Tamaño de la imagen con la proporcion del modo del sensor; el alto se redondea a par."""
    ancho, alto = tamano_modo
    return ANCHO_IMAGEN, round(ANCHO_IMAGEN * alto / ancho / 2) * 2


def _campo_vision(camara):
    """Calcula el campo de vision horizontal, en grados, segun el recorte del sensor."""
    try:
        recorte = camara.capture_metadata()["ScalerCrop"]
        ancho_sensor = camara.camera_properties["PixelArraySize"][0]
    except Exception as error:
        print(f"No se pudo leer el recorte del sensor ({error!r}): se usa el campo de vision completo")
        return deteccion.CAMPO_VISION_SENSOR_GRADOS

    campo = deteccion.campo_vision_efectivo(recorte[2], ancho_sensor)
    print(f"Recorte del sensor {tuple(recorte)} de {ancho_sensor} px de ancho: "
          f"campo de vision horizontal {campo:.1f}°")
    return campo


def cerrar_camara(camara):
    """Detiene y libera la camara."""
    try:
        camara.stop()
    finally:
        camara.close()


def cargar_modelo():
    """Carga el modelo de RUTA_MODELO con ultralytics."""
    if not RUTA_MODELO.exists():
        raise FileNotFoundError(f"No se encontro el modelo {RUTA_MODELO}")
    from ultralytics import YOLO
    return YOLO(str(RUTA_MODELO), task="detect")


def a_blanco_y_negro(cuadro):
    """Convierte el cuadro a grises con 3 canales, igual que las imagenes del entrenamiento."""
    import cv2
    gris = cv2.cvtColor(cuadro, cv2.COLOR_BGR2GRAY)
    return cv2.cvtColor(gris, cv2.COLOR_GRAY2BGR)


class DetectorDeObjetos:
    """Analiza los cuadros de la camara con el modelo."""

    def __init__(self, modelo, camara, ventana=None):
        self.modelo = modelo
        self.ventana = ventana
        self.campo_vision = _campo_vision(camara)
        # El modelo filtra con el umbral mas bajo; el de cada clase se aplica despues
        self.conf_modelo = min([CONF_MINIMA, *CONF_POR_CLASE.values()])

    def detectar(self, cuadro):
        """Regresa la deteccion con mas confianza de cada clase: {clase: (confianza, angulo)}."""
        if BLANCO_Y_NEGRO:
            cuadro = a_blanco_y_negro(cuadro)
        resultado = self.modelo.predict(cuadro, imgsz=IMGSZ, conf=self.conf_modelo, verbose=False)[0]
        if self.ventana is not None:
            self.ventana.mostrar(resultado)
        cajas = resultado.boxes
        mejores = deteccion.mejores_por_clase(
            cajas.cls.tolist(), cajas.conf.tolist(), cajas.xywhn[:, 0].tolist(),
            self.modelo.names, CONF_MINIMA, CONF_POR_CLASE)
        return {clase: (confianza, deteccion.angulo_horizontal(centro_x, self.campo_vision))
                for clase, (confianza, centro_x) in mejores.items()}


def crear_ventana():
    """Crea la ventana segun MOSTRAR_VENTANA; regresa None si no se va a mostrar."""
    pantalla = os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    if MOSTRAR_VENTANA is False:
        print("Sin ventana: MOSTRAR_VENTANA = False")
        return None
    if MOSTRAR_VENTANA is None and not pantalla:
        print("Sin ventana: esta terminal no tiene escritorio (DISPLAY y WAYLAND_DISPLAY vacios). "
              "Para usar la pantalla de la Raspberry ejecuta antes: export DISPLAY=:0")
        return None
    print(f"Ventana de la camara en la pantalla {pantalla}")
    return VentanaCamara()


class VentanaCamara:
    """Ventana de OpenCV con los cuadros analizados y sus cajas."""

    def __init__(self):
        self.abierta = True

    def mostrar(self, resultado):
        """Muestra el cuadro con las cajas detectadas."""
        if not self.abierta:
            return
        try:
            import cv2
            cv2.imshow(TITULO_VENTANA, resultado.plot())
            if cv2.waitKey(1) & 0xFF == 27:  # ESC
                self.cerrar()
        except Exception:
            # Un error de la ventana no debe detener la deteccion
            traceback.print_exc()
            self.abierta = False

    def cerrar(self):
        if not self.abierta:
            return
        self.abierta = False
        try:
            import cv2
            cv2.destroyWindow(TITULO_VENTANA)
            cv2.waitKey(1)
        except Exception:
            pass


def ejecutar_detector(cola, fin, carpeta="registros"):
    """Proceso que carga el modelo y la camara y analiza cuadros hasta que main.py lo detiene."""
    _preparar_proceso(carpeta)

    avisar(cola, "cargando modelo")
    try:
        modelo = cargar_modelo()
        camara = iniciar_camara()
    except Exception as error:
        traceback.print_exc()
        avisar(cola, f"error: {error}")
        return

    ventana = crear_ventana()
    try:
        detector = DetectorDeObjetos(modelo, camara, ventana)
        avisar(cola, "activo")
        analizar_cuadros(cola, fin, camara.capture_array, detector.detectar,
                         1 / deteccion.FRECUENCIA_MAXIMA_HZ)
    finally:
        if ventana is not None:
            ventana.cerrar()
        cerrar_camara(camara)


def analizar_cuadros(cola, fin, capturar, detectar, periodo):
    """Analiza como maximo un cuadro cada 'periodo' segundos y manda los objetos por la cola."""
    padre = multiprocessing.parent_process()
    while not fin.is_set():
        if padre is not None and not padre.is_alive():
            break

        inicio = time.monotonic()
        try:
            cuadro = capturar()
            hora_captura = time.monotonic()
            objetos = detectar(cuadro)
        except Exception as error:
            traceback.print_exc()
            avisar(cola, f"error: {error}")
            fin.wait(1.0)
            continue

        _mandar(cola, {"tipo": "cuadro", "t": hora_captura, "objetos": objetos})
        fin.wait(max(0.0, periodo - (time.monotonic() - inicio)))


def avisar(cola, texto):
    """Manda a main.py el estado del detector."""
    _mandar(cola, {"tipo": "estado", "texto": texto})


def _mandar(cola, mensaje):
    """Pone un mensaje en la cola; si esta llena, lo descarta."""
    try:
        cola.put_nowait(mensaje)
    except queue.Full:
        pass


def _preparar_proceso(carpeta):
    """Manda la salida del proceso a un log, ignora Ctrl+C y baja su prioridad."""
    os.makedirs(carpeta, exist_ok=True)
    log = open(os.path.join(carpeta, time.strftime("detector_%Y%m%d-%H%M%S.log")), "w", buffering=1)
    os.dup2(log.fileno(), 1)
    os.dup2(log.fileno(), 2)
    sys.stdout = sys.stderr = log
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    os.nice(10)


def main():
    """Ejecuta el detector sin main.py e imprime los objetos que detecta."""
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    try:
        modelo = cargar_modelo()
        camara = iniciar_camara()
    except (FileNotFoundError, RuntimeError) as error:
        sys.exit(str(error))
    print(f"Modelo: {RUTA_MODELO.name} | clases: {modelo.names}")

    ventana = crear_ventana()
    ultimo_aviso = {}
    cuadros, inicio_fps = 0, time.monotonic()
    print("Detector iniciado. ESC en la ventana o Ctrl+C para salir.")

    try:
        detector = DetectorDeObjetos(modelo, camara, ventana)
        while ventana is None or ventana.abierta:
            objetos = detector.detectar(camara.capture_array())

            ahora = time.monotonic()
            for clase, (confianza, angulo) in objetos.items():
                if ahora - ultimo_aviso.get(clase, float("-inf")) <= SEGUNDOS_ENTRE_AVISOS:
                    continue
                ultimo_aviso[clase] = ahora
                print(f"{clase} | confianza = {confianza:.2f} | angulo = {angulo:.0f}°")

            cuadros += 1
            if ahora - inicio_fps >= SEGUNDOS_ENTRE_REPORTES_FPS:
                print(f"FPS: {cuadros / (ahora - inicio_fps):.1f}")
                cuadros, inicio_fps = 0, ahora
    except KeyboardInterrupt:
        pass
    finally:
        if ventana is not None:
            ventana.cerrar()
        cerrar_camara(camara)


if __name__ == "__main__":
    main()

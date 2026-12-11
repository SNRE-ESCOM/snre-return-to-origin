# SNRE — Sistema de Navegación con Retorno de Emergencia

Vehículo terrestre que se maneja a distancia por radio. Estima su posición con un IMU y los encoders de las ruedas. Registra la trayectoria y, si pierde la comunicación o se detecta inactividad prolongada, regresa solo al punto de partida. Con cámara abordo detecta objetos de interés (modelo YOLO) y registra dónde los encontró en un archivo CSV.

Trabajo Terminal 2026-B048, ESCOM.

## Hardware

- **Vehículo:** Raspberry Pi 5, IMU BNO085 (I2C), radio nRF24L01 (SPI), RPi Camera v2 y chasis Yahboom de 4 ruedas, con su controlador de motores conectado por USB (`https://github.com/YahboomTechnology/Wheeled-Chassis-Kit/tree/main`).
- **Estación de control:** Arduino Nano con radio nRF24L01 y un joystick analógico.

## Instalación

### Vehículo (Raspberry Pi 5)

Con Raspberry Pi OS de 64 bits. Si tiene escritorio, también se ven las ventanas del mapa y de la cámara.

1. Activa I2C (para el IMU) y SPI (para la radio), y reinicia:

   ```bash
   sudo raspi-config nonint do_i2c 0
   sudo raspi-config nonint do_spi 0
   sudo reboot
   ```

2. Instala los paquetes del sistema. Las librerías de la cámara (`picamera2` y `libcamera`) se instalan con apt, no con pip:

   ```bash
   sudo apt update
   sudo apt install -y git i2c-tools python3-venv python3-picamera2 python3-libcamera
   ```

3. Clona el repositorio:

   ```bash
   git clone https://github.com/SNRE-ESCOM/snre-return-to-origin
   cd snre-return-to-origin
   ```

4. Crea el entorno virtual e instala las dependencias de `requirements.txt` (dentro de la carpeta `vehicle`):

   ```bash
   cd vehicle   
   python3 -m venv --system-site-packages venv
   source venv/bin/activate
   pip install -r requirements.txt
   ```

   - `--system-site-packages` deja usar dentro del entorno las librerías de la cámara que se instalen con apt de forma global.
   - `requirements.txt` trae las librerías del IMU y la OLED (Adafruit), la radio (`pyrf24`), el puerto serie de los motores (`pyserial`), el dashboard (`rich`), el mapa (`pygame`) y todas sus dependencias.
   - Cada vez que se abre una terminal nueva, activa el entorno con `source venv/bin/activate` desde la carpeta del repositorio.

5. Instala el detector de objetos. Va aparte porque descarga PyTorch y OpenCV, y tarda varios minutos:

   ```bash
   pip install ultralytics
   ```

6. Revisa que todo responda:

   ```bash
   rpicam-hello --list-cameras
   i2cdetect -y 1
   ls /dev/ttyUSB0
   python -c "import picamera2, cv2, ultralytics; print('OK')"
   ```

   Deben aparecer la cámara, el IMU en la dirección `4b` del bus I2C y el puerto del controlador de motores, y la última línea debe imprimir `OK`.

### Estación de control (Arduino Nano)

1. En el Arduino IDE, instala la librería **RF24** (de TMRh20) desde el administrador de librerías.
2. Abre `operator_station/arduino_nano/snre_station.ino`, elige la placa Arduino Nano y cárgalo. El monitor serie va a 115200 baudios.

## Uso

1. Conecta la alimentación al controlador de los motores, luego la batería de la RPi 5 al regulador XL4016, luego el cable pigtail a la RPi 5 y por el último el puerto serial del controlador de los motores a la RPi 5.
2. Coloca el vehículo en el punto de partida. Al arrancar, `main.py` toma esa posición como origen y el rumbo del vehículo como 0°.
3. Desde la raíz del repositorio:

   ```bash
   cd vehicle
   source venv/bin/activate
   python main.py
   ```

   Si se entra por SSH y se quieren ver las ventanas en la pantalla de la Raspberry, ejecuta antes `export DISPLAY=:0`.

En pantalla:

- **Terminal:** dashboard con el estado del vehículo (`TELEOPERACION`, `RETORNO` o `DETENIDO`), el enlace de radio, el IMU, la posición y los objetos detectados.
- **Mapa:** la posición, la trayectoria y los objetos confirmados.
- **Cámara:** lo que ve el detector, con sus cajas. `ESC` cierra la ventana pero continúa la detección.

Manejo con la estación de control:

- **Joystick adelante o atrás:** avanza o retrocede en línea recta.
- **Joystick a los lados:** gira en su lugar.
- **Sin señal:** si dejan de llegar paquetes por 0.16s, los motores se detienen.

Retorno al origen:

- Se activa solo después de 5 s sin señal o de 60 s sin actividad del operador. El vehículo recorre su trayectoria al revés y queda `DETENIDO` al llegar al origen o antes si no puede avanzar.
- Mover el joystick o presionar un botón cancela el retorno y le regresa el control al operador.

Para terminar, presiona **Ctrl+C** en la terminal. Primero se detienen los motores, después se cierran el detector, los registros y el dashboard.

Cada misión deja en `registros/`:

- `trayectoria_AAAAMMDD-HHMMSS.csv`: la trayectoria recorrida.
- `objetos_AAAAMMDD-HHMMSS.csv`: los objetos confirmados, con la posición del vehículo y el ángulo del objeto.
- `detector_AAAAMMDD-HHMMSS.log`: la salida del proceso del detector.

## Estructura

Un archivo y clase por cada componente de hardware o tarea.

```
main.py              punto de inicio: hilos, estados del vehículo y lógica
src/hardware/        una clase por componente: IMU, motores, radio y OLED
src/navegacion/      odometría, trayectoria, control de rumbo, retorno y conmutación de sensores
src/ia/              detector de objetos y registro de su ubicación
src/telemetria/      dashboard en la terminal
registros/           CSV y logs de cada misión (se crea al correr main.py)
```
"""Dashboard de telemetria del vehiculo en la terminal, con Rich."""
import time
import random
from datetime import datetime
from rich.console import Console
from rich.layout import Layout
from rich.panel import Panel
from rich.live import Live
from rich.align import Align
from rich.markup import escape

class RichDisplay:

    def __init__(self):
        self.console = Console()
        self.layout = Layout(name="root") 
        self.live = None

    def setup(self):
        """Crea la distribucion del dashboard y lo muestra en pantalla completa."""
        self.layout = Layout(name="root")
        self.live = None
        
        # Encabezado, seccion principal y pie
        self.layout.split(
            Layout(name="header", size=3),
            Layout(name="main", ratio=1),
            Layout(name="footer", size=3)
        )

        # Seccion principal: dos columnas
        self.layout["main"].split_row(
            Layout(name="izquierda"),
            Layout(name="sensores")
        )

        # A la izquierda: comunicaciones arriba y deteccion de objetos abajo
        self.layout["izquierda"].split_column(
            Layout(name="comunicaciones"),
            Layout(name="deteccion", size=9)
        )

        # Actualizacion en tiempo real
        self.live = Live(self.layout, refresh_per_second=4, screen=True)
        self.live.start()

    def detener(self):
        """Detiene el dashboard y restaura la terminal."""
        if self.live:
            self.live.stop()

    def generar_panel_comunicaciones(self, val_x, val_y, btn1, btn2, tiempo_sin_paquetes) -> Panel:
        """Panel del enlace de radio y de los datos recibidos.

        """
        # El emisor manda un paquete cada 50 ms aproximadamente
        if tiempo_sin_paquetes < 0.5:
            estado = "[bold green]CONECTADO[/bold green]"
        else:
            estado = f"[bold red]SIN SEÑAL ({tiempo_sin_paquetes:.1f} s)[/bold red]"

        contenido = f"""[cyan]Modulo RF:[/cyan] nRF24L01
    [cyan]Estado del Enlace:[/cyan] {estado}
    [cyan]Datos:[/cyan]
      - Joystick X: {val_x:>4}
      - Joystick Y: {val_y:>4}
      - Avance:     {btn1}
      - Retroceso:  {btn2}
"""

        return Panel(contenido, title="Comunicaciones y Antena", border_style="blue")

    def generar_panel_sensores(self, yaw, pitch, roll, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z,
                               x, y, theta, distancia, velocidad) -> Panel:
        """Panel de la IMU y de la odometria."""
        contenido = f"""[magenta]IMU BNO085:[/magenta]
    Angulos: (deg)
        - Yaw:   {yaw:>6.1f}
        - Pitch: {pitch:>6.1f}
        - Roll:  {roll:>6.1f}
          
    Aceleraciones lineales: (m/s2)
        - X: {accel_x:>6.1f}
        - Y: {accel_y:>6.1f}
        - Z: {accel_z:>6.1f}
          
    Giroscopio: (rad/s)
        - X: {gyro_x:>6.1f}
        - Y: {gyro_y:>6.1f}
        - Z: {gyro_z:>6.1f}

[magenta]Sistema de Odometria:[/magenta]
    - Posicion X: {x:>6.2f} m
    - Posicion Y: {y:>6.2f} m
    - Rumbo:      {theta:>6.1f} deg
    - Distancia:  {distancia:>6.2f} m
    - Velocidad:  {velocidad:>6.2f} m/s"""

        return Panel(contenido, title="Sensores y Movimiento", border_style="green")

    def generar_panel_deteccion(self, deteccion) -> Panel:
        """Panel del detector de objetos: estado, objetos a la vista y ultimos objetos registrados."""
        # Se escapan los textos para que Rich no tome sus corchetes como estilos
        texto_estado = escape(deteccion["estado"])
        if deteccion["estado"] == "activo":
            estado = (f"[bold green]activo[/bold green] | {deteccion['cuadros_por_segundo']:.1f} cuadros/s"
                      f" | latencia {deteccion['latencia'] * 1000:.0f} ms")
        elif deteccion["estado"].startswith(("error", "detenido", "sin cuadros")):
            estado = f"[bold red]{texto_estado}[/bold red]"
        else:
            estado = texto_estado  # iniciando o cargando modelo

        vistos = []
        for clase, (confianza, seguidos, confirmada) in deteccion["vistos"].items():
            avance = "confirmado" if confirmada else f"{seguidos}/{deteccion['cuadros_para_confirmar']}"
            vistos.append(f"{escape(clase)} {confianza:.2f} ({avance})")

        objetos = deteccion["objetos"]
        lineas = [f"[cyan]Detector:[/cyan] {estado}",
                  f"[cyan]A la vista:[/cyan] {', '.join(vistos) if vistos else '-'}",
                  f"[cyan]Objetos registrados:[/cyan] {len(objetos)}"]
        for objeto in objetos[-3:]:
            lineas.append(f"  - {escape(objeto.clase)} en ({objeto.x:.2f}, {objeto.y:.2f}) m, "
                          f"angulo {objeto.angulo:.0f} deg, {objeto.estado}")

        return Panel("\n".join(lineas), title="Deteccion de Objetos (IA)", border_style="yellow")

    def actualizar_dashboard(self, val_x, val_y, btn1, btn2, yaw, pitch, roll, ax, ay, az, gx, gy, gz,
                             x, y, theta, distancia, velocidad, estado, tiempo_sin_paquetes, tiempoEjecucion,
                             deteccion):
        """Actualiza todos los paneles con los datos actuales."""

        # El estado de retorno se muestra en rojo
        color_estado = "bold red" if estado.startswith("RETORNO") else "bold green"
        titulo = (f"[bold yellow]Centro de Telemetria del Vehiculo[/bold yellow] | "
                  f"[{color_estado}]{estado}[/{color_estado}] | {tiempoEjecucion:.2f}")
        self.layout["header"].update(Panel(Align.center(titulo)))

        self.layout["comunicaciones"].update(
            self.generar_panel_comunicaciones(val_x, val_y, btn1, btn2, tiempo_sin_paquetes))
        self.layout["sensores"].update(self.generar_panel_sensores(yaw, pitch, roll, ax, ay, az, gx, gy, gz,
                                                                   x, y, theta, distancia, velocidad))
        self.layout["deteccion"].update(self.generar_panel_deteccion(deteccion))

        self.layout["footer"].update(Panel("[dim]Presiona Ctrl+C para salir... | RPi 5[/dim]"))
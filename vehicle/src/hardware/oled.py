"""Pantalla OLED SSD1306 de 128x32 conectada por I2C."""
import board
from PIL import Image, ImageDraw, ImageFont
import adafruit_ssd1306
import threading

class PantallaOLED:
    
    def __init__(self):
        i2c = board.I2C()
        # Dimensiones en pixeles
        self.WIDTH = 128
        self.HEIGHT = 32
        self.oled = adafruit_ssd1306.SSD1306_I2C(128, 32, i2c, addr=0x3c)
    
    def setup(self):
        """Limpia la pantalla y prepara la imagen y las fuentes."""
        self.oled.fill(0)
        self.oled.show()
        self.image = Image.new("1", (self.oled.width, self.oled.height))
        self.draw = ImageDraw.Draw(self.image)
        self.font = ImageFont.load_default()
        self.font_icon = ImageFont.truetype("src/fuentes/fa-Solid-900.otf",12)

    def getfontsize(self, font, text):
        """Regresa el ancho y el alto del texto en pixeles."""
        left, top, right, bottom = font.getbbox(text)
        return right - left, bottom - top
    
    def actualizar_datos(self, val_x, val_y, btn1, btn2):
        """Muestra los valores del joystick y de los botones."""
        # Limpiar la imagen
        self.draw.rectangle((0, 0, 128, 64), outline=0, fill=0)
        
        current_line = 0;

        text = "X: " + str(val_x)
        (font_width, font_height) = self.getfontsize(self.font, text)
        self.draw.text((0, current_line), text, font=self.font, fill=255)

        text = "Y: " + str(val_y)
        self.draw.text((self.WIDTH // 2, current_line), text, font=self.font, fill=255)

        # Icono de Font Awesome: \uf05e sin señal, \uf012 señal
        text = "\uf05e"
        #text = "\uf012"
        self.draw.text((self.WIDTH - 12, current_line), text, font=self.font_icon, fill=255)
        self.font_width = self.draw.textlength(text, self.font_icon)
        current_line = font_height + 10

        text = "Drv: " + str(btn1)
        self.draw.text((0, current_line), text, font=self.font, fill=255)

        text = "Rev: " + str(btn2)
        self.draw.text((self.WIDTH // 2, current_line), text, font=self.font, fill=255)

        # Mostrar en la pantalla
        self.oled.image(self.image)
        self.oled.show()


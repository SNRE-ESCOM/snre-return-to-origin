"""Receptor nRF24L01 de los comandos de la estacion de control."""
import struct
import time
from pyrf24 import RF24, RF24_PA_LOW, RF24_1MBPS

class RadioReceptor:
    def __init__(self):
        # CE: GPIO 25 (pin fisico 22)
        # CSN: GPIO 8 (pin fisico 24, CE0)
        self.RADIO_CE_PIN = 25
        self.RADIO_CSN_PIN = 0

        self.radio = RF24(self.RADIO_CE_PIN, self.RADIO_CSN_PIN)

        # La direccion debe ser una cadena de bytes
        self.direccion_lectura = b"00001" 

    def setup(self):
        """Configura la radio como receptor. Regresa False si el modulo no responde."""
        if not self.radio.begin():
            return False
        
        self.radio.enableDynamicPayloads()

        # Potencia baja para pruebas a corta distancia
        self.radio.setPALevel(RF24_PA_LOW)

        # La velocidad debe ser igual a la del emisor
        self.radio.setDataRate(RF24_1MBPS)

        self.radio.setChannel(76)

        self.radio.openReadingPipe(1, self.direccion_lectura)

        self.radio.startListening()
        
        return True

    def read(self):
        """Regresa (val_x, val_y, btn1, btn2) del paquete recibido, o None si no hay uno valido."""
        if self.radio.available():
            len_data = self.radio.getDynamicPayloadSize()
            
            mensaje_recibido = self.radio.read(len_data)
            
            # El paquete mide 6 bytes
            if len(mensaje_recibido) == 6:
                try:
                    # "<hh??": little endian, dos short y dos bool
                    # TODO: empaquetar los botones en bits para no usar un byte por cada uno
                    return struct.unpack("<hh??", mensaje_recibido)
                    
                except Exception:
                    return None
            else:
                # Se ignoran los paquetes de otro tamaño
                return None
            
        return None

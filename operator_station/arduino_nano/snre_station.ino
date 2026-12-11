#include <SPI.h>
#include <RF24.h>

// Paquete que se envia al vehiculo (6 bytes)
struct Data_to_be_sent{
  short val_x;
  short val_y;
  bool  btn1;
  bool  btn2;
};

Data_to_be_sent sent_data;

// Pines CE y CSN
RF24 radio(9, 10);

// Direccion del pipe, igual a la del receptor en la Raspberry Pi
const uint8_t address[] = "00001";

// Periodo de envio (unos 20 paquetes por segundo). En los 0.16 s sin paquetes que detienen
// los motores del vehiculo caben 3 envios, asi que se tolera algun paquete perdido.
const unsigned long PERIODO_ENVIO_MS = 50;

void setup() {
  // A 115200 baudios imprimir cada paquete no retrasa el envio. El monitor serie debe
  // usar la misma velocidad.
  Serial.begin(115200);
  
  while (!radio.begin()) {
    Serial.println(F("¡El radio no responde! Revisa cables y alimentacion."));
    delay(1000);
  }

  // Misma configuracion que el receptor

  // Tamaño dinamico para no enviar siempre 32 bytes
  radio.enableDynamicPayloads();
  
  // Potencia baja para pruebas a corta distancia
  radio.setPALevel(RF24_PA_LOW);
  
  radio.setDataRate(RF24_1MBPS);
  
  // Canal (0-125)
  radio.setChannel(76);

  radio.openWritingPipe(address);

  // Solo transmite
  radio.stopListening();
  
  Serial.println(F("--- Emisor Iniciado ---"));

  // Botones activos en bajo
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
}

void loop() {
  // Joystick (0 a 1023) y botones
  sent_data.val_x = analogRead(A6);
  sent_data.val_y = analogRead(A7);

  sent_data.btn1 = !digitalRead(2);
  sent_data.btn2 = !digitalRead(3);

  bool reporte = radio.write(&sent_data, sizeof(sent_data));

  if (reporte) {
    Serial.print(F("Enviado con exito: "));
    
    String mesagge = "X: " + String(sent_data.val_x) + ", Y: " + String(sent_data.val_y) + ", Btn1: " + String(sent_data.btn1) + ", Btn2: " + String(sent_data.btn2) ;    
    Serial.println(mesagge);
  } else {
    Serial.println(F("Fallo en el envio. ¿Esta la Raspberry encendida?"));
  }

  delay(PERIODO_ENVIO_MS);
}
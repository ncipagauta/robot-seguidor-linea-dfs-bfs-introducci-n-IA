
/* 

IMPORTANTE SEGUIR ESTOS PASOS 
EN LA CARPETA DE VIDEOS DE ENSAMBLE ENCUENTRA LOS VIDEOS QUE LE AYUDARAN EN CADA PASO

1. Calibrar los sensores de Linea 

2. INSTALAR LA LIBRERIA Motor Driver Library PARA QUE NO GENERE ERRORES EL CODIGO AL MOMENTO DE PROGRAMAR LA TARJETA ARDUINO UNO

3. Verificar el Puerto COM asignado a  la tarjeta Arduino para poder seleccionarlo antes de programar la tarjeta.

4. Programar la tarjeta Arduino 

5. Sera necesario conectar la batería y encender el interruptor para que los motores funcionen. USAR SOLO BATERIAS ALKALINAS o LIPO. Con baterias de Carbon no funcionara correctamente

6. Verificar que los motores estén girando hacia el frente de la pala. 
En caso de que alguno o los dos motores estén girando en sentido contrario deberán invertir la conexión en la bornera del modulo driver.

7. Abrir el monitor serial para verificar las lecturas de los sensores. Pueden colocar la mano en frente del sensor ultrasónico y verificar el cambio en la lectura de la distancia.
Pueden colocar cinta negra debajo de cada sensor y verificar que se apague la luz del sensor. En el monitor serial deberan cambiar los valores de los sensores.

8. Una vez verificado que los sensores y motores funcionan correctamente podran programar los codigos de ejemplo del Seguidor de Linea, Evasor de Obstaculos y Sumo



*/


#include <MotorDriver.h>

MotorDriver m;

#define trig A0
#define echo A1 //pines para utilizar el sensor ultrasonico 
#define si   A2 // sensor de linea izquierda, asociado a motorMA
#define sd   A3 // sensor de linea derecho, asociado a motorMB

//variable para utilizarla en la funcion distancia
int dist=0; 
int lectura=0;
int tiempo=0;
int cm=0;

//Variables para los sensores de linea 
byte sensorD=0;
byte sensorI=0; 

int distancia (void); //funcion para obtener la disatancia del sensor ultrasonico

void setup() {

pinMode(si,INPUT);
pinMode(sd,INPUT);
pinMode(echo,INPUT);
pinMode(trig,OUTPUT);

Serial.begin(9600);

m.motor(1,FORWARD,180);
m.motor(2,FORWARD,180);


}

void loop() {

cm=distancia();
Serial.print("Distancia: ");
Serial.println(cm);
Serial.print("Sensor linea Izquierda: ");
Serial.println(digitalRead(si));
Serial.print("Sensor linea Derecha: ");
Serial.println(digitalRead(sd));

delay(1000);

  // put your main code here, to run repeatedly:

}

int distancia()
{////////SENSOR DERECHO///////////////// 
 digitalWrite(trig,LOW);
 delayMicroseconds(10);
 digitalWrite(trig,HIGH);
 delayMicroseconds(10); 
 digitalWrite(trig,LOW);
 lectura=digitalRead(echo);
 tiempo =pulseIn(echo,HIGH);
 dist=(tiempo*0.017);
 return dist;
  }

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

// velocidad motores
int vel = 150;

int distancia (void); //funcion para obtener la disatancia del sensor ultrasonico

void setup() {

pinMode(si,INPUT);
pinMode(sd,INPUT);
pinMode(echo,INPUT);
pinMode(trig,OUTPUT);

//Serial.begin(9600);

m.motor(1,FORWARD,0);
m.motor(2,FORWARD,0);


}

void loop() 
{
cm=distancia(); 
delay(20);

if(cm<10) 
{
  m.motor(1,FORWARD,0);
  m.motor(2,FORWARD,0);
  delay(1000);
  m.motor(1,BACKWARD,vel);
  m.motor(2,BACKWARD,vel);
  delay(1000);
  m.motor(1,FORWARD,vel);
  m.motor(2,BACKWARD,vel);
  delay(500);
  
    }
else 
{ m.motor(1,FORWARD,vel);
  m.motor(2,FORWARD,vel);
    
  }

//Serial.println(cm);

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





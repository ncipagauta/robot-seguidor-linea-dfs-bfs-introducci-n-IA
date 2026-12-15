

/*################ v  IMPORTANTE  #######################
El codigo de sumo se ha realizado para funcionar correctamente sobre Circulo Negro Con Borde blanco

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

// velocidad motores (se puede variar entre 0 (apagado) y 255(Maxima Velocidad))
int vel = 190;

// distancia a detectar en cm
int val_dist =30;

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

sensorI=digitalRead(si); 
sensorD=digitalRead(sd);  
cm=distancia(); 
delay(10);

if(sensorI&&sensorD)
{

if(cm<val_dist) 
{
  m.motor(1,FORWARD,vel);
  m.motor(2,FORWARD,vel);
    
    }
else 
{ m.motor(1,FORWARD,vel*0.8);
  m.motor(2,FORWARD,0);
    
  }

}
else
{
  m.motor(1,BACKWARD,vel);
  m.motor(2,BACKWARD,vel);
  }

    
    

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





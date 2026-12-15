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
int vel = 90;

int distancia (void); //funcion para obtener la disatancia del sensor ultrasonico

void setup() {

pinMode(si,INPUT);
pinMode(sd,INPUT);
//pinMode(echo,INPUT);
//pinMode(trig,OUTPUT);

//Serial.begin(9600);

m.motor(1,FORWARD,0);
m.motor(2,FORWARD,0);


}

void loop() 
{


//leemos los sensores de linea y guardamos enlas variables que creeamos para ello 
  
sensorI=digitalRead(si); 
sensorD=digitalRead(sd);
//delay(20); 

/////ALGORITMO PARA QUE EL ROBOT SIGA LA LINEA NEGRA//
/*En este primer if lo que hacemos es chequear que lo linea negra este en medio de los dos sensores
si esto sucede ambos sensores estaran viendo el color balanco, por lo que ambos muestran el valor de 
cero si esto se cumple el robot debera de ira hacia adelante. NOTA si uno de los dos motores o los dos
no van hacia adelante, entonces cambimos los valores del segundo argumento dentro de los parentesis 
de la funcion analogWrite e decier el si el motor "motorMA1"no va hacia adelante cambiamos la funcion de la siguente manera 
analogWrite(motorMA1,0);
analogWrite(motorMA2,velrecta); 

y asi con los demas que nos presente el mimos problema, con esto lo que hacemos en cambiar el giro para poder 
coordinar el avance o giro del robot*/
if(sensorI==0 && sensorD==0 )
{m.motor(1,FORWARD,vel);
m.motor(2,FORWARD,vel);
 
  }
/*En este condicional vemos que el sensor izquierdo detecta la linea negra, caso contrario pasa con el    
sensor derecho, lo que indica que necesitamos corregir el rumbo del robot, haciendo que pase hacia 
la hizquieda, por lo que apagamos el motor izquido y solo dejamos encendido el derecho , utilizando 
la velocidad de curva para que el cambio sea suficiente para corregir el rumbo. NOTA si el robot
no corrige el rumbo para la izquierda debemos cambiar los valores del argumento entre los parentesis, 
como se explico en la funcionanterior*/
if(sensorI==1 && sensorD==0 )
{

m.motor(1,BACKWARD,vel);
m.motor(2,BACKWARD,vel);
 delay(15);
  m.motor(1,FORWARD,0);
m.motor(2,FORWARD,vel); 

delay(100);

/*
while(sensorI==1)
{sensorI=digitalRead(si);
delay(10); 
  }
  */

 
  }

 
  
/*Esta es la situacion contraria a la anterior, por lo que devemos corregir el rumbo haciendo que el 
robot tiena a la derecha */
if(sensorI==0 && sensorD==1 )
{
  m.motor(1,BACKWARD,vel);
m.motor(2,BACKWARD,vel);
delay(15);
  m.motor(1,FORWARD,vel);
m.motor(2,FORWARD,0); 
delay(100);

//while(sensorD==1)
//{sensorD=digitalRead(sd);
//delay(20); 
  //}
 
  }
/*Cuando ambos sensores muestran "1" quire decir que estan viendo el color negro, esto tambien 
sucedes cuando lo levantamos y los sensores queda lo suficientemente retirados de una superficie, 
por lo que lo apagamos */
if(sensorI==1 && sensorD==1 )
{m.motor(1,FORWARD,0);
m.motor(2,FORWARD,0); 
}

//delay(200);
}





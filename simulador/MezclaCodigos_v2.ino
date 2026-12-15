#include <AFMotor.h>
#include <EEPROM.h>

AF_DCMotor motorIzquierdo(1);
AF_DCMotor motorDerecho(2);

bool girarCuartos(int8_t q);   // declaracion adelantada (la usa buscarLineaRetroceso)

#define trig A0
#define echo A1
#define si   A2   
#define sd   A3   

const int8_t ANCHO = 3;       
const int8_t ALTO  = 3;       
#define MAX_NODOS 36          

#define META_POR_COORDENADAS 0
const int8_t META_X = 2;
const int8_t META_Y = 2;
#define MODO_CALIBRACION 0

// ======================= AJUSTES (revisados para celdas de 20 cm) =======================
// PISTA: celdas de 20 cm, prolongaciones de cinta de 10 cm o mas mas alla del ultimo nodo.
// SENSORES DE LINEA: separados 3 cm de centro a centro con cinta de 1,6 cm. Si estan a
// 2 cm, usa cinta de ~1 cm de ancho (con 2 cm y cinta de 1,6 cm ven negro los dos a la vez
// estando centrados y el robot cree que todo es un cruce).
// OBSTACULOS: la cara del objeto mas cercana al nodo debe quedar a 12 cm o mas del centro
// del nodo (no pegada al nodo): el ultrasonico va ~8 cm delante de las ruedas y por debajo
// de 2-3 cm el HC-SR04 mide mal.
const int  vel            = 90;   
const int  velGiro        = 110;  
const int  distObstaculo  = 5;     
const int  distBloqueoNodo = 15;   
const unsigned long intervaloRadar = 50;   

const unsigned long tGiro90      = 450;   // AUMENTADO para que gire completo
const unsigned long tFrenoGiro   = 20;    
const unsigned long tDebounce    = 12;    

const unsigned long tAvanceNodo  = 355;   // CALIBRAR: las RUEDAS (el eje) deben quedar sobre el centro del cruce
const unsigned long tFrenoNodo   = 30;    
const unsigned long tConfirmaNodo = 40;   // con menos, un parpadeo del sensor se toma como cruce
const unsigned long tMetaMs      = 400;   
const unsigned long tCintaTipica = 150;   
const unsigned long tIgnorarNodo = 600;   // REDUCIDO para no ignorar cruces cercanos
const unsigned long tCercaNodo   = 900;   

const unsigned long tAristaMax   = 4500;  
const unsigned long tPerdido     = 2500;  
const unsigned long tPausa       = 3000;  
// =================================================================

const int8_t DX[4] = {0, 1, 0, -1};
const int8_t DY[4] = {1, 0, -1, 0};

#define EV_DUR       1   
#define EV_LLEGADA   2   
#define EV_GIRO      3   
#define EV_BLOQUEO   4   
#define EV_META      5   
#define EV_PERDIDO   6   
#define EV_ENCONTRO  7   
#define EV_FASE      8   
#define EV_FALLO     9   

#define F_PERDIDO       1   
#define F_REGRESO       2   
#define F_SIN_SOLUCION  3   
#define F_SIN_CAMINO    4   
#define F_GIRO          5   

const uint16_t EE_MAX = (1024 - 3) / 4;   
uint16_t numEventos = 0;
bool registroNuevo = true;       
unsigned long t0Corrida = 0;

void registrar(byte tipo, byte dato) {
  if (registroNuevo) {
    numEventos = 0;
    registroNuevo = false;
    EEPROM.update(2, 0xA5);
  }
  if (numEventos >= EE_MAX) return;
  uint16_t t = (millis() - t0Corrida) / 100;   
  int dir = 3 + numEventos * 4;
  EEPROM.update(dir,     t & 0xFF);
  EEPROM.update(dir + 1, t >> 8);
  EEPROM.update(dir + 2, tipo);
  EEPROM.update(dir + 3, dato);
  numEventos++;
  EEPROM.update(0, numEventos & 0xFF);
  EEPROM.update(1, numEventos >> 8);
}

void imprimirNodo(byte n) {
  Serial.print('('); Serial.print(n % ANCHO); Serial.print(',');
  Serial.print(n / ANCHO); Serial.print(')');
}

void imprimirDir(byte d) {
  if (d == 0)      Serial.print(F("N"));
  else if (d == 1) Serial.print(F("E"));
  else if (d == 2) Serial.print(F("S"));
  else             Serial.print(F("O"));
}

void volcarRegistro() {
  Serial.begin(115200);
  uint16_t n = EEPROM.read(0) | ((uint16_t)EEPROM.read(1) << 8);
  if (EEPROM.read(2) != 0xA5 || n > EE_MAX) n = 0;
  Serial.println(F("=== REGISTRO DE LA ULTIMA CORRIDA ==="));
  if (n == 0) Serial.println(F("(sin eventos)"));
  for (uint16_t i = 0; i < n; i++) {
    int dir = 3 + i * 4;
    uint16_t t = EEPROM.read(dir) | ((uint16_t)EEPROM.read(dir + 1) << 8);
    byte tipo = EEPROM.read(dir + 2);
    byte dato = EEPROM.read(dir + 3);
    Serial.print(t / 10); Serial.print('.'); Serial.print(t % 10); Serial.print(F(" s  "));
    switch (tipo) {
      case EV_DUR: Serial.print(F("cruce: negro durante ")); Serial.print(dato * 10); Serial.print(F(" ms")); break;
      case EV_LLEGADA: Serial.print(F("llego al nodo ")); imprimirNodo(dato); break;
      case EV_GIRO: Serial.print(F("giro ")); if (dato % 10 == 0) Serial.print(F("izquierda")); else if (dato % 10 == 1) Serial.print(F("derecha")); else Serial.print(F("media vuelta")); break;
      case EV_BLOQUEO: Serial.print(F("OBSTACULO: arista bloqueada desde ")); imprimirNodo(dato / 4); Serial.print(F(" hacia ")); imprimirDir(dato % 4); break;
      case EV_META: Serial.print(F("META en el nodo ")); imprimirNodo(dato); break;
      case EV_PERDIDO: Serial.print(F("LINEA PERDIDA")); break;
      case EV_ENCONTRO: Serial.print(dato ? F("busqueda: la encontro") : F("busqueda: NO la encontro")); break;
      case EV_FASE: Serial.print(F("--- CAMBIO DE FASE ---")); break;
      case EV_FALLO: Serial.print(F("FALLO: ")); if (dato == F_PERDIDO) Serial.print(F("no encontro el siguiente nodo")); break;
    }
    Serial.println();
  }
  Serial.println(F("=== FIN ==="));
}

int8_t cx = 0, cy = 0;          
uint8_t rumbo = 0;              
int8_t metaX = -1, metaY = -1;  
uint8_t bloqueada[MAX_NODOS];   
bool visitado[MAX_NODOS];
uint8_t distMapa[MAX_NODOS];    

enum Lado { LADO_IZQ, LADO_DER };
Lado ultimoLado = LADO_DER;
unsigned long inicioBlanco = 0;
unsigned long ultimoRadar = 0;
byte lecturasObstaculo = 0;
bool ultimoEsMeta = false;           
unsigned long ultimoRecorrido = 0;   

#define R_NODO       0
#define R_BLOQUEADA  1
#define R_PERDIDO    2
#define R_REGRESO    3

void detener() {
  motorIzquierdo.setSpeed(0); motorIzquierdo.run(RELEASE);
  motorDerecho.setSpeed(0);   motorDerecho.run(RELEASE);
}

void avanzar(int v) {
  motorIzquierdo.setSpeed(v); motorIzquierdo.run(FORWARD);
  motorDerecho.setSpeed(v);   motorDerecho.run(FORWARD);
}

void pivotarDerecha(int v) {
  motorIzquierdo.setSpeed(v); motorIzquierdo.run(FORWARD);
  motorDerecho.setSpeed(v);   motorDerecho.run(BACKWARD);
}

void pivotarIzquierda(int v) {
  motorIzquierdo.setSpeed(v); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(v);   motorDerecho.run(FORWARD);
}

void retroceder(unsigned long ms) {
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(ms);
  detener();
  delay(150);
}

void fallar(uint8_t codigo) {
  detener();
  registrar(EV_FALLO, codigo);
  while (true) { delay(100); }
}

int medirDistancia() {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long tiempo = pulseIn(echo, HIGH, 6000);   // ~100 cm maximo; bloquea menos tiempo   
  if (tiempo == 0) return 999;
  return (tiempo * 0.017);
}

bool revisarRadar() {
  if (millis() - ultimoRadar < intervaloRadar) return false;
  ultimoRadar = millis();
  int cm = medirDistancia();
  if (cm > 0 && cm < distObstaculo) lecturasObstaculo++;
  else lecturasObstaculo = 0;
  if (lecturasObstaculo >= 2) { lecturasObstaculo = 0; return true; }
  return false;
}

bool corregirIzquierda() {
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(15);
  motorIzquierdo.setSpeed(0);   motorIzquierdo.run(RELEASE);
  motorDerecho.setSpeed(vel);   motorDerecho.run(FORWARD);

  unsigned long t0 = millis();
  while (millis() - t0 < 100) {
    if (digitalRead(si) == 1 && digitalRead(sd) == 1) return true;
  }
  return false;
}

bool corregirDerecha() {
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(15);
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(FORWARD);
  motorDerecho.setSpeed(0);     motorDerecho.run(RELEASE);

  unsigned long t0 = millis();
  while (millis() - t0 < 100) {
    if (digitalRead(si) == 1 && digitalRead(sd) == 1) return true;
  }
  return false;
}

int8_t buscarLineaBarrido() {
  detener();
  registrar(EV_PERDIDO, ultimoLado == LADO_IZQ ? 0 : 1);
  bool izq = (ultimoLado == LADO_IZQ);
  int8_t resultado = 0;
  for (byte intento = 0; intento < 2; intento++) {
    unsigned long t0 = millis();
    unsigned long limite = (intento == 0) ? 700 : 1400;
    if (izq) pivotarIzquierda(velGiro); else pivotarDerecha(velGiro);
    while (!(digitalRead(si) || digitalRead(sd)) && millis() - t0 < limite) {
      if (revisarRadar()) { detener(); return -1; }
    }
    if (digitalRead(si) || digitalRead(sd)) { resultado = 1; break; }
    izq = !izq;
  }
  detener();
  registrar(EV_ENCONTRO, resultado);
  inicioBlanco = 0;
  return resultado;
}

// NUEVA FUNCIÓN DE RESCATE (Media vuelta + Barrido de 360)
int8_t buscarLineaRetroceso() {
  detener();
  registrar(EV_PERDIDO, 2);

  // 1. Intentar dar media vuelta (180 grados)
  bool ok = girarCuartos(2);
  rumbo = (rumbo + 2) % 4; 

  if (ok) {
    unsigned long t0 = millis();
    avanzar(vel);
    while (millis() - t0 < 1500) { 
      if (digitalRead(si) == 1 || digitalRead(sd) == 1) {
        detener(); delay(200); registrar(EV_ENCONTRO, 1); inicioBlanco = 0; return 1; 
      }
    }
  }
  
  // 2. Si no la encontró, barrido de 360 grados
  detener();
  bool izq = true;
  for (byte intento = 0; intento < 2; intento++) {
    unsigned long t0 = millis();
    unsigned long limite = (intento == 0) ? 800 : 1600; 
    if (izq) pivotarIzquierda(velGiro); else pivotarDerecha(velGiro);
    while (!(digitalRead(si) || digitalRead(sd)) && millis() - t0 < limite) {
      if (revisarRadar()) { detener(); return -1; }
    }
    if (digitalRead(si) || digitalRead(sd)) { 
      detener(); registrar(EV_ENCONTRO, 1); inicioBlanco = 0; return 1; 
    }
    izq = !izq;
  }
  
  detener();
  registrar(EV_ENCONTRO, 0);
  return 0; 
}

void seguirLineaPorMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    byte sensorI = digitalRead(si);
    byte sensorD = digitalRead(sd);
    if (sensorI == 1 && sensorD == 0)      corregirIzquierda();
    else if (sensorI == 0 && sensorD == 1) corregirDerecha();
    else                                   avanzar(vel);
  }
}

bool procesarCruce() {
  unsigned long t1 = millis();
  unsigned long ultimoAmbos = t1;
  avanzar(vel);
  while (millis() - ultimoAmbos < 25 && millis() - t1 < 2000) {
    if (digitalRead(si) && digitalRead(sd)) ultimoAmbos = millis();
  }
  unsigned long dur = ultimoAmbos - t1;
  if (dur < tConfirmaNodo) return false;
  ultimoEsMeta = (dur >= tMetaMs);
  registrar(EV_DUR, (byte)(dur / 10 > 255 ? 255 : dur / 10));
  unsigned long avance = tAvanceNodo;
  if (ultimoEsMeta && dur > tCintaTipica) {
    unsigned long resta = (dur - tCintaTipica) / 2;
    avance = (resta < avance) ? avance - resta : 0;
  }
  seguirLineaPorMs(avance);
  motorIzquierdo.setSpeed(vel); motorIzquierdo.run(BACKWARD);
  motorDerecho.setSpeed(vel);   motorDerecho.run(BACKWARD);
  delay(tFrenoNodo);
  detener();
  delay(250);
  return true;
}

uint8_t seguirLineaHastaNodo(unsigned long ignorarMs) {
  unsigned long inicio = millis();
  inicioBlanco = 0;
  ultimoEsMeta = false;
  lecturasObstaculo = 0;

  while (true) {
    unsigned long ahora = millis();
    if (ahora - inicio > tAristaMax) { detener(); return R_PERDIDO; }

    if (revisarRadar()) {
      detener();
      ultimoRecorrido = millis() - inicio;
      delay(150);
      return R_BLOQUEADA;
    }

    bool cruce = false;
    byte sensorI = digitalRead(si);
    byte sensorD = digitalRead(sd);

    if (sensorI == 1 && sensorD == 1) {
      cruce = true;
    }
    else if (sensorI == 0 && sensorD == 0) {
      avanzar(vel); 
      if (inicioBlanco == 0) inicioBlanco = ahora;
      if (tPerdido > 0 && ahora - inicioBlanco > tPerdido) {
        int8_t r = buscarLineaRetroceso(); 
        if (r < 0) { ultimoRecorrido = millis() - inicio; delay(150); return R_BLOQUEADA; }
        if (r == 0) return R_PERDIDO;
        if (r == 1) return R_REGRESO; 
      }
    }
    else if (sensorI == 1) {
      inicioBlanco = 0;
      ultimoLado = LADO_IZQ;
      cruce = corregirIzquierda();
    }
    else {
      inicioBlanco = 0;
      ultimoLado = LADO_DER;
      cruce = corregirDerecha();
    }

    if (cruce) {
      if (millis() - inicio < ignorarMs) {
        avanzar(vel);                 
      } else if (procesarCruce()) {
        return R_NODO;
      }
    }
  }
}

bool esperarSensor(uint8_t pin, uint8_t valor, unsigned long t0, unsigned long limite) {
  bool cumple = false;
  unsigned long desde = 0;
  while (millis() - t0 < limite) {
    if (digitalRead(pin) == valor) {
      if (!cumple) { cumple = true; desde = millis(); }
      if (millis() - desde >= tDebounce) return true;
    } else {
      cumple = false;
    }
  }
  return false;
}

bool girarCuartos(int8_t q) {
  bool derecha = (q > 0);
  uint8_t n = (q < 0) ? -q : q;
  unsigned long ciego = tGiro90 * (2 * n - 1) / 2;
  unsigned long maximo = ciego + tGiro90;
  uint8_t lider = derecha ? sd : si;

  unsigned long t0 = millis();
  if (derecha) pivotarDerecha(velGiro); else pivotarIzquierda(velGiro);
  while (millis() - t0 < ciego) {}

  bool visto = esperarSensor(lider, 1, t0, maximo);          
  if (visto) esperarSensor(lider, 0, t0, maximo + 300);      

  if (derecha) pivotarIzquierda(velGiro); else pivotarDerecha(velGiro);
  delay(tFrenoGiro);
  detener();
  delay(200);
  return visto;
}

void orientarA(uint8_t d) {
  uint8_t delta = (d + 4 - rumbo) & 3;
  if (delta == 0) return;
  int8_t q = (delta == 1) ? 1 : (delta == 3) ? -1 : 2;
  bool ok = girarCuartos(q);
  registrar(EV_GIRO, (q < 0 ? 0 : (q == 1 ? 1 : 2)) + (ok ? 0 : 10));
  rumbo = d;
  if (!ok) {
    if (buscarLineaBarrido() != 1) fallar(F_GIRO);
  }
}

uint8_t idNodo(int8_t x, int8_t y) { return (uint8_t)(y * ANCHO + x); }
bool dentro(int8_t x, int8_t y) { return x >= 0 && x < ANCHO && y >= 0 && y < ALTO; }

bool libre(int8_t x, int8_t y, uint8_t d) {
  int8_t nx = x + DX[d], ny = y + DY[d];
  if (!dentro(nx, ny)) return false;
  return !(bloqueada[idNodo(x, y)] & (1 << d));
}

void marcarBloqueada(int8_t x, int8_t y, uint8_t d) {
  bloqueada[idNodo(x, y)] |= (1 << d);
  int8_t nx = x + DX[d], ny = y + DY[d];
  if (dentro(nx, ny)) bloqueada[idNodo(nx, ny)] |= (1 << ((d + 2) & 3));
}

void bfsDesde(int8_t gx, int8_t gy) {
  uint8_t cola[MAX_NODOS];
  uint8_t cabeza = 0, cola_n = 0;
  for (uint8_t i = 0; i < MAX_NODOS; i++) distMapa[i] = 255;
  uint8_t g = idNodo(gx, gy);
  distMapa[g] = 0;
  cola[cola_n++] = g;

  while (cabeza < cola_n) {
    uint8_t n = cola[cabeza++];
    int8_t x = n % ANCHO, y = n / ANCHO;
    for (uint8_t d = 0; d < 4; d++) {
      if (!libre(x, y, d)) continue;
      uint8_t m = idNodo(x + DX[d], y + DY[d]);
      if (distMapa[m] == 255) {
        distMapa[m] = distMapa[n] + 1;
        cola[cola_n++] = m;
      }
    }
  }
}

uint8_t siguientePaso(int8_t gx, int8_t gy) {
  bfsDesde(gx, gy);
  uint8_t dAqui = distMapa[idNodo(cx, cy)];
  if (dAqui == 255 || dAqui == 0) return 255;
  static const uint8_t pref[4] = {0, 1, 3, 2};   
  for (uint8_t k = 0; k < 4; k++) {
    uint8_t d = (rumbo + pref[k]) & 3;
    if (!libre(cx, cy, d)) continue;
    if (distMapa[idNodo(cx + DX[d], cy + DY[d])] == dAqui - 1) return d;
  }
  return 255;
}

bool obstaculoAdelante() {
  byte cerca = 0;
  for (byte i = 0; i < 3; i++) {
    int cm = medirDistancia();
    if (cm > 0 && cm < distBloqueoNodo) cerca++;
    delay(30);
  }
  return cerca >= 2;
}

uint8_t recorrerArista(uint8_t d) {
  orientarA(d);
  if (obstaculoAdelante()) {
    marcarBloqueada(cx, cy, d);
    registrar(EV_BLOQUEO, idNodo(cx, cy) * 4 + d);
    return R_BLOQUEADA;
  }
  
  uint8_t r = seguirLineaHastaNodo(tIgnorarNodo);
  
  if (r == R_PERDIDO) fallar(F_PERDIDO);
  
  if (r == R_NODO) {
    cx += DX[d]; cy += DY[d];
    registrar(EV_LLEGADA, idNodo(cx, cy));
    return R_NODO;
  }

  if (r == R_REGRESO) {
    if (seguirLineaHastaNodo(0) != R_NODO) fallar(F_REGRESO);
    marcarBloqueada(cx, cy, d); 
    registrar(EV_BLOQUEO, idNodo(cx, cy) * 4 + d);
    return R_BLOQUEADA;
  }

  marcarBloqueada(cx, cy, d);
  registrar(EV_BLOQUEO, idNodo(cx, cy) * 4 + d);
  if (ultimoRecorrido < tCercaNodo) {
    retroceder(ultimoRecorrido);          
    return R_BLOQUEADA;
  }
  bool ok = girarCuartos(2);
  registrar(EV_GIRO, 2 + (ok ? 0 : 10));
  rumbo = (d + 2) & 3;
  if (!ok && buscarLineaBarrido() != 1) fallar(F_GIRO);
  if (seguirLineaHastaNodo(0) != R_NODO) fallar(F_REGRESO);
  return R_BLOQUEADA;
}

void navegarA(int8_t gx, int8_t gy) {
  while (cx != gx || cy != gy) {
    uint8_t d = siguientePaso(gx, gy);
    if (d == 255) fallar(F_SIN_CAMINO);
    recorrerArista(d);
  }
}

bool esMetaAqui() {
#if META_POR_COORDENADAS
  return cx == META_X && cy == META_Y;
#else
  return ultimoEsMeta;
#endif
}

void explorar() {
  uint8_t pila[MAX_NODOS];
  uint8_t tope = 0;
  pila[tope++] = idNodo(cx, cy);
  visitado[idNodo(cx, cy)] = true;

  while (true) {
    uint8_t elegida = 255;
    static const uint8_t pref[4] = {1, 0, 3, 2};
    for (uint8_t k = 0; k < 4; k++) {
      uint8_t d = (rumbo + pref[k]) & 3;
      if (libre(cx, cy, d) && !visitado[idNodo(cx + DX[d], cy + DY[d])]) { elegida = d; break; }
    }
    if (elegida != 255) {
      if (recorrerArista(elegida) == R_NODO) {
        uint8_t n = idNodo(cx, cy);
        visitado[n] = true;
        pila[tope++] = n;
        if (esMetaAqui()) {
          metaX = cx; metaY = cy;
          registrar(EV_META, n);
          return;
        }
      }
    } else {
      if (tope <= 1) fallar(F_SIN_SOLUCION);
      tope--;                                   
      uint8_t previo = pila[tope - 1];
      navegarA(previo % ANCHO, previo / ANCHO); 
    }
  }
}

void setup() {
  pinMode(si, INPUT); pinMode(sd, INPUT); pinMode(echo, INPUT); pinMode(trig, OUTPUT);
  detener();
  volcarRegistro();   
#if META_POR_COORDENADAS
  metaX = META_X; metaY = META_Y;
#endif
  delay(3000); 
  t0Corrida = millis();
}

void loop() {
#if MODO_CALIBRACION
  while (true) {
    uint8_t r = seguirLineaHastaNodo(tIgnorarNodo);
    if (r != R_NODO) fallar(F_PERDIDO);
    bool ok = girarCuartos(1);
    registrar(EV_GIRO, 1 + (ok ? 0 : 10));
    if (!ok && buscarLineaBarrido() != 1) fallar(F_GIRO);
  }
#else
  registrar(EV_FASE, 1);
  explorar();                         
  detener();
  registrar(EV_FASE, 2);
  delay(tPausa);
  navegarA(0, 0);                     
  orientarA(0);
  detener();
  registrar(EV_FASE, 3);
  delay(tPausa);
  navegarA(metaX, metaY);             
  registrar(EV_FASE, 4);
  detener();
  while (true) { delay(100); }
#endif
}
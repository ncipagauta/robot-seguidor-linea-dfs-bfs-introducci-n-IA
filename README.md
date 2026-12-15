# Robot seguidor de línea con exploración DFS y ruta óptima BFS

Robot seguidor de línea basado en Arduino UNO que explora un laberinto de cuadrícula con **búsqueda en profundidad (DFS)**, aprende el mapa y luego recorre la **ruta más corta con búsqueda en anchura (BFS)**. Detecta obstáculos con un sensor ultrasónico y replanifica si encuentra una arista bloqueada.

Este repositorio contiene el código del robot, un simulador en C++ que ejecuta ese mismo código, el artículo del proyecto y una guía de construcción.

## Resumen

* **Problema.** Con solo dos sensores de línea digitales y sin odometría, el robot no mide cuánto se desvía. Su comportamiento depende de la pista y de los tiempos de maniobra.
* **Pista.** Cuadrícula de 3×3 nodos, celdas de 20 cm y cinta negra de 1,6 cm. Los nodos son los cruces y las aristas, los tramos de cinta. La meta es un cuadrado negro de 7×7 cm y los obstáculos son objetos sólidos sobre una arista.
* **Misión en tres fases.** (1) Exploración con DFS hasta encontrar la meta. (2) Regreso al nodo (0,0). (3) Ruta óptima con BFS sobre el mapa aprendido, con replanificación si aparece un bloqueo.
* **Resultado de diseño.** Los sensores de línea deben estar separados lo suficiente respecto al ancho de la cinta. Con separación `s`, ancho de cinta `w` y radio de la mancha del sensor `r`, la semianchura de la zona muerta es `δ = s/2 − w/2 − r`. Si `δ ≤ 0`, ambos sensores ven negro en plena recta y el robot la confunde con un cruce.

## Resultados

**Los resultados cuantitativos son de simulación**, con parámetros físicos supuestos. El simulador está en `simulador/` y las instrucciones para repetirlos, en `simulador/README.md`.

|Condición (40 laberintos aleatorios de 3×3, celdas de 20 cm, 2 obstáculos)|Corridas correctas|
|-|-|
|Sensores a 3 cm, cinta de 1,6 cm (configuración final)|40 de 40|
|Sensores a 2 cm, cinta de 1,6 cm|1 de 40|
|Sensores a 2 cm, cinta de 1,2 cm|36 de 40|
|Sensores a 2 cm, cinta de 1,0 cm|40 de 40|

En la configuración final, el tiempo simulado medio fue de 64 s y la ruta de la fase 3 coincidió con el óptimo en 39 de 40 corridas. Más detalle en el artículo (`articulo/Articulo\_Robot.pdf`).

## Limitaciones conocidas

* **Validación física pendiente.** No hay resultados cuantitativos de corridas completas con el robot real.
* **Observación en el robot real.** Con los sensores a 2 cm y cinta de ≈1,6 cm, el registro de EEPROM mostró 2000 ms de negro simultáneo en cada nodo, en lugar de los 150–250 ms esperados. Es coherente con `δ ≤ 0`, pero la causa exacta no está confirmada. Las pruebas estáticas con `diagnostico.ino` fueron correctas, así que el fallo ocurre en movimiento.
* **Calibración por tiempo.** `tGiro90`, `tAvanceNodo` y los demás tiempos dependen de la velocidad real, y hay que repetirlos al cambiar las pilas. En simulación, el programa tolera variaciones de velocidad de ±12,5 %.
* **Parámetros del simulador.** La ganancia de los motores, el ancho de vía, el ruido y el cono del ultrasónico son supuestos, no mediciones.

## Hardware

|Componente|Cantidad|Conexión|
|-|-|-|
|Arduino UNO|1||
|Shield de motores Adafruit v1 (librería `AFMotor`)|1|Motor izquierdo en M1, derecho en M2|
|Motorreductores DC|2||
|Módulo TCRT5000 (salida digital, 1 = negro)|2|Izquierdo en A2, derecho en A3|
|Ultrasónico HC-SR04|1|TRIG en A0, ECHO en A1|
|Portapilas con 4 pilas AA|1||

Los sensores de línea van a unos 7 cm delante del eje y a menos de 1 cm del piso. La guía de construcción (`documentos/Robot\_Seguidor\_Linea.pdf`) tiene el detalle del montaje, las recomendaciones y la pista.

## Estructura del repositorio

```
.
├── README.md                     Este archivo
├── firmware/
│   ├── MezclaCodigos\_v2.ino      Programa principal del robot
│   ├── laberinto\_busqueda.ino    Versión anterior (cuadrícula 4×4, celdas de 30 cm)
│   ├── diagnostico.ino           Muestra los sensores y la distancia, sin motores
│   ├── VolcarRegistro.ino        Imprime el registro de eventos guardado en la EEPROM
│   └── PruebaMotores.ino         Prueba de motores
├── simulador/
│   ├── README.md                 Cómo repetir las simulaciones
│   ├── sim.cpp
│   ├── arduino\_stub.h
│   ├── AFMotor.h
│   ├── EEPROM.h
│   └── resultados\_40.txt         Salida de las 40 corridas del artículo
├── articulo/
│   ├── Articulo\_Robot.tex
│   └── Articulo\_Robot.pdf
├── documentos/
│   ├── Robot\_Seguidor\_Linea.tex  Guía de construcción (documento largo)
│   └── Robot\_Seguidor\_Linea.pdf
└── fotos/                        Fotos del robot y de la pista
```

Si cambias la ubicación de los archivos del simulador, ajusta los comandos de `simulador/README.md`. Quienes los ejecuten deben copiar o enlazar `firmware/MezclaCodigos\_v2.ino` a la carpeta `simulador/`, o pasar la ruta con `-DSKETCH\_PATH='"../firmware/MezclaCodigos\_v2.ino"'`.

## Cómo usar el robot

1. **Librerías.** Instala la librería *Adafruit Motor Shield library* (v1, `AFMotor.h`) desde el gestor de librerías del IDE de Arduino.
2. **Diagnóstico.** Carga `firmware/diagnostico.ino`, abre el monitor serie a 9600 baudios y comprueba que cada sensor lea 0 sobre el piso y 1 sobre la cinta. Revisa la distancia del ultrasónico.
3. **Calibración.** En `MezclaCodigos\_v2.ino`, ajusta `tGiro90` (giro de 90°) y `tAvanceNodo` (avance para centrar el eje sobre el nodo) con el robot en la pista y las pilas que vas a usar.
4. **Ejecución.** Carga `MezclaCodigos\_v2.ino` y coloca el robot en el nodo (0,0), mirando al norte (+y). Arranca 3 s después de encenderlo o reiniciarlo.
5. **Registro.** El programa guarda hasta 255 eventos en la EEPROM. Abrir el monitor serie reinicia el Arduino y la corrida empieza de nuevo, así que para leer el registro carga `VolcarRegistro.ino` (9600 baudios) en lugar de abrir el monitor con el programa principal.

## Autores

Tatiana Cipagauta Mora - Mariana Salamanca - Felipe Prieto 

## Referencias

La lista completa está en el artículo. Las hojas de datos principales son las del TCRT5000 (Vishay), el HC-SR04 (ElecFreaks), el L293D (Texas Instruments) y el ATmega328P (Microchip).


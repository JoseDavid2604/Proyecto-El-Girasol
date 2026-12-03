# EL GIRASOL
## Sistema de Seguimiento Automático de una Fuente Infrarroja

**Curso:** EL5409 – Laboratorio de Control Automático  
**Institución:** Instituto Tecnológico de Costa Rica  
**Sede:** Centro Académico de Alajuela  
**Fecha de inicio:** 8 de septiembre de 2026

## 1. Descripción del proyecto

El Girasol consiste en el desarrollo de un sistema robótico de dos grados de libertad capaz de detectar y seguir automáticamente una fuente de luz infrarroja.

El sistema utiliza cuatro fototransistores para determinar la dirección de la fuente luminosa y dos servomotores inteligentes DYNAMIXEL AX-12A para realizar los movimientos de orientación horizontal (PAN) y vertical (TILT).

La tarjeta ArbotiX-M se encarga de procesar las señales de los sensores, ejecutar el algoritmo de control y enviar las posiciones objetivo a los servomotores.

El sistema está diseñado para operar de manera autónoma y sin conexión física a una computadora durante su funcionamiento, mediante alimentación por batería.

## 2. Objetivo general

Diseñar, modelar e implementar un sistema de control de dos grados de libertad capaz de ubicar y seguir una fuente de luz infrarroja mediante un arreglo de fototransistores y servomotores DYNAMIXEL AX-12A.

## 3. Hardware utilizado

- 2 servomotores DYNAMIXEL AX-12A.
- 1 tarjeta controladora ArbotiX-M.
- 4 fotorresistencias.
- Resistencias para acondicionamiento de señales.
- Elementos de alimentación (fuente de 12 V para el funcionamiento de los servomotores).
- Estructura mecánica del brazo robótico.

## 4. Desarrollo del proyecto

El trabajo se divide en las siguientes etapas:

1. Identificación y revisión de la planta física.
2. Investigación de los componentes electrónicos.
3. Modelado matemático de los actuadores.
4. Identificación experimental de la planta.
5. Diseño y simulación del controlador.
6. Configuración de la tarjeta ArbotiX-M.
7. Implementación y calibración de los sensores infrarrojos.
8. Integración de hardware y software.
9. Pruebas experimentales y validación.
10. Documentación y presentación final.

## 5. Organización del repositorio

- `Controladores/`: códigos relacionados al modelado del controlador.
- `Fotoresistencias/`: códigos del modelado de las fotorresistencias.
- `Informe/`: código en Látex del informe, figuras utilizadas y el informe en formato PDF.
- `Motores/`: códigos para el modelado de los motores.
- `Modelo`: ecuaciones, funciones de transferencia y modelos.
- `Simulaciones/`: simulaciones, datos y gráficas experimentales.
- `Evidencias/`: fotografías y videos.

## 6. Tecnologías y herramientas

- Arduino IDE.
- Lenguaje C/C++.
- Arduino IDE.
- MATLAB (identificación y simulación).
- ArbotiX-M.
- Servomotores DYNAMIXEL AX-12A.
- Git y GitHub.

## 7. Integrantes

| Nombre Completo | Usuario de GitHub |
| :--- | :---: |
| **Anthony Artavia Salazar** | [@AnthonyAS15](https://github.com/AnthonyAS15) |
| **Kevin Joseph Berrocal Rodríguez** | [@KJosephBR](https://github.com/KJosephBR) |
| **José David Luna Herrera** | [@JoseDavid2604](https://github.com/JoseDavid2604) |
| **William Andrés Sánchez Ramírez** | [@Willysan23](https://github.com/Willysan23) |
| **Luis Pablo Vargas Muñoz** | [@SkyVM888](https://github.com/SkyVM888) |

## 8. Estado del proyecto

Finalizado

## 9. Documentación

Consultar las carpetas para acceder al informe técnico, la bitácora de trabajo.

# Simulaciones MATLAB – Sistema El Girasol

Este directorio contiene una implementacion modular para simular los subsistemas y el comportamiento completo del proyecto **El Girasol**.

## 1. Requisitos

- MATLAB.
- MATLAB base. No se requiere Control System Toolbox.
- Los tres archivos CSV de sensores del repositorio, para reconstruir la calibracion experimental:
  - `Fotoresistencias/oscuridad_ambiente.csv`
  - `Fotoresistencias/centro.csv`
  - `Fotoresistencias/angulos.csv`

La calibracion tiene valores de respaldo tomados del informe. Si no se encuentran los CSV, el proyecto puede ejecutar las simulaciones nominales con esos valores, pero no generara la comparacion contra los datos experimentales.

## 2. Instalacion

La carpeta `Simulaciones` debe quedar directamente dentro del repositorio:

```text
Proyecto-El-Girasol/
├── Fotoresistencias/
│   ├── oscuridad_ambiente.csv
│   ├── centro.csv
│   └── angulos.csv
├── Motores/
├── Controladores/
├── Informe/
└── Simulaciones/
    ├── main_simulaciones.m
    ├── Configuracion/
    ├── Modelos/
    ├── Control/
    ├── Escenarios/
    ├── Simulacion/
    ├── Analisis/
    ├── Graficas/
    └── Resultados/
```

En MATLAB, establezca como carpeta actual `Proyecto-El-Girasol/Simulaciones`.

## 3. Ejecutar todas las simulaciones

```matlab
resultados = main_simulaciones;
```

Para ejecutarlas sin mostrar ventanas de graficas:

```matlab
resultados = main_simulaciones('ShowFigures', false);
```

Para activar ruido y cuantizacion ADC en una prueba de mayor realismo:

```matlab
resultados = main_simulaciones( ...
    'ShowFigures', true, ...
    'AddNoise', true, ...
    'QuantizeADC', true);
```

El ruido usa una estimacion de dispersion calculada a partir de las muestras de la condicion central en `angulos.csv`. El modo nominal por defecto no agrega ruido ni cuantiza el ADC.

## 4. Simulaciones incluidas

### Caracterizacion individual

1. Sensores: barrido de PAN y TILT en el entorno local de ±10°.
2. Motores: respuesta al escalon de 5° de PAN y TILT.

### Sistema completo

3. Prueba 1: escalon de 5° en PAN y 0° en TILT.
4. Prueba 2: escalon de 0° en PAN y 5° en TILT.
5. Prueba 3: escalon simultaneo de 5° en PAN y 3° en TILT.
6. Prueba 4: cambios sucesivos de posicion de la fuente en ambos ejes.

Cada escenario se ejecuta en dos condiciones:

- **Sin controlador optico externo:** la referencia angular conocida de la fuente se aplica directamente como comando de posicion al modelo de los AX-12A. Los servos conservan su dinamica interna de posicion. Este caso es una linea base de comparacion y no un seguidor optico autonomo.
- **Con controlador MIMO regularizado:** las señales de los sensores se realimentan al controlador integral multivariable, que actualiza las referencias de los dos motores.

## 5. Modelos y convenciones

**Convencion dimensional de las referencias:** cada escenario almacena `reference` y `referenceDeg` como matrices `2 x N`: fila 1 = PAN, fila 2 = TILT, columnas = muestras temporales. El vector de tiempo tiene `N` elementos. Los simuladores tambien aceptan temporalmente la disposicion antigua `N x 2` y la convierten, evitando errores de multiplicacion matricial.


### Motores

```math
G_{PAN}(s) = 632.5/(s^2 + 25.33s + 641.1)
```

```math
G_{TILT}(s) = 627.3/(s^2 + 25.10s + 633.8)
```

Ambos motores se representan en espacio de estados y se discretizan mediante ZOH con `Tm = 0.02 s`. La discretizacion se calcula con `expm` sobre una matriz aumentada, por lo que no requiere `tf`, `ss`, `ssdata` ni `c2d` de Control System Toolbox.

### Sensores

El Jacobiano de diseño publicado en el informe es:

```matlab
J = [-0.06485802, -0.02230000;
     -0.06270000, -0.01687204];
```

El error normalizado se calcula localmente como:

```matlab
e = J*(thetaSource - thetaHead);
```

Los angulos internos se expresan en radianes. Los ADC mostrados durante las simulaciones dinamicas se reconstruyen idealmente desde el Jacobiano y un nivel total constante. **No son lecturas experimentales nuevas ni un modelo optico no lineal completo.** Las mediciones reales del CSV se presentan por separado en las graficas de calibracion.

### Controlador

Se utilizan las ganancias del controlador integral multivariable regularizado del informe:

```matlab
KR = [191.2124, -295.2918;
      -782.4616, 797.9920];
KD = Tm*KR;
```

Con `Tm = 0.02 s`, la matriz incremental discreta es aproximadamente:

```matlab
KD = [  3.8242,  -5.9058;
      -15.6492,  15.9598];
```

El modelo aumentado discreto debe tener todos sus polos dentro del circulo unitario. El programa calcula y muestra el radio espectral antes de ejecutar los escenarios. Como comprobacion numerica independiente de las matrices reportadas, el radio espectral nominal es aproximadamente `0.9073`; las respuestas al escalon MIMO nominales presentan tiempos de establecimiento cercanos a `0.52 s` en PAN y `0.84 s` en TILT, coherentes con el informe.

## 6. Alcance y advertencias de modelado

1. El controlador publicado fue disenado con el Jacobiano del informe. El programa conserva ese Jacobiano por defecto. Tambien calcula un Jacobiano local desde los CSV para comparacion. Activar `UseMeasuredJacobian` cambia el modelo del lazo y requiere volver a verificar o redisenar las ganancias.
2. El informe y los archivos de caracterizacion utilizan cuatro LDR. El README general del repositorio tambien menciona fototransistores infrarrojos como seleccion propuesta. Estos modelos solo son validos para la calibracion LDR documentada; al cambiar el sensor se debe repetir la caracterizacion.
3. El modelo de motores es el modelo equivalente de posicion de los AX-12A con su control interno, no el modelo electrico de un motor DC sin controlador.
4. Los limites mecanicos finales del cabezal no aparecen cuantificados en el informe. Por eso los limites estan desactivados por defecto y no se asignan valores fisicos arbitrarios. Configurar `p.actuator` antes de activar limites.
5. La banda muerta esta desactivada por defecto, porque el informe indica que debe incorporarse y validarse. Configurarla solo con umbrales respaldados por pruebas.
6. La cuarta prueba usa una secuencia inicial propuesta en `Configuracion/parametros_girasol.m`. Los instantes y angulos son editables y no representan mediciones experimentales.
7. La simulacion sin controlador externo aplica la referencia de la fuente directamente a los actuadores para construir una linea base. No significa que el equipo real conozca la posicion angular de la fuente sin sensores.

## 7. Estructura de archivos

| Carpeta | Responsabilidad |
|---|---|
| `Configuracion/` | Parametros y escenarios globales |
| `Modelos/` | Motores, calibracion y modelo de sensores |
| `Control/` | Controlador MIMO discreto |
| `Escenarios/` | Cuatro pruebas de referencia |
| `Simulacion/` | Simuladores pre y post controlador |
| `Analisis/` | Metricas y estabilidad |
| `Graficas/` | Figuras de sensores, motores y sistema |
| `Resultados/` | Archivos MAT, CSV y figuras generadas |

## 8. Resultados generados

Al ejecutar `main_simulaciones`, la carpeta `Resultados/` recibe:

- `resultados_simulaciones.mat`: estructuras completas con senales, parametros, calibracion y resultados.
- `metricas_comparativas.csv`: metricas pre y post controlador para las cuatro pruebas.
- `Figuras/`: graficas de sensores, motores, seguimiento, errores, ADC reconstruidos y acciones de control.

## 9. Compatibilidad de MATLAB

El modelo de motores usa matrices de espacio de estados construidas directamente y discretizacion ZOH mediante `expm`. Estas operaciones, junto con `eig`, son funciones de MATLAB base. Si MATLAB muestra un error que solicita `Control System Toolbox`, compruebe que esta usando la version actualizada de `Modelos/modelo_motores.m` y que no esta ejecutando una copia antigua del directorio.

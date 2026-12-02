
// ============================================================
// PROYECTO EL GIRASOL
// Sistema de seguimiento automatico de una fuente luminosa
// Controlador MIMO-I regularizado
// ArbotiX-M + 2 Dynamixel AX-12A + 4 sensores LDR
// ============================================================

#include <ax12.h>
#include <BioloidController.h>
#include <math.h>

// ============================================================
// 1. CONFIGURACION DE COMUNICACION
// ============================================================

BioloidController bioloid = BioloidController(1000000);

// ============================================================
// 2. CONFIGURACION DE LOS SENSORES
// ============================================================

const int PIN_S1 = A0;
const int PIN_S2 = A1;
const int PIN_S3 = A2;
const int PIN_S4 = A3;

// Offsets de oscuridad

const float O1 = 4.18;
const float O2 = 33.03;
const float O3 = 94.38;
const float O4 = 127.30;

// Ganancias de compensacion

const float G1 = 0.879711;
const float G2 = 0.891191;
const float G3 = 1.081451;
const float G4 = 1.224761;

// Offsets de calibracion angular

float EX0 = 0.0;
float EY0 = 0.0;

// Lecturas ADC

float S1 = 0.0;
float S2 = 0.0;
float S3 = 0.0;
float S4 = 0.0;

// Lecturas compensadas

float U1 = 0.0;
float U2 = 0.0;
float U3 = 0.0;
float U4 = 0.0;

// Errores sensoriales

float EXraw = 0.0;
float EYraw = 0.0;

float errorX = 0.0;
float errorY = 0.0;

const float EPSILON = 0.000001;

bool sensoresValidos = false;

// ============================================================
// 3. CONFIGURACION DE LOS MOTORES
// ============================================================

const int ID_PAN = 1;
const int ID_TILT = 2;

// Posiciones centrales

const int CENTRO_PAN = 512;
const int CENTRO_TILT = 512;

// Rango nominal completo de los Dynamixel AX-12A
// Ajustar si existen restricciones mecanicas.

const int PAN_MIN = 0;
const int PAN_MAX = 1023;

const int TILT_MIN = 0;
const int TILT_MAX = 1023;

// Sentidos de movimiento

const int SENTIDO_PAN = -1;
const int SENTIDO_TILT = 1;

// Conversion de grados a unidades Dynamixel

const float UNIDADES_POR_GRADO = 1023.0 / 300.0;

// Referencias de posicion

int posicionPan = CENTRO_PAN;
int posicionTilt = CENTRO_TILT;

// Ultimas referencias enviadas

int ultimoPan = CENTRO_PAN;
int ultimoTilt = CENTRO_TILT;

bool referenciaEnviada = false;

// ============================================================
// 4. CONFIGURACION DEL CONTROLADOR MIMO-I
// ============================================================

// Periodo de muestreo: 20 ms

const unsigned long TM_US = 20000UL;
const float TM = 0.02;

// Matriz continua original del controlador regularizado

const float KR11 = 191.2124;
const float KR12 = -295.2918;

const float KR21 = -782.4616;
const float KR22 = 797.9920;

// Conversion de radianes a grados

const float RAD_A_GRADOS = 180.0 / 3.141592653589793;

// Matriz discreta expresada en grados

const float K11 = KR11 * TM * RAD_A_GRADOS;
const float K12 = KR12 * TM * RAD_A_GRADOS;

const float K21 = KR21 * TM * RAD_A_GRADOS;
const float K22 = KR22 * TM * RAD_A_GRADOS;

// Factor de ganancias
// ALPHA = 1 utiliza el controlador original completo.

const float ALPHA = 0.10;

// Estados del controlador integral

float thetaPan = 0.0;
float thetaTilt = 0.0;

// Incrementos angulares

float deltaPan = 0.0;
float deltaTilt = 0.0;

// Indicadores de saturacion

bool saturacionPan = false;
bool saturacionTilt = false;

// ============================================================
// 5. CONFIGURACION DE LA CALIBRACION
// ============================================================

// Tiempo de estabilizacion: 30 segundos

const unsigned long ESTABILIZACION_MS = 30000UL;

// Tiempo maximo de calibracion: 45 segundos

const unsigned long TIMEOUT_CAL_MS = 45000UL;

// Numero de muestras consecutivas validas

const int NUM_MUESTRAS = 100;

// Estados de calibracion

bool calibrado = false;
bool calibrando = false;
bool tomandoMuestras = false;

unsigned long inicioCalibracion = 0;

// Acumuladores de errores

float sumaEX = 0.0;
float sumaEY = 0.0;

int muestrasCal = 0;

// ============================================================
// 6. CONFIGURACION TEMPORAL Y ESTADOS
// ============================================================

bool controlActivo = false;
bool monitoreoActivo = false;

// Temporizador de adquisicion y control

unsigned long tiempoAdquisicion = 0;

// Temporizador independiente del monitoreo

unsigned long tiempoMonitor = 0;

// Periodo de monitoreo: 1 segundo

const unsigned long MONITOR_MS = 1000UL;

// ============================================================
// 7. ADQUISICION DE LOS SENSORES
// ============================================================

bool leerSensores()
{
    // Lectura de los cuatro canales analogicos

    S1 = analogRead(PIN_S1);
    S2 = analogRead(PIN_S2);
    S3 = analogRead(PIN_S3);
    S4 = analogRead(PIN_S4);

    // Compensacion de oscuridad y ganancia

    U1 = G1 * (S1 - O1);
    U2 = G2 * (S2 - O2);
    U3 = G3 * (S3 - O3);
    U4 = G4 * (S4 - O4);

    // Validacion de las lecturas compensadas

    if (U1 < 0.0 || U2 < 0.0 ||
        U3 < 0.0 || U4 < 0.0)
    {
        sensoresValidos = false;
        return false;
    }

    float suma = U1 + U2 + U3 + U4;

    if (suma <= EPSILON)
    {
        sensoresValidos = false;
        return false;
    }

    // Calculo de los errores normalizados

    EXraw = (U1 + U3 - U2 - U4) / suma;

    EYraw = (U1 + U2 - U3 - U4) / suma;

    // Compensacion del punto de equilibrio

    errorX = EXraw - EX0;
    errorY = EYraw - EY0;

    sensoresValidos = true;

    return true;
}

// ============================================================
// 8. CONTROLADOR MIMO-I REGULARIZADO
// ============================================================

void calcularControlador()
{
    // Incrementos angulares mediante Euler hacia adelante

    deltaPan = ALPHA *
               (K11 * errorX + K12 * errorY);

    deltaTilt = ALPHA *
                (K21 * errorX + K22 * errorY);

    // Integracion discreta

    thetaPan += deltaPan;
    thetaTilt += deltaTilt;
}

// ============================================================
// 9. CONVERSION Y LIMITACION DE POSICIONES
// ============================================================

void actualizarPosiciones()
{
    // Conversion de referencias angulares a unidades AX-12A

    float objetivoPan =
        CENTRO_PAN +
        SENTIDO_PAN * thetaPan * UNIDADES_POR_GRADO;

    float objetivoTilt =
        CENTRO_TILT +
        SENTIDO_TILT * thetaTilt * UNIDADES_POR_GRADO;

    // Deteccion de saturacion

    saturacionPan =
        objetivoPan < PAN_MIN ||
        objetivoPan > PAN_MAX;

    saturacionTilt =
        objetivoTilt < TILT_MIN ||
        objetivoTilt > TILT_MAX;

    // Limitacion de las referencias

    objetivoPan = constrain(
        objetivoPan,
        PAN_MIN,
        PAN_MAX
    );

    objetivoTilt = constrain(
        objetivoTilt,
        TILT_MIN,
        TILT_MAX
    );

    // Limitacion de los estados del integrador
    // Evita acumulacion fuera del rango permitido.

    thetaPan =
        (objetivoPan - CENTRO_PAN) /
        (SENTIDO_PAN * UNIDADES_POR_GRADO);

    thetaTilt =
        (objetivoTilt - CENTRO_TILT) /
        (SENTIDO_TILT * UNIDADES_POR_GRADO);

    // Conversion a posiciones enteras

    posicionPan = (int)(objetivoPan + 0.5);

    posicionTilt = (int)(objetivoTilt + 0.5);
}

// ============================================================
// 10. ENVIO DE REFERENCIAS A LOS MOTORES
// ============================================================

void moverMotores()
{
    SetPosition(ID_PAN, posicionPan);
    SetPosition(ID_TILT, posicionTilt);

    // Almacenar las ultimas referencias enviadas

    ultimoPan = posicionPan;
    ultimoTilt = posicionTilt;

    referenciaEnviada = true;
}

// ============================================================
// 11. DETENCION DEL SEGUIMIENTO
// ============================================================

void detenerControlador()
{
    controlActivo = false;

    // Conservar la ultima referencia enviada.
    // Descartar cualquier referencia pendiente.

    posicionPan = ultimoPan;
    posicionTilt = ultimoTilt;

    thetaPan =
        (ultimoPan - CENTRO_PAN) /
        (SENTIDO_PAN * UNIDADES_POR_GRADO);

    thetaTilt =
        (ultimoTilt - CENTRO_TILT) /
        (SENTIDO_TILT * UNIDADES_POR_GRADO);

    deltaPan = 0.0;
    deltaTilt = 0.0;

    saturacionPan = false;
    saturacionTilt = false;

    // El monitoreo y la adquisicion permanecen independientes.
    // Los motores mantienen su ultima referencia.
}

// ============================================================
// 12. CANCELACION DE LA CALIBRACION
// ============================================================

void cancelarCalibracion()
{
    if (calibrando)
    {
        calibrando = false;
        calibrado = false;
        tomandoMuestras = false;

        Serial.println(F("Calibracion cancelada."));
    }
}

// ============================================================
// 13. CENTRADO DE LOS MOTORES
// ============================================================

void regresarCentro()
{
    detenerControlador();

    cancelarCalibracion();

    // Reiniciar las referencias angulares

    thetaPan = 0.0;
    thetaTilt = 0.0;

    actualizarPosiciones();

    // Habilitar el torque

    TorqueOn(ID_PAN);
    TorqueOn(ID_TILT);

    // Enviar las posiciones centrales

    moverMotores();

    Serial.println(
        F("Centro comandado. Seguimiento detenido.")
    );
}

// ============================================================
// 14. INICIO DE LA CALIBRACION
// ============================================================

void iniciarCalibracion()
{
    detenerControlador();

    regresarCentro();

    calibrado = false;
    calibrando = true;
    tomandoMuestras = false;

    // Reiniciar los offsets angulares

    EX0 = 0.0;
    EY0 = 0.0;

    // Reiniciar los acumuladores

    sumaEX = 0.0;
    sumaEY = 0.0;

    muestrasCal = 0;

    inicioCalibracion = millis();

    Serial.println();
    Serial.println(F("=============================="));
    Serial.println(F("CALIBRACION DEL CENTRO"));
    Serial.println(F("=============================="));

    Serial.println(F("Mantener la fuente centrada."));
    Serial.println(F("No mover la fuente luminosa."));

    Serial.println(
        F("Estabilizando durante 30 segundos...")
    );

    Serial.println(
        F("Adquisicion continua activa cada 20 ms.")
    );

    Serial.println(F("=============================="));
}

// ============================================================
// 15. EJECUCION DE LA CALIBRACION
// ============================================================

void ejecutarCalibracion()
{
    if (!calibrando)
    {
        return;
    }

    unsigned long ahora = millis();

    unsigned long tiempoTranscurrido =
        ahora - inicioCalibracion;

    // Verificar el tiempo maximo de calibracion

    if (tiempoTranscurrido >= TIMEOUT_CAL_MS)
    {
        calibrando = false;
        calibrado = false;
        tomandoMuestras = false;

        Serial.println();

        Serial.println(
            F("ERROR: Calibracion incompleta.")
        );

        Serial.println(F("Revisar los sensores."));

        return;
    }

    // Esperar la estabilizacion de los sensores

    if (tiempoTranscurrido < ESTABILIZACION_MS)
    {
        return;
    }

    // Iniciar la acumulacion de muestras

    if (!tomandoMuestras)
    {
        tomandoMuestras = true;

        Serial.println();

        Serial.println(
            F("Estabilizacion finalizada.")
        );

        Serial.println(
            F("Adquiriendo 100 muestras...")
        );
    }

    // Reiniciar la acumulacion si una muestra es invalida

    if (!sensoresValidos)
    {
        sumaEX = 0.0;
        sumaEY = 0.0;

        muestrasCal = 0;

        return;
    }

    // Utilizar la ultima adquisicion disponible

    sumaEX += EXraw;
    sumaEY += EYraw;

    muestrasCal++;

    // Calcular los offsets de calibracion

    if (muestrasCal >= NUM_MUESTRAS)
    {
        EX0 = sumaEX / muestrasCal;
        EY0 = sumaEY / muestrasCal;

        errorX = EXraw - EX0;
        errorY = EYraw - EY0;

        calibrando = false;
        calibrado = true;
        tomandoMuestras = false;

        Serial.println();
        Serial.println(F("=============================="));
        Serial.println(F("CALIBRACION FINALIZADA"));
        Serial.println(F("=============================="));

        Serial.print(F("Muestras utilizadas: "));
        Serial.println(muestrasCal);

        Serial.print(F("EX0 = "));
        Serial.println(EX0, 6);

        Serial.print(F("EY0 = "));
        Serial.println(EY0, 6);

        Serial.println();
        Serial.println(F("Errores actuales:"));

        Serial.print(F("EX = "));
        Serial.println(errorX, 6);

        Serial.print(F("EY = "));
        Serial.println(errorY, 6);

        Serial.println();

        Serial.println(
            F("Enviar S para verificar errores.")
        );

        Serial.println(
            F("Enviar I para iniciar seguimiento.")
        );

        Serial.println(F("=============================="));
    }
}

// ============================================================
// 16. ACTIVACION DEL SEGUIMIENTO AUTOMATICO
// ============================================================

void iniciarControlador()
{
    // Verificar el estado actual

    if (controlActivo)
    {
        Serial.println(
            F("El controlador ya esta activo.")
        );

        return;
    }

    // No iniciar durante la calibracion

    if (calibrando)
    {
        Serial.println(
            F("Esperar fin de calibracion.")
        );

        return;
    }

    // Verificar que exista una calibracion valida

    if (!calibrado)
    {
        Serial.println(
            F("ERROR: Calibrar primero con R.")
        );

        return;
    }

    // Verificar la validez de los sensores

    if (!sensoresValidos)
    {
        Serial.println(
            F("ERROR: Sensores invalidos.")
        );

        return;
    }

    // Habilitar el torque de ambos motores

    TorqueOn(ID_PAN);
    TorqueOn(ID_TILT);

    deltaPan = 0.0;
    deltaTilt = 0.0;

    saturacionPan = false;
    saturacionTilt = false;

    Serial.println();

    Serial.println(
        F("Controlador MIMO-I activado.")
    );

    Serial.print(F("ALPHA = "));
    Serial.println(ALPHA, 4);

    controlActivo = true;
}

// ============================================================
// 17. CICLO DE ADQUISICION Y CONTROL
// ============================================================

void ejecutarAdquisicion()
{
    unsigned long ahora = micros();

    // Verificar el periodo de muestreo

    if (ahora - tiempoAdquisicion < TM_US)
    {
        return;
    }

    tiempoAdquisicion = ahora;

    // Adquisicion continua de los sensores

    leerSensores();

    // Ejecutar la calibracion cuando corresponda

    if (calibrando)
    {
        ejecutarCalibracion();

        return;
    }

    // Ejecutar el seguimiento automatico

    if (controlActivo)
    {
        // Detener el control ante lecturas invalidas

        if (!sensoresValidos)
        {
            detenerControlador();

            Serial.println(
                F("ERROR: Control detenido por sensores invalidos.")
            );

            return;
        }

        // Aplicar la referencia calculada anteriormente

        moverMotores();

        // Calcular la referencia de la siguiente iteracion

        calcularControlador();

        // Convertir y limitar las nuevas referencias

        actualizarPosiciones();
    }
}

// ============================================================
// 18. VISUALIZACION DE DATOS
// ============================================================

void mostrarDatos()
{
    // Tiempo transcurrido desde el encendido

    Serial.print(F("T: "));
    Serial.print(millis());

    // Lecturas de los sensores

    Serial.print(F(" | S1: "));
    Serial.print(S1, 0);

    Serial.print(F(" | S2: "));
    Serial.print(S2, 0);

    Serial.print(F(" | S3: "));
    Serial.print(S3, 0);

    Serial.print(F(" | S4: "));
    Serial.print(S4, 0);

    // Errores sensoriales compensados

    if (sensoresValidos)
    {
        Serial.print(F(" | EX: "));
        Serial.print(errorX, 6);

        Serial.print(F(" | EY: "));
        Serial.print(errorY, 6);
    }
    else
    {
        Serial.print(F(" | SENSORES INVALIDOS"));
    }

    // Ultimas referencias angulares enviadas

    if (referenciaEnviada)
    {
        Serial.print(F(" | PAN ref: "));

        Serial.print(
            (ultimoPan - CENTRO_PAN) /
            (SENTIDO_PAN * UNIDADES_POR_GRADO),
            2
        );

        Serial.print(F(" | TILT ref: "));

        Serial.print(
            (ultimoTilt - CENTRO_TILT) /
            (SENTIDO_TILT * UNIDADES_POR_GRADO),
            2
        );
    }
    else
    {
        Serial.print(F(" | Sin referencia enviada"));
    }

    // Indicadores de limitacion angular

    if (saturacionPan)
    {
        Serial.print(F(" | LIM PAN"));
    }

    if (saturacionTilt)
    {
        Serial.print(F(" | LIM TILT"));
    }

    // Estado actual del sistema

    if (calibrando)
    {
        Serial.println(F(" | CALIBRANDO"));
    }
    else if (controlActivo)
    {
        Serial.println(F(" | SIGUIENDO"));
    }
    else if (!calibrado)
    {
        Serial.println(F(" | SIN CALIBRAR"));
    }
    else
    {
        Serial.println(F(" | DETENIDO"));
    }
}

// ============================================================
// 19. MONITOREO SERIAL INDEPENDIENTE
// ============================================================

void ejecutarMonitoreo()
{
    if (!monitoreoActivo)
    {
        return;
    }

    unsigned long ahora = millis();

    if (ahora - tiempoMonitor >= MONITOR_MS)
    {
        tiempoMonitor = ahora;

        // Mostrar las ultimas lecturas disponibles.
        // No realizar nuevas adquisiciones del ADC.

        mostrarDatos();
    }
}

// ============================================================
// 20. MENU PRINCIPAL
// ============================================================

void mostrarMenu()
{
    Serial.println();

    Serial.println(
        F("=== EL GIRASOL | MIMO-I ===")
    );

    Serial.println(F("C: Centrar y detener"));
    Serial.println(F("R: Calibrar centro"));
    Serial.println(F("I: Iniciar seguimiento"));
    Serial.println(F("P: Detener seguimiento"));
    Serial.println(F("S/N: Activar/desactivar monitoreo"));
    Serial.println(F("M: Menu y estado"));

    // Rango de operacion de Pan

    Serial.print(F("PAN (unidades): "));
    Serial.print(PAN_MIN);

    Serial.print(F(" a "));
    Serial.println(PAN_MAX);

    // Rango de operacion de Tilt

    Serial.print(F("TILT (unidades): "));
    Serial.print(TILT_MIN);

    Serial.print(F(" a "));
    Serial.println(TILT_MAX);

    // Informacion general

    Serial.println(
        F("Centro: 512 | Bus: 1 Mbps | Serial: 115200")
    );

    Serial.println(
        F("Muestreo: 20 ms | Monitor: 1000 ms")
    );

    Serial.println(
        F("Calibracion: 30 s + 100 muestras")
    );

    Serial.print(F("ALPHA: "));
    Serial.println(ALPHA, 4);

    // Offsets de calibracion

    Serial.print(F("EX0: "));
    Serial.print(EX0, 6);

    Serial.print(F(" | EY0: "));
    Serial.println(EY0, 6);

    // Estado del monitoreo

    Serial.print(F("Monitoreo: "));

    Serial.println(
        monitoreoActivo ? F("ON") : F("OFF")
    );

    // Mostrar el estado actual del sistema

    mostrarDatos();
}

// ============================================================
// 21. PROCESAMIENTO DE COMANDOS
// ============================================================

void revisarComandos()
{
    if (Serial.available() <= 0)
    {
        return;
    }

    char comando = Serial.read();

    // Ignorar caracteres de fin de linea

    if (comando == '\n' || comando == '\r')
    {
        return;
    }

    switch (comando)
    {
        // Centrar ambos motores

        case 'C':
        case 'c':

            regresarCentro();

            break;

        // Calibrar el centro

        case 'R':
        case 'r':

            iniciarCalibracion();

            break;

        // Iniciar o reanudar el seguimiento

        case 'I':
        case 'i':

            iniciarControlador();

            break;

        // Detener el seguimiento

        case 'P':
        case 'p':

            detenerControlador();

            cancelarCalibracion();

            Serial.println(
                F("Controlador detenido.")
            );

            break;

        // Activar el monitoreo

        case 'S':
        case 's':

            monitoreoActivo = true;

            tiempoMonitor = millis();

            Serial.println(
                F("Monitoreo activado.")
            );

            break;

        // Desactivar el monitoreo

        case 'N':
        case 'n':

            monitoreoActivo = false;

            Serial.println(
                F("Monitoreo desactivado.")
            );

            break;

        // Mostrar el menu principal

        case 'M':
        case 'm':

            mostrarMenu();

            break;

        // Comando no reconocido

        default:

            Serial.println(
                F("Comando desconocido.")
            );

            break;
    }
}

// ============================================================
// 22. CONFIGURACION INICIAL
// ============================================================

void setup()
{
    // Comunicacion con el monitor serial

    Serial.begin(115200);

    // Configuracion de las entradas analogicas

    pinMode(PIN_S1, INPUT);
    pinMode(PIN_S2, INPUT);
    pinMode(PIN_S3, INPUT);
    pinMode(PIN_S4, INPUT);

    // Estados iniciales

    controlActivo = false;
    monitoreoActivo = false;

    calibrado = false;
    calibrando = false;
    tomandoMuestras = false;

    // Mostrar el menu principal

    mostrarMenu();

    Serial.println(F("Sistema preparado."));

    Serial.println(
        F("Adquisicion continua de sensores habilitada.")
    );

    Serial.println(
        F("Enviar C para centrar los motores.")
    );

    Serial.println(
        F("Enviar S para visualizar los datos.")
    );

    // Inicializacion de temporizadores

    tiempoAdquisicion = micros();
    tiempoMonitor = millis();
}

// ============================================================
// 23. BUCLE PRINCIPAL
// ============================================================

void loop()
{
    // Procesar comandos del usuario

    revisarComandos();

    // Adquisicion continua, calibracion y control

    ejecutarAdquisicion();

    // Monitoreo independiente del sistema

    ejecutarMonitoreo();
}

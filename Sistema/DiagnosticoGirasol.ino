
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

const int CENTRO_PAN = 512;
const int CENTRO_TILT = 512;

// Limites angulares: +/- 30 grados

const int PAN_MIN = 410;
const int PAN_MAX = 614;

const int TILT_MIN = 410;
const int TILT_MAX = 614;

// Sentidos de movimiento

const int SENTIDO_PAN = -1;
const int SENTIDO_TILT = -1;

// Conversion de grados a unidades Dynamixel

const float UNIDADES_POR_GRADO = 1023.0 / 300.0;

int posicionPan = CENTRO_PAN;
int posicionTilt = CENTRO_TILT;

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

// Factor experimental de ganancias

const float ALPHA = 1;

// Estados del controlador

float thetaPan = 0.0;
float thetaTilt = 0.0;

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

// Tiempo maximo permitido para la calibracion

const unsigned long TIMEOUT_CAL_MS = 45000UL;

// Numero de muestras utilizadas

const int NUM_MUESTRAS = 100;

bool calibrado = false;
bool calibrando = false;
bool tomandoMuestras = false;

unsigned long inicioCalibracion = 0;

float sumaEX = 0.0;
float sumaEY = 0.0;

int muestrasCal = 0;

// ============================================================
// 6. CONFIGURACION TEMPORAL Y ESTADOS
// ============================================================

bool controlActivo = false;
bool monitoreoActivo = false;

// Temporizador independiente de adquisicion

unsigned long tiempoAdquisicion = 0;

// Temporizador independiente del monitoreo

unsigned long tiempoMonitor = 0;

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
// 8. CALCULO DEL CONTROLADOR MIMO-I
// ============================================================

void calcularControlador()
{
    // Incrementos angulares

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

    // Limitacion de posiciones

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

    thetaPan =
        (objetivoPan - CENTRO_PAN) /
        (SENTIDO_PAN * UNIDADES_POR_GRADO);

    thetaTilt =
        (objetivoTilt - CENTRO_TILT) /
        (SENTIDO_TILT * UNIDADES_POR_GRADO);

    // Conversion a unidades Dynamixel

    posicionPan = (int)(objetivoPan + 0.5);

    posicionTilt = (int)(objetivoTilt + 0.5);
}

// ============================================================
// 10. ENVIO DE POSICIONES A LOS MOTORES
// ============================================================

void moverMotores()
{
    SetPosition(ID_PAN, posicionPan);

    SetPosition(ID_TILT, posicionTilt);
}

// ============================================================
// 11. DETENCION DEL CONTROLADOR
// ============================================================

void detenerControlador()
{
    controlActivo = false;
    monitoreoActivo = false;

    deltaPan = 0.0;
    deltaTilt = 0.0;

    saturacionPan = false;
    saturacionTilt = false;

    // La adquisicion de sensores permanece activa.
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

        Serial.println("Calibracion cancelada.");
    }
}

// ============================================================
// 13. MOVIMIENTOS MANUALES
// ============================================================

void posicionManual(float pan, float tilt)
{
    detenerControlador();
    cancelarCalibracion();

    thetaPan = pan;
    thetaTilt = tilt;

    actualizarPosiciones();

    TorqueOn(ID_PAN);
    TorqueOn(ID_TILT);

    moverMotores();

    Serial.print("Posicion objetivo PAN: ");
    Serial.print(thetaPan, 3);

    Serial.print(" | TILT: ");
    Serial.println(thetaTilt, 3);
}

void regresarCentro()
{
    posicionManual(0.0, 0.0);

    Serial.println("Posicion central comandada.");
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

    // Reinicio de los offsets angulares

    EX0 = 0.0;
    EY0 = 0.0;

    // Reinicio de acumuladores

    sumaEX = 0.0;
    sumaEY = 0.0;

    muestrasCal = 0;

    inicioCalibracion = millis();

    Serial.println();
    Serial.println("==============================");
    Serial.println("CALIBRACION DEL CENTRO");
    Serial.println("==============================");

    Serial.println("Mantener la fuente centrada.");
    Serial.println("No mover la fuente luminosa.");

    Serial.println(
        "Estabilizando durante 30 segundos..."
    );

    Serial.println(
        "Adquisicion continua activa cada 20 ms."
    );

    Serial.println("==============================");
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

    // Verificacion del tiempo maximo

    if (tiempoTranscurrido >= TIMEOUT_CAL_MS)
    {
        calibrando = false;
        calibrado = false;
        tomandoMuestras = false;

        Serial.println();
        Serial.println("ERROR: Calibracion incompleta.");
        Serial.println("Revisar los sensores.");

        return;
    }

    // Esperar la estabilizacion.
    // Los sensores siguen siendo leidos cada 20 ms.

    if (tiempoTranscurrido < ESTABILIZACION_MS)
    {
        return;
    }

    // Inicio de la acumulacion de muestras

    if (!tomandoMuestras)
    {
        tomandoMuestras = true;

        Serial.println();
        Serial.println("Estabilizacion finalizada.");
        Serial.println("Adquiriendo 100 muestras...");
    }

    // Si una muestra es invalida, reiniciar la
    // acumulacion para obtener muestras consecutivas.

    if (!sensoresValidos)
    {
        sumaEX = 0.0;
        sumaEY = 0.0;

        muestrasCal = 0;

        return;
    }

    // Utilizar la ultima adquisicion realizada.
    // No llamar nuevamente a analogRead().

    sumaEX += EXraw;
    sumaEY += EYraw;

    muestrasCal++;

    // Finalizacion de la calibracion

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
        Serial.println("==============================");
        Serial.println("CALIBRACION FINALIZADA");
        Serial.println("==============================");

        Serial.print("Muestras utilizadas: ");
        Serial.println(muestrasCal);

        Serial.print("EX0 = ");
        Serial.println(EX0, 6);

        Serial.print("EY0 = ");
        Serial.println(EY0, 6);

        Serial.println();
        Serial.println("Errores actuales:");

        Serial.print("EX = ");
        Serial.println(errorX, 6);

        Serial.print("EY = ");
        Serial.println(errorY, 6);

        Serial.println();
        Serial.println("Enviar S para verificar errores.");
        Serial.println("Enviar I para iniciar seguimiento.");

        Serial.println("==============================");
    }
}

// ============================================================
// 16. ACTIVACION DEL CONTROLADOR
// ============================================================

void iniciarControlador()
{
    if (controlActivo)
    {
        Serial.println(
            "El controlador ya esta activo."
        );

        return;
    }

    if (calibrando)
    {
        Serial.println(
            "Esperar fin de calibracion."
        );

        return;
    }

    if (!calibrado)
    {
        Serial.println(
            "ERROR: Calibrar primero con R."
        );

        return;
    }

    // Utilizar la ultima adquisicion disponible

    if (!sensoresValidos)
    {
        Serial.println(
            "ERROR: Sensores invalidos."
        );

        return;
    }

    TorqueOn(ID_PAN);
    TorqueOn(ID_TILT);

    deltaPan = 0.0;
    deltaTilt = 0.0;

    saturacionPan = false;
    saturacionTilt = false;

    Serial.println();
    Serial.println("Controlador MIMO-I activado.");

    Serial.print("ALPHA = ");
    Serial.println(ALPHA, 4);

    controlActivo = true;
}

// ============================================================
// 17. CICLO DE ADQUISICION Y CONTROL
// ============================================================

void ejecutarAdquisicion()
{
    unsigned long ahora = micros();

    if (ahora - tiempoAdquisicion < TM_US)
    {
        return;
    }

    tiempoAdquisicion = ahora;

    // --------------------------------------------------------
    // PASO 1: Adquirir sensores siempre.
    // --------------------------------------------------------

    leerSensores();

    // --------------------------------------------------------
    // PASO 2: Ejecutar calibracion si corresponde.
    // --------------------------------------------------------

    if (calibrando)
    {
        ejecutarCalibracion();

        return;
    }

    // --------------------------------------------------------
    // PASO 3: Ejecutar controlador si esta activo.
    // --------------------------------------------------------

    if (controlActivo)
    {
        if (!sensoresValidos)
        {
            detenerControlador();

            Serial.println(
                "ERROR: Control detenido por sensores invalidos."
            );

            return;
        }

        // Aplicar referencia calculada anteriormente

        moverMotores();

        // Calcular referencia de la siguiente iteracion

        calcularControlador();

        actualizarPosiciones();
    }
}

// ============================================================
// 18. VISUALIZACION DE LAS MATRICES
// ============================================================

void mostrarMatrices()
{
    Serial.println();
    Serial.println("==============================");
    Serial.println("MATRIZ CONTINUA ORIGINAL");
    Serial.println("==============================");

    Serial.print(KR11, 4);
    Serial.print(" , ");
    Serial.println(KR12, 4);

    Serial.print(KR21, 4);
    Serial.print(" , ");
    Serial.println(KR22, 4);

    Serial.println();
    Serial.println("MATRIZ DISCRETA EN GRADOS:");

    Serial.print(K11, 4);
    Serial.print(" , ");
    Serial.println(K12, 4);

    Serial.print(K21, 4);
    Serial.print(" , ");
    Serial.println(K22, 4);

    Serial.println();
    Serial.println("MATRIZ EFECTIVA CON ALPHA:");

    Serial.print(ALPHA * K11, 4);
    Serial.print(" , ");
    Serial.println(ALPHA * K12, 4);

    Serial.print(ALPHA * K21, 4);
    Serial.print(" , ");
    Serial.println(ALPHA * K22, 4);

    Serial.println("==============================");
}

// ============================================================
// 19. VISUALIZACION DE DATOS
// ============================================================

void mostrarDatos()
{
    Serial.print("T: ");
    Serial.print(millis());

    Serial.print(" | S1: ");
    Serial.print(S1, 0);

    Serial.print(" | S2: ");
    Serial.print(S2, 0);

    Serial.print(" | S3: ");
    Serial.print(S3, 0);

    Serial.print(" | S4: ");
    Serial.print(S4, 0);

    if (!sensoresValidos)
    {
        Serial.println(" | SENSORES INVALIDOS");

        return;
    }

    Serial.print(" | EXraw: ");
    Serial.print(EXraw, 6);

    Serial.print(" | EYraw: ");
    Serial.print(EYraw, 6);

    Serial.print(" | EX: ");
    Serial.print(errorX, 6);

    Serial.print(" | EY: ");
    Serial.print(errorY, 6);

    Serial.print(" | DPAN: ");
    Serial.print(deltaPan, 4);

    Serial.print(" | DTILT: ");
    Serial.print(deltaTilt, 4);

    Serial.print(" | PAN: ");
    Serial.print(thetaPan, 3);

    Serial.print(" | TILT: ");
    Serial.print(thetaTilt, 3);

    Serial.print(" | POS1: ");
    Serial.print(posicionPan);

    Serial.print(" | POS2: ");
    Serial.print(posicionTilt);

    if (saturacionPan)
    {
        Serial.print(" | SAT PAN");
    }

    if (saturacionTilt)
    {
        Serial.print(" | SAT TILT");
    }

    // Estado actual del sistema

    if (calibrando)
    {
        if (!tomandoMuestras)
        {
            Serial.print(" | ESTABILIZANDO: ");

            Serial.print(
                (millis() - inicioCalibracion) / 1000UL
            );

            Serial.println("/30 s");
        }
        else
        {
            Serial.print(" | CALIBRANDO: ");

            Serial.print(muestrasCal);

            Serial.print("/");

            Serial.println(NUM_MUESTRAS);
        }
    }
    else if (controlActivo)
    {
        Serial.println(" | ACTIVO");
    }
    else if (!calibrado)
    {
        Serial.println(" | SIN CALIBRAR");
    }
    else
    {
        Serial.println(" | DETENIDO");
    }
}

// ============================================================
// 20. MONITOREO SERIAL INDEPENDIENTE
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

        // Imprimir la ultima adquisicion disponible.
        // No realizar nuevas lecturas de sensores.

        mostrarDatos();
    }
}

// ============================================================
// 21. MENU PRINCIPAL
// ============================================================

void mostrarMenu()
{
    Serial.println();
    Serial.println("==============================");
    Serial.println("PROYECTO EL GIRASOL");
    Serial.println("Controlador MIMO-I regularizado");
    Serial.println("==============================");

    Serial.println("C: Regresar al centro");
    Serial.println("R: Calibrar errores del centro");
    Serial.println("I: Iniciar seguimiento");
    Serial.println("P: Detener seguimiento");
    Serial.println("S: Activar monitoreo");
    Serial.println("N: Desactivar monitoreo");

    Serial.println();
    Serial.println("MOVIMIENTOS MANUALES:");

    Serial.println("1: Pan +5 grados (derecha)");
    Serial.println("2: Pan -5 grados (izquierda)");
    Serial.println("3: Tilt +5 grados (arriba)");
    Serial.println("4: Tilt -5 grados (abajo)");

    Serial.println();

    Serial.println(
        "K: Mostrar matrices del controlador"
    );

    Serial.println("M: Mostrar menu");

    Serial.println("==============================");

    Serial.print("Periodo de adquisicion: ");
    Serial.print(TM_US / 1000UL);
    Serial.println(" ms");

    Serial.print("Periodo del controlador: ");
    Serial.print(TM_US / 1000UL);
    Serial.println(" ms");

    Serial.print("Periodo de monitoreo: ");
    Serial.print(MONITOR_MS);
    Serial.println(" ms");

    Serial.print("Tiempo de estabilizacion: ");
    Serial.print(ESTABILIZACION_MS / 1000UL);
    Serial.println(" s");

    Serial.print("Muestras de calibracion: ");
    Serial.println(NUM_MUESTRAS);

    Serial.print("Factor ALPHA: ");
    Serial.println(ALPHA, 4);

    Serial.println("==============================");
}

// ============================================================
// 22. PROCESAMIENTO DE COMANDOS
// ============================================================

void revisarComandos()
{
    if (Serial.available() <= 0)
    {
        return;
    }

    char comando = Serial.read();

    if (comando == '\n' || comando == '\r')
    {
        return;
    }

    switch (comando)
    {
        case 'C':
        case 'c':

            regresarCentro();

            break;

        case 'R':
        case 'r':

            iniciarCalibracion();

            break;

        case 'I':
        case 'i':

            iniciarControlador();

            break;

        case 'P':
        case 'p':

            detenerControlador();

            cancelarCalibracion();

            Serial.println("Controlador detenido.");

            break;

        case 'S':
        case 's':

            monitoreoActivo = true;

            tiempoMonitor = millis();

            Serial.println("Monitoreo activado.");

            break;

        case 'N':
        case 'n':

            monitoreoActivo = false;

            Serial.println("Monitoreo desactivado.");

            break;

        case '1':

            posicionManual(5.0, 0.0);

            break;

        case '2':

            posicionManual(-5.0, 0.0);

            break;

        case '3':

            posicionManual(0.0, 5.0);

            break;

        case '4':

            posicionManual(0.0, -5.0);

            break;

        case 'K':
        case 'k':

            detenerControlador();

            mostrarMatrices();

            break;

        case 'M':
        case 'm':

            detenerControlador();

            mostrarMenu();

            break;

        default:

            Serial.println("Comando desconocido.");

            break;
    }
}

// ============================================================
// 23. CONFIGURACION INICIAL
// ============================================================

void setup()
{
    Serial.begin(115200);

    pinMode(PIN_S1, INPUT);
    pinMode(PIN_S2, INPUT);
    pinMode(PIN_S3, INPUT);
    pinMode(PIN_S4, INPUT);

    controlActivo = false;
    monitoreoActivo = false;

    calibrado = false;
    calibrando = false;
    tomandoMuestras = false;

    mostrarMenu();

    Serial.println("Sistema preparado.");

    Serial.println(
        "Adquisicion continua de sensores habilitada."
    );

    Serial.println(
        "Enviar C para centrar los motores."
    );

    Serial.println(
        "Enviar S para visualizar los datos."
    );

    tiempoAdquisicion = micros();
    tiempoMonitor = millis();
}

// ============================================================
// 24. BUCLE PRINCIPAL
// ============================================================

void loop()
{
    // Procesamiento de comandos del usuario

    revisarComandos();

    // Adquisicion continua, calibracion y control

    ejecutarAdquisicion();

    // Visualizacion independiente de los datos

    ejecutarMonitoreo();
}

#ifndef FUNCIONES_H
#define FUNCIONES_H

#include <stdbool.h>
#include <stdint.h>

enum {
    PIN_COM = 1, PIN_S0 = 0, PIN_S1 = 2, PIN_S2 = 3, PIN_S3 = 4,
    PIN_DIR_IZQ = 20, PIN_PWM_IZQ = 21, PIN_DIR_DER = 6, PIN_PWM_DER = 5,
    PIN_ESC = 8, PIN_IR = 10
};

enum { VEL_BASE = 375, VEL_RECUPERACION = 370, VEL_CALIBRAR = 60, SALIDA_MAX = 300 };
enum { SETPOINT = 750, SENSOR_OMITIDO = 10 };
enum { TS_MS = 1, T_PERDIDA_MS = 20, T_BLOQUEO_RECUPERACION_MS = 180 };
enum { T_CALIBRAR_GIRO_MS = 300, T_CALIBRAR_EXTRA_MS = 40 };
enum { TURBINA_APAGADA_US = 1000, TURBINA_US_MAX = 2000, TURBINA_US_ARRANQUE = 1200, TURBINA_US_POTENCIA = 1650 };
enum { TURBINA_PASO_US = 10, T_TURBINA_PASO_MS = 100 };
enum { IR_BOTON_MOTORES = 0x45, IR_BOTON_TURBINA = 0x46, IR_BOTON_CALIBRAR = 0x47, T_ANTIRREBOTE_MS = 500 };

#define ESCALA_BATERIA  0.667f
#define VEL_PWM_MAX     (int)(255 / ESCALA_BATERIA)
#define KP              0.40f
#define KD              (20.0f * KP)
#define FILTRO_D        0.25f
#define FILTRO_POS      0.88f

extern bool calibrado;
extern bool linea_perdida;
extern uint32_t t_go;
extern bool turbina_encendida;

uint32_t millis(void);

/**
 * @brief Limita el valor a un rango de tipo entero.
 * @param[in]   valor       Valor de entrada
 * @param[in]   minimo      Limite minimo que puede tomar el valor de entrada
 * @param[in]   maximo      Limite máximo que puede tomar el valor de entrada
 * @returns     Retorna el valor de entrada limitado al rango.
 */
int limitar(int valor, int minimo, int maximo);

/**
 * @brief Limita el valor a un rango de tipo flotante.
 * @param[in]   valor       Valor de entrada
 * @param[in]   minimo      Limite minimo que puede tomar el valor de entrada
 * @param[in]   maximo      Limite máximo que puede tomar el valor de entrada
 * @returns     Retorna el valor de entrada limitado al rango.
 */
float limitar_f(float valor, float minimo, float maximo);

/**
 * @brief Función para inicializar los motores.
 */
void motores_init(void);

/**
 * @brief       Aplica la dirección y velocidad PWM a los motores izquierdo y derecho.
 * @param[in]   vel_izq     Velocidad del motor izquierdo (positivo adelante, negativo atrás).
 * @param[in]   vel_der     Velocidad del motor derecho.
 */
void moverRobot(int vel_izq, int vel_der);

/**
 * @brief Detiene motores, reinicia variables de control PID, derivadas y restablece el temporizador de línea.
 */
void detenerMotores(void);

/**
 * @brief   Función que inicializa la turbina y configura su canal de PWM.
 */
void turbina_init(void);

void turbina(uint16_t us);

/**
 * @brief Activa o desactiva la turbina de succión e inicializa su rampa de arranque progresivo.
 * @param[in]   encender    Booleano que indica si se enciende (true) o apaga (false).
 */
void turbina_encender(bool encender);

/**
 * @brief Función de actualización periódica para incrementar gradualmente la potencia de la turbina hasta su valor nominal.
 */
void actualizar_turbina(void);

/**
 * @brief   Rutina de inicialización de sensores y configuración de sus ADC.
 */
void sensores_init(void);

/**
 * @brief Rutina de calibración automática; realiza un barrido girando el robot, calcula el umbral individual para cada uno de los 16 sensores y activa la bandera de calibración.
 */
void calibrar_auto(void);

/**
 * @brief Lee los 16 canales de sensores, los compara contra sus umbrales individuales y calcula la posición filtrada del centro de la línea.
 */
void lecturaLinea(void);

/**
 * @brief Ejecuta un giro de recuperación en el sentido adecuado basándose en la última posición filtrada cuando se pierde la línea.
 */
void recuperarLinea(void);

/**
 * @brief Algoritmo de control PID con filtrado derivativo y control de saturación.
 */
void controlPID(void);

void ir_init(void);
int ir_boton(void);

#endif

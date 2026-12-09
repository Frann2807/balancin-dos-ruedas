// ============================================================
// BALANCIN - FIRMWARE COMPLETO (ESP32-C3 Super Mini)
// Estilo Mecabot3: BLE (NimBLE NUS) + intérprete de comandos.
//
// - MPU6050 (SDA=0, SCL=1) con FILTRO DE KALMAN de 2 estados
//   (angulo + bias), estima theta_p y theta_p_dot.
// - Encoders en cuadratura 4x: L (6,5), R (7,8).
// - Motores DRV8833: L (10,9), R (20,21), PWM 25kHz.
// - CONTROL (D9; codigo en balance_F3.h, igual a control_D9_paso.m):
//     modo 0: LQR directo (k1..k4 en N; v = uF*VPORN por motor).
//     modo 2: cascada (LQR + PI): r = -(ko . s) [rad/s de rueda] al PI de velocidad
//             de D6 de cada motor.
//     modo 3: PD de angulo + PI: la ley da la aceleracion de rueda, la consigna de
//             velocidad es su integral saturada (D9_control.md 17.2).
//   Estado del observador de D8 sin acelerometro ('est 1', por defecto) o del
//   Kalman ('est 0', respaldo). Constantes por configuracion: balance_F3_param.h
//   (generado por simulacion/scripts/control/exportar_F3.m).
//   Perfiles: 'perfil n' carga, 'balancear n' carga y arranca (1 LQR + PI,
//   2 PD + PI). Los modos 0 y 2 con otras ganancias siguen sin perfil (anexo).
// - Referencias: 'irx mm' (posicion) y 'girar grados' (rumbo), perfil cicloidal.
// - YAW: PI sobre psi del encoder ('yaw 1/0'; los perfiles lo encienden).
// - Registro del intento de balance en RAM (20 s, al armar), volcado con 'volcar'
//   (scripts_python/grabar_balance.py). Estadistica del periodo del lazo ('jitter').
// - Puente H en decaimiento LENTO por defecto (F1): PWM 0 = freno.
//   Compensacion de zona muerta (dzpos/dzneg) APAGADA por defecto.
// - Ensayos con registro en RAM: escalon, rampa, seq (PWM) y vseq (lazo PI de
//   velocidad por motor, M8). 'volcar' los baja.
// - Seguridad: auto-freno si |theta| > angmax o 'freno' / boton.
// - 'help' lista los comandos; 'guardar' persiste en flash; 'borrarflash' la limpia.
// ============================================================

// ==================================================
// == BIBLIOTECAS ==
// ==================================================
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <Wire.h>
#include <math.h>
#include "balance_F3_param.h"   // F3: observador, LQR y cascada de D9 (incluye balance_F3.h)

// ==================================================
// == PINES (ESP32-C3 Super Mini) ==
// ==================================================
#define PIN_SDA 0
#define PIN_SCL 1
#define PIN_BOTON 3
// Encoders: VERIFICADO girando a mano: 7/8 = motor IZQUIERDO,
// 6/5 = motor DERECHO
#define ENC_L_A 7
#define ENC_L_B 8
#define ENC_R_A 6
#define ENC_R_B 5
// Pines de motor: A/B INVERTIDOS por la caja reductora externa 2:1
// (la etapa de engranajes invierte el sentido de giro de la rueda).
#define MOT_L_A 21
#define MOT_L_B 20
#define MOT_R_A 9
#define MOT_R_B 10

// ==================================================
// == CONSTANTES FISICAS (modelo identificado) ==
// ==================================================
// Fuente unica: simulacion/variables.m (F1, 01/12). Si cambia alli, copiar aca.
// R_TOTAL, K_T y K_E ya no se usan en el control (el modo 1 viejo los usaba): quedan
// como referencia de V por N de balance_F3_param.h (exportar_F3.m usa los mismos).
#define R_TOTAL 11.65f      // R_m = R_a + R_driver + R_batt = 10,5 + 0,72 + 0,43 (ohm)
#define K_T 0.00288f        // N.m/A (k_t)
#define K_E 0.003607f       // V.s/rad (mot.k_e efectivo, D1). No se usa en el control.
#define ENC_CPR 7.0f        // pulsos por vuelta del encoder (motor)
#define CUENTAS_REV (ENC_CPR * 4.0f)
// Geometria segun la configuracion de la transmision ('config 20' o 'config 40'):
//   N = 40: caja 1:20 + etapa impresa 1:2; N = 20: rueda directa sobre la caja.
// r_w y d_w medidos en T1 (variables.m, seccion 1); cambian con la rueda montada.
#define RW_N40 0.0172f      // radio de rueda (m), N = 40
#define DW_N40 0.1323f      // distancia entre ruedas (m), N = 40
#define RW_N20 0.01651f     // radio de rueda (m), N = 20
#define DW_N20 0.1132f      // distancia entre ruedas (m), N = 20
volatile int   cfgN = 20;          // 20 o 40. F3: 20 por defecto (G0, 2/12: N = 20 sin etapa)
volatile float N_REDUCTOR = 20.0f; // relacion total motor -> rueda
volatile float R_WHEEL = RW_N20;   // radio de rueda (m)
volatile float D_WHEELS = DW_N20;  // distancia entre ruedas (m)

// ==================================================
// == CONFIGURACION BLE (NORDIC UART SERVICE) ==
// ==================================================
#define NUS_SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
// Servicio de TELEMETRIA (solo Notify): para el gemelo digital. Solo la
// PC se suscribe (el celular no lo ve) -> no se satura el NUS.
#define TLM_SERVICE_UUID           "7a1b2c3d-4e5f-6a7b-8c9d-00000000d1d0"
#define TLM_CHAR_UUID              "7a1b2c3d-4e5f-6a7b-8c9d-00000000d1d1"

static NimBLEServer* pServer;
static NimBLECharacteristic* pTxCharacteristic;
static NimBLECharacteristic* pTlmCharacteristic;
bool deviceConnected = false;
bool oldDeviceConnected = false;
volatile int streamble = 1;     // 1 = emite telemetria por BLE si hay PC suscripta
volatile int tlmDiv = 4;        // divisor del ciclo (Ts*div = periodo de telemetria)

Preferences prefs;
const char* NVS_NAMESPACE = "balancin";

// ==================================================
// == PARAMETROS CALIBRABLES (todos por BLE) ==
// ==================================================
volatile int   modo = 0;       // 0 = LQR directo de D9, 2 = cascada de D9 (sobre el PI de D6)
volatile int   est = 1;        // F3: estado para los modos 0 y 2: 1 = observador de D8 (encoder
                               // + giro), 0 = Kalman del firmware (respaldo; usar rk 5)
volatile float ko[4] = {0, 0, 0, 0}; // F3, modo 2: rad/s de rueda por [m, m/s, rad, rad/s]; modo 3: ko3 = K_theta, ko4 = K_omega [rad/s^2 por rad, rad/s]
volatile float rAccMax = 100.0f; // modo 3: saturacion de la consigna integrada [rad/s de rueda] ('rmax')
// F4 (4/12): lazo de yaw del modo 0 (balance_F3.h, balPaso). PI sobre psi del
// encoder; du = u_R - u_L. Apagado por defecto; 'yaw 1' carga las ganancias de
// diseno (borrador_yaw.m: Kp 0,84 V/rad, Ki 1 V/(rad s)), 'yaw 0' lo apaga.
// No se guardan en la flash.
#define YAW_KP 0.84f
#define YAW_KI 1.0f
volatile float kpYawG = 0.0f;    // V por rad
volatile float kiYawG = 0.0f;    // V por rad s
volatile float duMaxYaw = 2.0f;  // V: |u_R - u_L| maximo
// F4 (5/12): yaw en el modo 2 (cascada): consigna diferencial de velocidad de rueda.
// Cruce 5 rad/s sobre psi_d = (r_w/d_w) dWo: Kp = 5 d_w/r_w = 34, Ki = 34 (cero en 1 rad/s).
#define YAW_KPW 34.0f
#define YAW_KIW 34.0f
volatile float kpYawWG = 0.0f;   // rad/s de rueda por rad
volatile float kiYawWG = 0.0f;   // rad/s de rueda por rad s
volatile float dWMaxYaw = 15.0f; // rad/s de rueda: |r_R - r_L| maximo
volatile float psiEnc = 0.0f;    // rad: psi del encoder (desde el armado; antes de armar, desde el encendido)
volatile float duYaw = 0.0f;     // V: ultimo du del lazo
// F4 (4/12): 'girar <grados>': psi_r cicloidal relativo al rumbo de referencia
// (acumulable: 'girar 90' y 'girar -90' vuelve). Duracion T = 2 |D| / girov
// (velocidad pico). Prealimentacion de du: k_e N d_w / r_w * psi_r_d (= irxkv * d_w)
// mas YAW_V0 tanh(...) por la friccion de Coulomb de los dos lados (2 x 0,25 V, D1).
#define YAW_V0 0.5f
volatile float giroPend = 0.0f;   // rad
volatile bool  giroFlag = false;
volatile float giroV = 100.0f;    // grados/s maximos del giro ('girov')
volatile float giroA = 300.0f;    // grados/s^2 maximos del giro ('gira'): con 90 grados sigue mandando la velocidad (cruce en 75,4 grados)
volatile float psiRefG = 0.0f;    // rad: referencia actual (diagnostico)
volatile float irxPend = 0.0f;  // F4: avance pedido con 'irx <mm>' [m]; lo toma el ciclo de control
volatile bool  irxFlag = false;
volatile float irxV = 0.35f;    // velocidad maxima del avance [m/s] ('irxv')
volatile float irxA = 0.3f;     // aceleracion maxima del avance [m/s^2] ('irxa'); T = max(2D/v, sqrt(2 pi D/a)) (balDuracion, balance_F3.h)
// Aceleracion EFECTIVA segun el tamano de la consigna: las consignas chicas
// (< IRX_D0 m) usan a_ef = irxa * |D|/D0, con lo que el tiempo del movimiento
// corto queda constante (~2 s) y el robot no oscila al llegar. Para consignas
// grandes vale irxa completo.
#define IRX_D0 0.2f
#define IRX_AC_EF(D) ((fabsf(D) < IRX_D0) ? irxA * fabsf(D) / IRX_D0 : irxA)
volatile float irxKv = 4.37f;   // F4: prealimentacion [V por m/s] = k_e N / r_w (N = 20; con N = 40: 8,74) ('irxkv')
volatile float fvHz = 0.0f;    // F4: corte del pasabajos de v en el modo 0 (Hz). 0 = apagado
volatile float rampaMs = 0.0f; // F3: arranque suave de los modos 0 y 2 (ms). 0 = sin rampa (D9)
volatile float sgnCfg = 1.0f;  // F3: kappa_bal: +1 con N = 40, -1 con N = 20 (cuentas/PWM vs alpha)
const ObsParam* obsP = &OBS_N40;   // F3: observador de la configuracion
volatile float vPorN = 0.0f;   // F3: V por N de uF (de balance_F3_param.h)
volatile int   prioCtrl = 7;   // prioridad de TaskControl ('prio'); NimBLE: host 21, controlador 23
volatile int   Ts = 5;         // ms (w0=53.6 rad/s -> caida en 19ms:
                               // 5ms da ~4 muestras por caida)
volatile bool  flagMotorManual = false;  // prueba manual de motores
volatile float motorL = 0, motorR = 0, motorT = 0;  // L, R, duracion (ms)
volatile unsigned long tMotorFin = 0;

// == REGISTRO EN RAM (T3: escalon y rampa de los motores) ==
// El lazo de control guarda una muestra por ciclo (Ts ms; con 'ts 1',
// 1 kHz): reloj del ESP, cuentas de los dos encoders, PWM aplicado,
// angulo y tasa. 'volcar' manda el registro despues por el servicio TLM:
// a 1 kHz el stream BLE en vivo no alcanza. PC: scripts_python/grabar_registro.py
// F3: el buffer es uno solo (REG_BYTES) y se usa con dos formatos que nunca
// conviven: 'Muestra' (escalon, rampa, seq, vseq) y 'MuestraBal' (intento
// de balance). 160 kB: 5714 muestras de T3/M8 o 4000 de balance (20 s a 5 ms).
#define REG_BYTES 160000
struct Muestra {
  uint32_t t;         // micros() del ESP
  int32_t pL, pR;     // cuentas acumuladas de los encoders (4x, eje del motor)
  int16_t uL, uR;     // PWM aplicado (-255..255, signo del comando 'motor')
  int16_t ang;        // angulo del estimador (centesimas de grado)
  int16_t w;          // tasa del estimador (mrad/s)
  int16_t ref;        // vseq: referencia de velocidad de RUEDA (0,01 rad/s); 0 en los demas
  int16_t wL, wR;     // velocidad de RUEDA estimada por el firmware (0,01 rad/s):
                      // velL/N, la misma que usa el PI
};
// Registro del intento de balance (F3), 40 B por ciclo: lo minimo para
// reproducir el intento en la simulacion. Los sensores van CRUDOS (LSB del
// MPU) y los offsets en el encabezado del volcado: asi el observador se puede
// recalcular exacto en MATLAB (validar_F4.m).
struct MuestraBal {
  uint32_t t;         // micros() del ESP
  int32_t pL, pR;     // cuentas crudas acumuladas (4x, eje del motor)
  int16_t ax, az, gy; // MPU crudo (LSB): acel X, acel Z, giro Y (sin offsets ni sesgo)
  int16_t uL, uR;     // PWM aplicado (argumento entero de setMotors)
  int16_t v;          // modo 0: tension pedida (mV, sentido alpha, sin saturar ni dz);
                      // modo 2: referencia de rueda r (0,01 rad/s)
  int16_t th;         // observador (xa): theta (1e-4 rad)
  int16_t thd;        //              theta_d (1e-3 rad/s)
  int16_t x;          //              x (1e-4 m)
  int16_t xd;         //              x_d (1e-4 m/s)
  int16_t b;          //              sesgo del giro (1e-5 rad/s)
  int16_t thK;        // Kalman: thetaP (1e-4 rad)
  uint16_t tej;       // us de ejecucion del ciclo hasta el registro
  uint8_t fl;         // bit0 armado, bit1 pausa, bit2 freno D9, bit3 est (1 = obs),
                      // bits4-5 modo, bit6 ciclo atrasado (> Ts + 0,5 ms)
  int8_t dT;          // periodo - Ts (0,1 ms), saturado a +-127
};
static_assert(sizeof(MuestraBal) == 40, "MuestraBal debe ocupar 40 B");
#define REG_N  ((int)(REG_BYTES / sizeof(Muestra)))
#define REG_NB ((int)(REG_BYTES / sizeof(MuestraBal)))
static uint32_t regBuf[REG_BYTES / 4];
Muestra* const reg = (Muestra*)regBuf;
MuestraBal* const regB = (MuestraBal*)regBuf;
volatile int regN = 0;                  // muestras guardadas
volatile int regModo = 0;               // 0 nada, 1 escalon, 2 rampa, 3 seq, 4 vseq (PI), 5 balance
volatile int regTipo = 0;               // formato del contenido: 0 = Muestra, 1 = MuestraBal
volatile int regBal = 1;                // 1 = al armar se graba el intento (si el registro esta libre)
volatile bool regPend = false;          // hay un registro de balance sin volcar (no se pisa)
volatile bool regVioArmado = false;     // el registro de balance ya vio el control armado
volatile int regCola = 0;               // ciclos grabados despues del freno (corta a los 200 = 1 s)
volatile bool regFinPedido = false;     // 'regfin'
volatile float regUL = 0, regUR = 0;    // escalon: PWM; rampa: PWM pico
volatile uint32_t regT1 = 0, regT2 = 0; // escalon: ms encendido, ms apagado
                                        // rampa: ms de subida (= bajada), ms apagado
volatile uint32_t regT0 = 0;            // millis() al empezar
#define SEQ_MAX 24
volatile int16_t seqPwm[SEQ_MAX];       // 'seq': niveles de PWM (los dos motores)
volatile float seqRef[SEQ_MAX];         // 'vseq': referencias de velocidad de rueda (rad/s)
volatile int seqN = 0;                  // cantidad de niveles; cada uno dura regT1 ms

// == LAZO PI DE VELOCIDAD POR MOTOR (F2, ensayo M8; 'vseq') ==
// Es el mismo codigo que simula D6 (simulacion/scripts/construir_banco_pi.m,
// bloque 'PI firmware'): un PI por motor, misma referencia para los dos, al
// Ts del lazo ('ts'; el diseno es para Ts = 5 ms).
//   w[k] = (cuentas[k] - cuentas[k-1]) / Ts / N  (rad/s de RUEDA; la
//          estimacion de siempre, velL, dividida por N)
//   e[k] = r[k] - w[k]
//   v[k] = Kp e[k] + I[k]                          (V)
//   pwm  = v[k] / vBat * 255  -> saturacion a +-pwm_max -> entero (trunca a 0)
//   I[k+1] = I[k] + Ki Ts e[k]                     (Euler hacia adelante)
// Anti-windup (piAw = 1, integracion condicional): si el PWM pedido esta
// saturado y el error lo empuja mas hacia la saturacion, I no se actualiza.
// Unidades: Kp en V/(rad/s de rueda), Ki en V/rad. vBat tiene que ser la
// tension real de la bateria ('vbat'), igual que en la simulacion.
// Por defecto: ganancias de D6 (variables.m, pi_vel; SIN VALIDAR hasta M8).
// 'config 20/40' carga las de esa configuracion; 'kpw'/'kiw' las cambian.
#define PI_KP_N40 0.527f   // V/(rad/s), D6, N = 40 (Ti = 37 ms)
#define PI_KI_N40 14.4f    // V/rad
#define PI_KP_N20 0.282f   // V/(rad/s), D6, N = 20 (Ti = 39 ms)
#define PI_KI_N20 7.21f    // V/rad
volatile float piKp = PI_KP_N20;  // V por rad/s de rueda
volatile float piKi = PI_KI_N20;  // V por rad
volatile float piSat = 255.0f;  // pwm_max del PI (<= pwmmax)
volatile int   piAw = 1;        // 1 = anti-windup por integracion condicional
volatile int   piMot = 3;       // motores con PI: 1 = L, 2 = R, 3 = los dos (el otro en 0 = freno)
volatile float piDz = 0.0f;     // V: compensacion de zona muerta del PI (0 = apagada, como
                                // en D6; la de D2 es V0 ~ 0,27 V). Se suma sign(v)*piDz.
volatile float piRef = 0.0f;    // rad/s de rueda: referencia actual (diagnostico)

volatile bool volcando = false;
volatile int volIdx = 0;
volatile int volHdr = 0;                // F3: linea del encabezado que sigue (1..8; -1 = muestras)
// Modo del puente H (DRV8833). 0 = decaimiento RAPIDO (original): una
// entrada en 0 y PWM en la otra; en el apagado la corriente vuelve a la
// bateria y puede anularse dentro del periodo. 1 = decaimiento LENTO: una
// entrada en 1 y PWM invertido en la otra; en el apagado el motor queda en
// cortocircuito (freno) y la tension media es ~D*Vbat. OJO: con decay 1 el
// PWM 0 es FRENO, no rueda libre.
// F1 (01/12): LENTO por defecto. Con el rapido la zona muerta aparente era
// de ~4,7 V (T3); con el lento el motor es lineal con V0 ~ 0,27 V (D2).
volatile int decayLento = 1;

// LQR (modo 0): F3 (02/12) las ganancias de D9 de la configuracion las carga
// aplicarConfig() (balance_F3_param.h, N por unidad de estado: x en m, x_d en
// m/s, theta en rad, theta_d en rad/s). NO se restauran de la flash: las
// viejas (-27/-3.82) eran de otro firmware y otro modelo.
volatile float k1 = 0.0f;
volatile float k2 = 0.0f;
volatile float k3 = 0.0f;
volatile float k4 = 0.0f;

// Motor / actuador
volatile float vBat = 8.25f;   // tension de bateria (para PWM). F3: la medida el 2/12; cargar la real con 'vbat'
// Zona muerta (F1, 01/12): compensacion APAGADA por defecto. La de 4,1-4,3 V
// venia del decaimiento rapido (T3). Con decaimiento lento la friccion de
// Coulomb equivale a V0 ~ 0,27 V (D2): si hace falta, 'dzpos 0.27' y
// 'dzneg 0.27'. Se suma sign(v)*dz a la tension del control del balancin.
volatile float dzpos = 0.0f;   // compensacion hacia ADELANTE (V)
volatile float dzneg = 0.0f;   // compensacion hacia ATRAS (V)
volatile int   pwmMax = 255;   // limite de PWM

// Kalman
// rk ALTO = el angulo confia en el GIRO (practicamente giro puro):
// el acelerometro solo corrige la deriva despacio (~0.5% por ciclo,
// como el alpha=0.98 del complementario). Con rk BAJO (0.001) el
// angulo es ~puro acelerometro y la aceleracion del propio robot lo
// contamina (theta_acc ~ theta - xdd/g) justo durante las correcciones.
volatile float qang = 0.01f;
volatile float qbias = 0.003f;
volatile float rk = 5.0f;      // R: grande = practicamente giro puro
                                // (sintonizado en Test01: 0.005)
                                // F3: ya NO se restaura de la flash (el robot
                                // tenia 0,2 guardado, D8): arranca en 5.

// Seguridad y arranque
volatile float angArranque = 8.0f;  // grados: por debajo, el control se arma
volatile float angMax = 60.0f;      // grados: por encima, FRENO automatico

// Filtros y signos
volatile int   filtro = 0;      // 0 = Kalman, 1 = SOLO GIRO + leak,
                                // 2 = complementario (alphaF). A/B test del MPU.
volatile float alphaF = 0.98f;  // peso del giro en el complementario
volatile float angGiro = 0.0f;  // rad: integral del giro con leak (diag)
volatile float angAccelD = 0.0f;// rad: angulo crudo del acelerometro (diag)
volatile int   comp = 1;        // 1 = compensa la aceleracion de traslacion
                                // en el angulo del acel con los encoders
                                // (theta_comp = theta_acc + xdd_est/g)
volatile float xddEst = 0.0f;   // m/s2: aceleracion estimada de la base
volatile float velXAnt = 0.0f;  // m/s: velX del ciclo anterior
volatile int   dirL = 1;        // sentido del encoder izquierdo (+-1)
                                // CON LA CAJA 2:1 el rotor invierte el
                                // sentido respecto de la rueda -> dir +1
volatile int   dirR = 1;        // sentido del encoder derecho (+-1)
volatile int   invAng = 1;      // invierte el signo del angulo (+-1)
volatile int   invGiro = -1;    // invierte el signo de la velocidad angular. F3 (2/12): -1 es el
                                // del robot (estaba en la flash): en M7 y M8, w = invGiro*gy
                                // tiene el signo de d(thetaP)/dt. Con +1 el giro sale al reves.
volatile float trim = 0.0f;     // grados: offset del cero (diagnostico)

// Debug
volatile int   dbg = 0;         // 1 = stream de estados por BLE/Serial

// ==================================================
// == ESTADO DEL ROBOT ==
// ==================================================
TaskHandle_t h_TaskControl;
volatile bool isPaused = true;
volatile bool armado = false;    // el control se arma cuando |angulo| < angArranque

// Encoders (cuadratura 4x con tabla de transiciones)
volatile int posL = 0;
volatile int posR = 0;
volatile uint8_t estL = 0;
volatile uint8_t estR = 0;

static const int8_t TABLA_QUAD[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

// Estados estimados
volatile float thetaP = 0.0f;      // rad (desde la vertical hacia arriba)
volatile float thetaPDot = 0.0f;   // rad/s
volatile float posX = 0.0f;        // m (posicion del robot)
volatile float velX = 0.0f;        // m/s
volatile float psiDot = 0.0f;      // rad/s (velocidad de yaw)
volatile float omegaL = 0.0f;      // rad/s (rueda izquierda)
volatile float omegaR = 0.0f;      // rad/s (rueda derecha)

// Salidas (para debug)
volatile float uF = 0.0f;          // fuerza LQR (N)
volatile float pwmL = 0.0f;
volatile float pwmR = 0.0f;
volatile float biasKalman = 0.0f;
volatile float aMag = 1.0f;
volatile unsigned long tCicloUs = 0;

// F3: estadistica del periodo del lazo ('jitter': imprime y reinicia).
// T = tiempo entre dos despertares de TaskControl (vTaskDelayUntil, Ts ms).
// "Atrasado" = T > Ts + 0,5 ms; "perdido" = T >= 2 Ts - 0,5 ms (se salto un
// ciclo); "adelantado" = T < Ts - 0,5 ms (vTaskDelayUntil recupera el atraso).
// Ejecucion = desde que despierta hasta el final del ciclo (incluye el registro).
volatile uint32_t jN = 0, jAtr = 0, jAtr1 = 0, jPerd = 0, jAdel = 0;
volatile uint32_t jTmin = 0xFFFFFFFF, jTmax = 0, jEjMax = 0, jEjMitad = 0;
volatile uint64_t jSumT = 0, jSumD2 = 0, jSumEj = 0;
volatile uint32_t jAtrTot = 0;          // atrasados desde el encendido (telemetria NA)
volatile bool jReset = false;
volatile uint32_t tEjUlt = 0;           // us de ejecucion del ultimo ciclo

// F3: estado del control de D9 (solo lo toca TaskControl)
BalEstado balE;
BalSalida balS;
volatile int pwmAplL = 0, pwmAplR = 0;  // ultimo PWM entero aplicado (argumento de setMotors)
volatile float obsTh = 0.0f;            // observador: theta (rad), para telemetria y 'tilt'
volatile float obsX = 0.0f;             // observador: x (m)
volatile int tlmFmt = 0;                // telemetria: 0 = linea completa, 1 = compacta

// ==================================================
// == FILTRO DE KALMAN (2 estados: angulo + bias) ==
// ==================================================
struct Kalman_t {
  float angle;
  float bias;
  float P[2][2];
};
Kalman_t kalman;

void Kalman_Init(Kalman_t* k) {
  k->angle = 0.0f;
  k->bias = 0.0f;
  k->P[0][0] = 1.0f;
  k->P[0][1] = 0.0f;
  k->P[1][0] = 0.0f;
  k->P[1][1] = 1.0f;
}

float Kalman_GetAngle(Kalman_t* k, float newAngle, float newRate, float dt) {
  float rate = newRate - k->bias;
  k->angle += dt * rate;

  k->P[0][0] += dt * (dt * k->P[1][1] - k->P[0][1] - k->P[1][0] + qang);
  k->P[0][1] -= dt * k->P[1][1];
  k->P[1][0] -= dt * k->P[1][1];
  k->P[1][1] += qbias * dt;

  float S = k->P[0][0] + rk;
  if (S < 0.0001f) S = 0.0001f;
  float K0 = k->P[0][0] / S;
  float K1 = k->P[1][0] / S;

  float y = newAngle - k->angle;
  k->angle += K0 * y;
  k->bias += K1 * y;

  float P00 = k->P[0][0];
  float P01 = k->P[0][1];
  k->P[0][0] -= K0 * P00;
  k->P[0][1] -= K0 * P01;
  k->P[1][0] -= K1 * P00;
  k->P[1][1] -= K1 * P01;

  return k->angle;
}

// ==================================================
// == MPU6050 (I2C crudo) ==
// ==================================================
#define MPU_ADDR          0x68
#define MPU_PWR_MGMT_1    0x6B
#define MPU_SMPLRT_DIV    0x19
#define MPU_CONFIG        0x1A
#define MPU_GYRO_CONFIG   0x1B
#define MPU_ACCEL_CONFIG  0x1C
#define MPU_ACCEL_XOUT_H  0x3B
#define MPU_GYRO_XOUT_H   0x43
#define MPU_WHO_AM_I      0x75

const float GYRO_LSB = 32.8f;     // +-1000 dps
const float ACCEL_LSB = 8192.0f;  // +-4g
const float DEG2RAD = 0.017453292519943295f;

float gyroBiasX = 0.0f;
float gyroBiasY = 0.0f;
float gyroBiasZ = 0.0f;
// offTilt: cero del angulo, en unidades del angulo crudo del acelerometro
// (thetaP = invAng*(Kalman - offTilt)). F3: medido COLGADO del eje (parte
// redonda, libre de girar) con 'cerocolgado' (verificar con 'angcolgado':
// 180 +- 0,5 grados). Si la flash no tiene uno, el de E2 (2/12): colgado,
// el acelerometro marco 183,73 grados -> offset +3,73 grados.
#define OFFTILT_E2_DEG 3.73f
float offTilt = OFFTILT_E2_DEG * 0.017453292519943295f;
float accOffX = 0.0f;   // offset del acelerometro: calibrado UNA vez con el
float accOffZ = 0.0f;   // robot VERTICAL ('calaccel'). Absorbe el desalineo
                        // de montaje y la asimetria del chasis: el acel da
                        // ax=+1g, az=0 en la vertical verdadera.
volatile bool mpuOK = false;
volatile bool mpuCalibrando = false;
volatile bool flagMpuCal = false;
volatile bool flagMpuZero = false;
volatile bool flagMpuAccCal = false;
volatile bool flagColgadoCero = false;  // F3: 'cerocolgado'
volatile bool flagColgadoVer = false;   // F3: 'angcolgado'

float ax_g = 0, ay_g = 0, az_g = 0;
float gx_dps = 0, gy_dps = 0, gz_dps = 0;
int16_t axRaw = 0, azRaw = 0, gyRaw = 0; // F3: lecturas crudas (registro del balance)

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t mpuReadReg(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
  return Wire.read();
}

int16_t mpuRead16(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)2);
  return (int16_t)((Wire.read() << 8) | Wire.read());
}

bool mpuIniciar() {
  uint8_t who = mpuReadReg(MPU_WHO_AM_I);
  if (who == 0x00 || who == 0xFF) return false;
  mpuWrite(MPU_PWR_MGMT_1, 0x80);
  delay(100);
  mpuWrite(MPU_PWR_MGMT_1, 0x01);
  mpuWrite(MPU_SMPLRT_DIV, 0x00);
  mpuWrite(MPU_CONFIG, 0x00); // DLPF 256 Hz: minimo delay del filtro interno
                              // (antes 0x02 = 98 Hz agregaba delay al lazo)
  mpuWrite(MPU_GYRO_CONFIG, 0x10);
  mpuWrite(MPU_ACCEL_CONFIG, 0x08);
  delay(50);
  return true;
}

void mpuCalibrarBias() {
  const int N = 1000;
  long sx = 0, sy = 0, sz = 0;
  Serial.println("Calibrando BIAS de los giros... robot QUIETO (pose indiferente).");
  for (int i = 0; i < N; i++) {
    sx += mpuRead16(MPU_GYRO_XOUT_H);
    sy += mpuRead16(MPU_GYRO_XOUT_H + 2);
    sz += mpuRead16(MPU_GYRO_XOUT_H + 4);
    delay(1);
  }
  gyroBiasX = (sx / (float)N) / GYRO_LSB;
  gyroBiasY = (sy / (float)N) / GYRO_LSB;
  gyroBiasZ = (sz / (float)N) / GYRO_LSB;
  Serial.printf("Bias giro X/Y/Z: %.3f / %.3f / %.3f dps\n",
                gyroBiasX, gyroBiasY, gyroBiasZ);
}

// Calibracion de los offsets del acelerometro con el robot VERTICAL
// (estilo MPU6050_light calcOffsets): el promedio absorbe el desalineo
// de montaje y el cero del angulo queda fisicamente definido.
void mpuCalibrarAccel() {
  const int N = 500;
  long sx = 0, sz = 0;
  Serial.println("Calibrando offsets del ACELEROMETRO... robot VERTICAL (pared).");
  for (int i = 0; i < N; i++) {
    sx += mpuRead16(MPU_ACCEL_XOUT_H);
    sz += mpuRead16(MPU_ACCEL_XOUT_H + 4);
    delay(1);
  }
  accOffX = (sx / (float)N) / ACCEL_LSB - 1.0f;   // vertical: ax = +1 g
  accOffZ = (sz / (float)N) / ACCEL_LSB;          // vertical: az = 0
  Serial.printf("Offsets acel X/Z: %.4f / %.4f g\n", accOffX, accOffZ);
}

void mpuLeer() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(MPU_ACCEL_XOUT_H);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14);
  int16_t axr = (Wire.read() << 8) | Wire.read();
  int16_t ayr = (Wire.read() << 8) | Wire.read();
  int16_t azr = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // temperatura
  int16_t gxr = (Wire.read() << 8) | Wire.read();
  int16_t gyr = (Wire.read() << 8) | Wire.read();
  int16_t gzr = (Wire.read() << 8) | Wire.read();

  axRaw = axr; azRaw = azr; gyRaw = gyr;
  ax_g = axr / ACCEL_LSB - accOffX;
  ay_g = ayr / ACCEL_LSB;
  az_g = azr / ACCEL_LSB - accOffZ;
  gx_dps = (gxr / GYRO_LSB) - gyroBiasX;
  gy_dps = (gyr / GYRO_LSB) - gyroBiasY;
  gz_dps = (gzr / GYRO_LSB) - gyroBiasZ;
  aMag = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
}

// ==================================================
// == ENCODERS (ISRs) ==
// ==================================================
void IRAM_ATTR onEncL() {
  uint8_t a = digitalRead(ENC_L_A);
  uint8_t b = digitalRead(ENC_L_B);
  uint8_t nuevo = (a << 1) | b;
  int8_t dir = TABLA_QUAD[(estL << 2) | nuevo];
  if (dir != 0) posL += dir;
  estL = nuevo;
}

void IRAM_ATTR onEncR() {
  uint8_t a = digitalRead(ENC_R_A);
  uint8_t b = digitalRead(ENC_R_B);
  uint8_t nuevo = (a << 1) | b;
  int8_t dir = TABLA_QUAD[(estR << 2) | nuevo];
  if (dir != 0) posR += dir;
  estR = nuevo;
}

// ==================================================
// == MOTORES (DRV8833: PWM bidireccional lineal)   ==
// == pinB en 0 + PWM en pinA -> +duty*Vbat         ==
// == pinA en 0 + PWM en pinB -> -duty*Vbat         ==
// == Solo analogWrite: digitalWrite no desengancha ==
// == el canal LEDC del pin (sigue emitiendo el PWM ==
// == viejo). El nivel bajo se logra con PWM 0.     ==
// ==================================================
void setMotor(int pinA, int pinB, float pwm) {
  if (pwm > pwmMax) pwm = pwmMax;
  if (pwm < -pwmMax) pwm = -pwmMax;
  if (decayLento) {
    // decaimiento lento: la entrada "alta" fija en 1 y la otra con el PWM
    // invertido (255 - |pwm|): en el apagado ambas en 1 = freno
    int d = 255 - (int)fabsf(pwm);
    if (pwm >= 0) {
      analogWrite(pinA, 255);
      analogWrite(pinB, d);
    } else {
      analogWrite(pinB, 255);
      analogWrite(pinA, d);
    }
    return;
  }
  if (pwm >= 0) {
    analogWrite(pinB, 0);
    analogWrite(pinA, (int)fabsf(pwm));
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, (int)fabsf(pwm));
  }
}

void setMotors(float l, float r) {
  // F3: el PWM que queda aplicado, entero (setMotor satura a pwmMax y trunca
  // hacia cero), con el signo del argumento: lo usa el observador.
  float lc = (l > pwmMax) ? pwmMax : ((l < -pwmMax) ? -pwmMax : l);
  float rc = (r > pwmMax) ? pwmMax : ((r < -pwmMax) ? -pwmMax : r);
  pwmAplL = (int)lc;
  pwmAplR = (int)rc;
  // Signo negado: PWM positivo del driver va hacia atras (Test03)
  setMotor(MOT_L_A, MOT_L_B, -l);
  setMotor(MOT_R_A, MOT_R_B, -r);
}

// ==================================================
// == PROTOTIPOS ==
// ==================================================
void TaskControl(void* pvParameters);
void btPrint(String s);
void btPrintln(String s);
void btNotificar(String s);
void btFlushCola();
void comandProcess(String cmd);
void mostrarAyuda();
void mostrarValores();
void cargarPerfil(int n);
void freno();

// ==================================================
// == CALLBACKS BLE ==
// ==================================================
class MyCharacteristicCallbacks : public NimBLECharacteristicCallbacks {
  String rxBuffer;
  void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) override {
    std::string value = pCharacteristic->getValue();
    if (value.length() == 0) return;
    rxBuffer += String(value.c_str());
    int idx;
    while ((idx = rxBuffer.indexOf('\n')) >= 0) {
      String cmd = rxBuffer.substring(0, idx);
      rxBuffer = rxBuffer.substring(idx + 1);
      cmd.trim();
      cmd.toLowerCase();
      if (cmd.length() > 0) comandProcess(cmd);
    }
    if (rxBuffer.length() > 256) rxBuffer = "";
  }
};

// Suscriptores del servicio TLM. NimBLE-Arduino 2.x ya no tiene
// getSubscribedCount(): se llevan los conn_handle suscriptos con
// onSubscribe y se borran al desconectar (al desconectar NimBLE no avisa
// la baja de la suscripcion).
#define TLM_MAX_SUBS 4
volatile uint16_t tlmSubs[TLM_MAX_SUBS] = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
void tlmBaja(uint16_t h) {
  for (int k = 0; k < TLM_MAX_SUBS; k++) if (tlmSubs[k] == h) tlmSubs[k] = 0xFFFF;
}
int tlmSuscriptos() {
  int n = 0;
  for (int k = 0; k < TLM_MAX_SUBS; k++) if (tlmSubs[k] != 0xFFFF) n++;
  return n;
}
class TlmCallbacks : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic* c, NimBLEConnInfo& info, uint16_t subValue) override {
    uint16_t h = info.getConnHandle();
    tlmBaja(h);
    if (subValue == 0) return;
    for (int k = 0; k < TLM_MAX_SUBS; k++) {
      if (tlmSubs[k] == 0xFFFF) { tlmSubs[k] = h; break; }
    }
  }
};

class MyServerCallbacks : public NimBLEServerCallbacks {
  int numClients = 0;
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
    numClients++;
    deviceConnected = true;
    Serial.println("BLE conectado");
  }
  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    tlmBaja(connInfo.getConnHandle());
    if (numClients > 0) numClients--;
    if (numClients == 0) {
      deviceConnected = false;
      Serial.println("BLE desconectado");
      NimBLEDevice::startAdvertising();
    } else {
      Serial.printf("BLE: cliente desconectado (%d conectado/s)\n", numClients);
    }
  }
};

// Carga las ganancias de D9 de la configuracion actual (k1..k4 del LQR en la
// forma del firmware y ko1..ko4 de la cascada), de balance_F3_param.h
void cargarD9() {
  const float* k = (cfgN == 20) ? K_FW_N20 : K_FW_N40;
  const float* o = (cfgN == 20) ? KO_N20 : KO_N40;
  k1 = k[0]; k2 = k[1]; k3 = k[2]; k4 = k[3];
  for (int i = 0; i < 4; i++) ko[i] = o[i];
}

// Cambia la configuracion de la transmision: N, r_w, d_w, las ganancias D6 y
// (F3) el sentido de los encoders, el observador y las ganancias de D9.
void aplicarConfig(int n) {
  cfgN = (n == 20) ? 20 : 40;
  N_REDUCTOR = (float)cfgN;
  R_WHEEL  = (cfgN == 20) ? RW_N20 : RW_N40;
  D_WHEELS = (cfgN == 20) ? DW_N20 : DW_N40;
  piKp = (cfgN == 20) ? PI_KP_N20 : PI_KP_N40;
  piKi = (cfgN == 20) ? PI_KI_N20 : PI_KI_N40;
  // F3 (D8, D9 seccion 9.4): la etapa 1:2 invierte el sentido de la rueda.
  // Con N = 40, cuentas + = rueda adelante (dir +1); con N = 20, al reves.
  // Antes no se cambiaba: con N = 20 velX, posX y 'comp' salian con el signo
  // cambiado. 'dirl'/'dirr' siguen disponibles para diagnostico, pero ya no
  // se restauran de la flash.
  sgnCfg = (cfgN == 20) ? SGN_N20_F3 : SGN_N40_F3;
  dirL = (int)sgnCfg;
  dirR = (int)sgnCfg;
  obsP = (cfgN == 20) ? &OBS_N20 : &OBS_N40;
  vPorN = (cfgN == 20) ? VPORN_N20 : VPORN_N40;
  cargarD9();
}

// Parametros del paso de control de D9 con los valores actuales
BalParam balParamActual() {
  BalParam P;
  P.obs = obsP;
  P.Ts = F3_TS_S;
  P.q = (cfgN == 20) ? Q_N20_F3 : Q_N40_F3;
  P.r_w = R_WHEEL;
  P.sgn = sgnCfg;
  P.vBat = vBat;
  P.modo = modo;
  P.est = est;
  P.k[0] = k1; P.k[1] = k2; P.k[2] = k3; P.k[3] = k4;
  P.vPorN = vPorN;
  for (int i = 0; i < 4; i++) P.ko[i] = ko[i];
  P.kp = piKp; P.ki = piKi;
  P.piSat = (piSat < (float)pwmMax) ? piSat : (float)pwmMax;
  P.aw = piAw;
  P.dzPos = dzpos; P.dzNeg = dzneg;
  P.pwmMax = (float)pwmMax;
  P.rampa = rampaMs / 1000.0f;
  P.angMax = angMax * DEG2RAD;
  P.aF = (fvHz > 0.0f) ? expf(-2.0f * PI * fvHz * F3_TS_S) : 0.0f;
  P.kpYaw = kpYawG; P.kiYaw = kiYawG; P.duMax = duMaxYaw; P.dw = D_WHEELS;   // F4: yaw
  P.kpYawW = kpYawWG; P.kiYawW = kiYawWG; P.dWMax = dWMaxYaw;                // F4: yaw de los modos 2 y 3
  P.rMax = rAccMax;                                                          // F4: modo 3
  return P;
}

// ==================================================
// == SETUP ==
// ==================================================
void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  // Con el USB conectado y sin monitor serie abierto, Serial.print se
  // bloqueaba esperando al host (ensayo E, 30/11: una muestra cada 2 s).
  // Timeout 0: si nadie lee, el texto se descarta y el lazo no se traba.
  Serial.setTxTimeoutMs(0);
#endif
  delay(1000);

  // 0. Restaurar valores guardados
  if (prefs.begin(NVS_NAMESPACE, true)) {
    if (prefs.isKey("modo")) {
      // F3: 'modo', k1..k4, 'rk', 'dirl' y 'dirr' ya NO se restauran (los de
      // la flash eran del control anterior; rk = 0,2 era el peor caso, D8).
      // Salen de 'config' (D9) y de los valores por defecto.
      Ts = prefs.getInt("ts", Ts);
      vBat = prefs.getFloat("vbat", vBat);
      // F1: la zona muerta y el piso de PWM guardados ANTES de F1 eran los
      // del decaimiento rapido (dz ~4,3 V): solo se restauran si los grabo
      // este firmware ('cfgver' = 2). Si no, quedan en 0.
      if (prefs.getInt("cfgver", 0) >= 2) {
        dzpos = prefs.getFloat("dzpos", dzpos);
        dzneg = prefs.getFloat("dzneg", dzneg);
        aplicarConfig(prefs.getInt("cfgn", cfgN));
        piKp = prefs.getFloat("kpw", piKp);
        piKi = prefs.getFloat("kiw", piKi);
        piSat = prefs.getFloat("pisat", piSat);
      } else {
        Serial.println("Flash anterior a F1: dzpos/dzneg/pwmmin quedan en 0.");
      }
      qang = prefs.getFloat("qang", qang);
      qbias = prefs.getFloat("qbias", qbias);
      angArranque = prefs.getFloat("angarr", angArranque);
      angMax = prefs.getFloat("angmax", angMax);
      invAng = prefs.getInt("invang", invAng);
      invGiro = prefs.getInt("invgiro", invGiro);
      Serial.println("Valores restaurados desde flash.");
    }
    prefs.end();
  }
  // F3: signos, observador y ganancias de D9 de la configuracion (si la flash
  // tenia 'cfgn', ya se aplico arriba y esto repite lo mismo; kpw/kiw
  // restaurados se respetan).
  {
    float kpG = piKp, kiG = piKi;
    aplicarConfig(cfgN);
    piKp = kpG; piKi = kiG;
  }

  // 1. MPU6050 (auto-cal de BIAS al arrancar: pose indiferente.
  //    El CERO = offset de montaje, constante: se restaura de flash y
  //    se fija UNA vez con el robot verdaderamente vertical ('cero')).
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  if (mpuIniciar()) {
    Serial.println("Auto-cal de bias en 2 s... robot QUIETO.");
    delay(2000);
    mpuCalibrarBias();
    prefs.begin(NVS_NAMESPACE, true);
    if (prefs.isKey("offtilt")) {
      offTilt = prefs.getFloat("offtilt", 0);
      Serial.printf("Offset de montaje restaurado: %.2f deg\n", offTilt / DEG2RAD);
    } else {
      Serial.printf("Offset no guardado: se usa el de E2 (%.2f deg). Medirlo colgado: 'cerocolgado'.\n",
                    OFFTILT_E2_DEG);
    }
    accOffX = prefs.getFloat("accoffx", accOffX);
    accOffZ = prefs.getFloat("accoffz", accOffZ);
    Serial.printf("Offsets acel X/Z: %.4f / %.4f g\n", accOffX, accOffZ);
    prefs.end();
    Kalman_Init(&kalman);
    kalman.angle = offTilt;
    thetaP = 0;
    mpuOK = true;
    Serial.println("MPU6050 listo.");
  } else {
    Serial.println("MPU6050 NO encontrado.");
  }

  // 2. BLE
  NimBLEDevice::init("BalancinCyS");
  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  NimBLEService* pNusService = pServer->createService(NUS_SERVICE_UUID);
  NimBLECharacteristic* pRxCharacteristic =
      pNusService->createCharacteristic(NUS_CHARACTERISTIC_UUID_RX, NIMBLE_PROPERTY::WRITE);
  pRxCharacteristic->setCallbacks(new MyCharacteristicCallbacks());
  pTxCharacteristic =
      pNusService->createCharacteristic(NUS_CHARACTERISTIC_UUID_TX, NIMBLE_PROPERTY::NOTIFY);
  pNusService->start();
  // Servicio de telemetria: solo Notify, para la PC (gemelo digital).
  NimBLEService* pTlmService = pServer->createService(TLM_SERVICE_UUID);
  pTlmCharacteristic =
      pTlmService->createCharacteristic(TLM_CHAR_UUID, NIMBLE_PROPERTY::NOTIFY);
  pTlmCharacteristic->setCallbacks(new TlmCallbacks());
  pTlmService->start();
  NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->setName("BalancinCyS");
  pAdvertising->addServiceUUID(pNusService->getUUID());
  pAdvertising->addServiceUUID(pTlmService->getUUID());
  pAdvertising->start();
  Serial.println("Esperando conexion BLE...");

  // 3. Encoders
  pinMode(ENC_L_A, INPUT_PULLUP);
  pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP);
  pinMode(ENC_R_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), onEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), onEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), onEncR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), onEncR, CHANGE);

  // 4. Motores
  pinMode(MOT_L_A, OUTPUT);
  pinMode(MOT_L_B, OUTPUT);
  pinMode(MOT_R_A, OUTPUT);
  pinMode(MOT_R_B, OUTPUT);
  analogWriteResolution(MOT_L_A, 8);
  analogWriteResolution(MOT_L_B, 8);
  analogWriteResolution(MOT_R_A, 8);
  analogWriteResolution(MOT_R_B, 8);
  analogWriteFrequency(MOT_L_A, 25000);
  analogWriteFrequency(MOT_L_B, 25000);
  analogWriteFrequency(MOT_R_A, 25000);
  analogWriteFrequency(MOT_R_B, 25000);
  setMotors(0, 0);

  // 5. Boton
  pinMode(PIN_BOTON, INPUT_PULLUP);

  // 6. Tarea de control. Prioridad 7 (la de siempre). OJO (F3): el comentario
  //    anterior decia "por encima del host BLE ~5", pero en NimBLE-Arduino el
  //    host corre con configMAX_PRIORITIES - 4 (21) y el controlador BT con
  //    ESP_TASK_PRIO_MAX - 2 (23): los dos pueden interrumpir al lazo. Cuanto
  //    afecta se mide con 'jitter' (anexo, ensayo J);
  //    'prio' la cambia sin reflashear.
  xTaskCreatePinnedToCore(
      TaskControl, "Control", 4096, NULL, prioCtrl, &h_TaskControl, 0);

  Serial.println("Setup completo. Escribir 'help' por BLE.");
  Serial.println("Comandos: 'arranque' para balancear, 'freno' para parar.");
}

// ==================================================
// == TAREA DE CONTROL (Ts ms) ==
// ==================================================
void TaskControl(void* pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();

  long lastPosL = 0, lastPosR = 0;
  unsigned long prevMicros = 0;

  // PI de velocidad por motor (vseq, M8)
  float piIL = 0, piIR = 0;          // integradores (PWM)
  int regModoAnt = 0;                // para reiniciar el PI al empezar un vseq
  int piMalSigno = 0;                // ciclos con u y w de signo opuesto (seguridad)

  // F3: estado del control de D9 (observador en cero, alpha desde el arranque)
  memset(&balE, 0, sizeof(balE));
  memset(&balS, 0, sizeof(balS));
  {
    noInterrupts();
    long pL0 = posL, pR0 = posR;
    interrupts();
    balE.c0 = ((float)pL0 + (float)pR0) * 0.5f;
    balE.lastPL = pL0; balE.lastPR = pR0;
  }

  for (;;) {
    TickType_t xFrequency = pdMS_TO_TICKS(Ts);
    if (xFrequency < 1) xFrequency = 1;
    vTaskDelayUntil(&xLastWakeTime, xFrequency);

    unsigned long nowUs = micros();
    int8_t dT01 = 0;                   // periodo - Ts en 0,1 ms (registro)
    bool atrasado = false;
    if (jReset) {
      jN = 0; jAtr = 0; jAtr1 = 0; jPerd = 0; jAdel = 0;
      jTmin = 0xFFFFFFFF; jTmax = 0; jEjMax = 0; jEjMitad = 0;
      jSumT = 0; jSumD2 = 0; jSumEj = 0;
      jReset = false;
    }
    if (prevMicros != 0) {
      tCicloUs = nowUs - prevMicros;
      // F3: estadistica del periodo ('jitter')
      uint32_t T = (uint32_t)tCicloUs;
      int32_t tsUs = Ts * 1000;
      int32_t d = (int32_t)T - tsUs;
      jN = jN + 1;
      jSumT += T;
      jSumD2 += (uint64_t)((int64_t)d * d);
      if (T < jTmin) jTmin = T;
      if (T > jTmax) jTmax = T;
      if (d > 500) { jAtr = jAtr + 1; jAtrTot = jAtrTot + 1; atrasado = true; }
      if (d > 1000) jAtr1 = jAtr1 + 1;
      if ((int32_t)T >= 2 * tsUs - 500) jPerd = jPerd + 1;
      if (d < -500) jAdel = jAdel + 1;
      int32_t d01 = d / 100;
      dT01 = (int8_t)((d01 > 127) ? 127 : ((d01 < -127) ? -127 : d01));
    }
    prevMicros = nowUs;
    bool balHecho = false;             // F3: este ciclo corrio balPaso (control D9 armado)
    bool armarAhora = false;           // F3: este ciclo se arma el control D9
    float giroMod = 0.0f, thdK = 0.0f, bK = 0.0f;   // giro y Kalman en el sentido de theta

    float dt = Ts / 1000.0f;
    if (dt < 0.001f) dt = 0.001f;

    // --- MPU + Kalman (siempre, tambien pausado) ---
    if (mpuOK && !mpuCalibrando) {
      mpuLeer();
      // Montaje: X vertical, Y lateral, Z al frente.
      // theta_p > 0 inclinado hacia el avance (+x): atan2(az,ax)<0 al
      // inclinarse adelante, por eso se niega. F3: el giro crudo gy tiene
      // el signo CONTRARIO a d(-atan2)/dt en este montaje: invGiro = -1.
      float tiltAccel = -atan2f(az_g, ax_g);
      // COMPENSACION de la aceleracion de traslacion (frente D):
      // el acelerometro mide theta - xdd/g; con los encoders se estima
      // xdd y se devuelve la referencia absoluta: theta + xdd_est/g.
      if (comp) tiltAccel += xddEst / 9.81f;
      float rate = invGiro * gy_dps * DEG2RAD;    // rad/s

      // --- Angulo SOLO GIRO (integral + leak, estilo Pololu/MPU6050_light)
      //     para diagnostico y para el modo filtro 1 ---
      angGiro += rate * dt;
      angGiro *= (1.0f - dt / 10.0f);   // leak a cero con tau=10 s
      angAccelD = invAng * tiltAccel;   // diagnostico (crudo del acel)

      // --- Seleccion del estimador (A/B test del MPU) ---
      if (filtro == 0) {  // Kalman (default)
        float angK = Kalman_GetAngle(&kalman, tiltAccel, rate, dt) - offTilt;
        thetaP = invAng * angK;
        thetaPDot = rate - kalman.bias;
        biasKalman = kalman.bias;
      } else if (filtro == 1) {  // SOLO GIRO + leak (sin acelerometro)
        thetaP = angGiro;
        thetaPDot = rate;
      } else {  // filtro 2: complementario alpha
        thetaP = alphaF * (thetaP + rate * dt) + (1.0f - alphaF) * invAng * tiltAccel;
        thetaPDot = rate;
      }
      thetaP += trim * DEG2RAD;
      // F3: giro y Kalman en el sentido de theta (d thetaP/dt = invAng*rate)
      giroMod = invAng * rate;
      bK = (filtro == 0) ? invAng * kalman.bias : 0.0f;
      thdK = giroMod - bK;
    }

    // --- Encoders -> velocidades ---
    noInterrupts();
    long pL = posL;
    long pR = posR;
    interrupts();
    float velL = dirL * (float)(pL - lastPosL) / dt / CUENTAS_REV * 2.0f * PI; // rad/s motor
    float velR = dirR * (float)(pR - lastPosR) / dt / CUENTAS_REV * 2.0f * PI;
    lastPosL = pL;
    lastPosR = pR;

    omegaL = velL / N_REDUCTOR; // rueda
    omegaR = velR / N_REDUCTOR;
    velX = (omegaL + omegaR) / 2.0f * R_WHEEL;
    posX += velX * dt;
    psiDot = (omegaR - omegaL) * R_WHEEL / D_WHEELS;

    // --- Aceleracion estimada de la base (para la compensacion del acel) ---
    // diferencia de la velocidad + suavizado de primer orden (FIR simple):
    // la cuantizacion del encoder produce pasos de ~1.4 m/s2 en la
    // diferenciacion pura; el filtro los promedia (ver E15 y frente D).
    float xdd = (velX - velXAnt) / dt;
    velXAnt = velX;
    xddEst += 0.3f * (xdd - xddEst);

    BalParam P = balParamActual();      // F3: parametros del control de D9 de este ciclo

    // F3: el cuerpo del ciclo va dentro de un do { ... } while (0): cada
    // 'continue' de abajo (pausa, freno, ensayos) sale del bloque y sigue
    // con el final comun del ciclo (observador, registro del balance y
    // tiempo de ejecucion), que asi corre en TODOS los ciclos.
    do {
    // --- Registro en RAM: escalon / rampa (el lazo NO toca los motores) ---
    // (se evalua en todos los ciclos: un 'vseq' nuevo arranca con I = 0
    //  aunque el anterior se haya cortado con 'freno')
    int rmAct = regModo;
    if (rmAct == 4 && regModoAnt != 4) { piIL = piIR = 0; piMalSigno = 0; }
    regModoAnt = rmAct;
    if (rmAct >= 1 && rmAct <= 4) {     // (5 = registro del balance: se graba al final)
      uint32_t te = millis() - regT0;
      float uL = 0, uR = 0;
      float ref = 0;
      bool fin = false;
      if (rmAct == 1) {                       // escalon y despues apagado
        if (te < regT1) { uL = regUL; uR = regUR; }
        else if (te >= regT1 + regT2) fin = true;
      } else if (rmAct == 2) {                // rampa triangular 0 -> pico -> 0
        if (te < regT1) {
          float f = (float)te / regT1;
          uL = f * regUL; uR = f * regUR;
        } else if (te < 2 * regT1) {
          float f = (float)(2 * regT1 - te) / regT1;
          uL = f * regUL; uR = f * regUR;
        } else if (te >= 2 * regT1 + regT2) fin = true;
      } else if (rmAct == 3) {                // 3: secuencia de niveles ('seq')
        uint32_t k = te / regT1;
        if (k < (uint32_t)seqN) { uL = seqPwm[k]; uR = seqPwm[k]; }
        else fin = true;
      } else {                                  // 4: PI de velocidad ('vseq')
        uint32_t k = te / regT1;
        if (k < (uint32_t)seqN) {
          ref = seqRef[k];
          piRef = ref;
          // w con el signo crudo de las cuentas (PWM > 0 -> cuentas crecientes,
          // verificado en T3): el PI no depende de 'dirl'/'dirr'.
          float wmL = dirL * velL, wmR = dirR * velR;          // rad/s del motor
          float wL = wmL / N_REDUCTOR, wR = wmR / N_REDUCTOR;  // rad/s de rueda
          float pmax = (piSat < (float)pwmMax) ? piSat : (float)pwmMax;
          float eL = ref - wL, eR = ref - wR;
          float vL = piKp * eL + piIL;          // V pedidos
          float vR = piKp * eR + piIR;
          if (piDz > 0.0f) {                    // opcional, apagada por defecto
            if (fabsf(vL) > 0.01f) vL += (vL > 0 ? piDz : -piDz);
            if (fabsf(vR) > 0.01f) vR += (vR > 0 ? piDz : -piDz);
          }
          float pcL = vL / vBat * 255.0f;       // PWM pedido
          float pcR = vR / vBat * 255.0f;
          // Anti-windup: no integrar si el PWM esta saturado y el error
          // empuja hacia el mismo lado de la saturacion.
          bool satL = (fabsf(pcL) > pmax) && (eL * pcL > 0);
          bool satR = (fabsf(pcR) > pmax) && (eR * pcR > 0);
          if (!(piAw && satL)) piIL += piKi * dt * eL;
          if (!(piAw && satR)) piIR += piKi * dt * eR;
          uL = constrain(pcL, -pmax, pmax);
          uR = constrain(pcR, -pmax, pmax);
          if (!(piMot & 1)) { uL = 0; piIL = 0; }
          if (!(piMot & 2)) { uR = 0; piIR = 0; }
          // Seguridad: PWM fuerte y el motor girando FIRME al reves durante
          // 300 ms -> signo mal o rueda trabada: corta.
          bool malL = (fabsf(uL) > 0.8f * pmax) && (uL * wmL < 0) && (fabsf(wmL) > 100.0f);
          bool malR = (fabsf(uR) > 0.8f * pmax) && (uR * wmR < 0) && (fabsf(wmR) > 100.0f);
          piMalSigno = (malL || malR) ? piMalSigno + 1 : 0;
          if (piMalSigno * Ts > 300) {
            fin = true;
            btNotificar("VSEQ CORTADO: u y w de signo opuesto 300 ms.\n");
          }
        } else fin = true;
      }
      if (regN >= REG_N) fin = true;
      if (fin) {
        setMotors(0, 0);
        regModo = 0;
        piRef = 0;
        btNotificar("REG FIN: " + String(regN) + " muestras. 'volcar' para bajarlas.\n");
      } else {
        // PWM entero, igual que lo aplica setMotor (trunca hacia cero)
        int iL = (int)uL, iR = (int)uR;
        setMotors(iL, iR);
        Muestra& m = reg[regN];
        m.t = (uint32_t)nowUs;
        m.pL = pL; m.pR = pR;
        m.uL = (int16_t)iL; m.uR = (int16_t)iR;
        m.ang = (int16_t)constrain(thetaP / DEG2RAD * 100.0f, -32000.0f, 32000.0f);
        m.w = (int16_t)constrain(thetaPDot * 1000.0f, -32000.0f, 32000.0f);
        m.ref = (int16_t)constrain(ref * 100.0f, -32000.0f, 32000.0f);
        m.wL = (int16_t)constrain(omegaL * 100.0f, -32000.0f, 32000.0f);
        m.wR = (int16_t)constrain(omegaR * 100.0f, -32000.0f, 32000.0f);
        regN++;
      }
      continue;
    }

    // --- Prueba manual de motores (el lazo NO toca los motores) ---
    if (flagMotorManual) {
      setMotors(motorL, motorR);
      if (motorT > 0 && millis() > tMotorFin) {
        flagMotorManual = false;
        setMotors(0, 0);
        btNotificar("Motor: tiempo cumplido, motores en 0.\n");
      }
      continue;
    }

    // --- Pausa / seguridad ---
    if (isPaused) {
      armado = false;
      uF = 0;
      setMotors(0, 0);
      continue;
    }
    // Freno por angulo con el Kalman, solo antes de armar. Armado, el freno lo
    // decide balPaso con el theta del estimador elegido (como control_D9_paso.m).
    if (!armado && fabsf(thetaP) > angMax * DEG2RAD) {
      freno();
      continue;
    }

    // --- Armado: el control actua solo si esta cerca de la vertical ---
    // (se decide con el Kalman, que tiene el acelerometro; hasta este momento
    //  el observador esta atado al Kalman)
    if (!armado) {
      if (fabsf(thetaP) < angArranque * DEG2RAD) {
        if (Ts != 5) {
          btNotificar("NO SE ARMA: el control de D9 es para ts = 5 ms ('ts 5').\n");
          freno();
          continue;
        }
        armado = true;
        posX = 0; velX = 0;
        btPrintln("ARMADO: control activo.");
        // Este ciclo PWM 0; al final del ciclo se ata el observador al Kalman por
        // ultima vez y se arma (balArmar). El control actua desde el ciclo
        // siguiente, como en control_D9_inicio/control_D9_paso.
        armarAhora = true;
        setMotors(0, 0);
        continue;
      } else {
        setMotors(0, 0);
        continue;
      }
    }

    // --- Control de D9 (modo 0 LQR directo, modo 2 cascada) ---
    BalEntrada in;
    in.pL = pL; in.pR = pR;
    in.giro = giroMod;
    in.thK = thetaP; in.thdK = thdK;
    if (irxFlag) {                                  // arranca el avance pedido ('irx')
      float D = irxPend, T = balDuracion(D, irxV, IRX_AC_EF(D));
      balIrx(balE, D, T, irxKv, 0.25f);
      irxFlag = false;
    }
    if (giroFlag) {                                 // arranca el giro pedido ('girar')
      float D = giroPend, T = balDuracion(D, giroV * DEG2RAD, giroA * DEG2RAD);
      balGirar(balE, D, T, irxKv * D_WHEELS, YAW_V0);
      giroFlag = false;
    }
    balPaso(P, balE, in, balS);
    balHecho = true;
    uF = balS.v / ((vPorN > 0.0f) ? vPorN : 1.0f);   // diagnostico (N)
    if (balS.freno) {
      btNotificar("FRENO: |theta estimado| > angmax.\n");
      freno();
      continue;
    }
    setMotors((float)balS.pwmL, (float)balS.pwmR);
    pwmL = balS.pwmL; pwmR = balS.pwmR;
    } while (0);

    // ===== F3: final comun del ciclo =====
    // Observador: si no corrio balPaso, corre igual (correccion y prediccion
    // con el PWM que quedo aplicado). Sin el control armado (o en el ciclo en
    // que se arma) queda atado al Kalman.
    if (!balHecho) {
      bool anclar = (!armado) || armarAhora || isPaused;
      balLibre(P, balE, pL, pR, giroMod, pwmAplL, pwmAplR, anclar, thetaP, thdK, bK);
    }
    if (armarAhora) {
      balArmar(P, balE, pL, pR);
      // Registro del intento: arranca al armar si esta habilitado y libre
      if (regBal && regModo == 0 && !volcando && !regPend) {
        regTipo = 1; regN = 0; regCola = 0; regVioArmado = false; regFinPedido = false;
        regModo = 5;
        btNotificar("REG BALANCE: grabando (" + String(REG_NB) + " muestras como maximo).\n");
      } else if (regBal && regPend) {
        btNotificar("AVISO: registro de balance anterior sin volcar: este intento NO se graba.\n");
      }
    }
    obsTh = balE.xa[2];
    obsX = balE.xa[0];
    psiEnc = balPsi(P, balE, pL, pR);
    duYaw = balHecho ? balS.du : 0.0f;
    { float pr_, prd_, ff_; balYawRef(balE, pr_, prd_, ff_); psiRefG = pr_; }

    // Registro del intento de balance (regModo 5)
    if (regModo == 5) {
      bool armadoD9 = armado && !isPaused;
      if (armadoD9) regVioArmado = true;
      if (regVioArmado && !armadoD9) regCola = regCola + 1;
      if (regN < REG_NB) {
        MuestraBal& m = regB[regN];
        m.t = (uint32_t)nowUs;
        m.pL = (int32_t)pL; m.pR = (int32_t)pR;
        m.ax = axRaw; m.az = azRaw; m.gy = gyRaw;
        m.uL = (int16_t)pwmAplL; m.uR = (int16_t)pwmAplR;
        float vr = balHecho ? ((modo >= 2) ? balS.r * 100.0f : balS.v * 1000.0f) : 0.0f;
        m.v   = (int16_t)constrain(vr, -32767.0f, 32767.0f);
        m.th  = (int16_t)constrain(balE.xa[2] * 1e4f, -32767.0f, 32767.0f);
        m.thd = (int16_t)constrain(balE.xa[3] * 1e3f, -32767.0f, 32767.0f);
        m.x   = (int16_t)constrain(balE.xa[0] * 1e4f, -32767.0f, 32767.0f);
        m.xd  = (int16_t)constrain(balE.xa[1] * 1e4f, -32767.0f, 32767.0f);
        m.b   = (int16_t)constrain(balE.xa[4] * 1e5f, -32767.0f, 32767.0f);
        m.thK = (int16_t)constrain(thetaP * 1e4f, -32767.0f, 32767.0f);
        uint32_t ej = micros() - nowUs;
        m.tej = (uint16_t)((ej > 65535) ? 65535 : ej);
        m.fl = (uint8_t)((armado ? 1 : 0) | (isPaused ? 2 : 0) | (balE.freno ? 4 : 0) |
                         (est ? 8 : 0) | ((modo & 3) << 4) | (atrasado ? 64 : 0));
        m.dT = dT01;
        regN = regN + 1;
      }
      if (regN >= REG_NB || regCola >= 200 || regFinPedido) {
        regModo = 0;
        regPend = true;
        regFinPedido = false;
        btNotificar("REG FIN: " + String(regN) + " muestras de balance. 'volcar' para bajarlas.\n");
      }
    }

    // Tiempo de ejecucion del ciclo (desde que desperto)
    uint32_t ej = micros() - nowUs;
    tEjUlt = ej;
    jSumEj += ej;
    if (ej > jEjMax) jEjMax = ej;
    if (ej > (uint32_t)Ts * 500) jEjMitad = jEjMitad + 1;
  }
}

// ==================================================
// == LOOP ==
// ==================================================
void loop() {
  // A. BLE
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    oldDeviceConnected = false;
  }
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = true;
  }

  // B. Debug (stream de estados SOLO por Serial USB: el NUS BLE se
  //    satura con este caudal. Incluye el estado de armado)
  //    Campos: A=angulo del estimador, AA=acel crudo, AG=giro+leak,
  //    W=tasa, X=posicion, V=velX, P=psiDot, F=fuerza, PWML/PWMR=pwm,
  //    TC=tiempo de ciclo
  static uint32_t contTlm = 0;
  contTlm++;
  const char* est = isPaused ? "PAUSA" : (armado ? "ARM" : "ESPERA");
  char buf[240];
  if (tlmFmt == 1) {
    // F3: linea compacta (~50 caracteres): estado, theta del Kalman y del
    // observador (grados), x del observador (mm), PWM aplicado, atrasados
    sprintf(buf, "%s|A:%+.2f TH:%+.2f XO:%+.1f PWML:%d PWMR:%d NA:%lu",
            est, thetaP / DEG2RAD, obsTh / DEG2RAD, obsX * 1000.0f,
            pwmAplL, pwmAplR, (unsigned long)jAtrTot);
  } else {
    sprintf(buf, "%s|A:%+.2f AA:%+.2f AG:%+.2f W:%+.2f X:%+.3f V:%+.3f XD:%+.2f P:%+.2f F:%+.1f PWML:%+.0f PWMR:%+.0f TC:%lu TH:%+.2f NA:%lu TE:%lu",
            est, thetaP / DEG2RAD, angAccelD / DEG2RAD, angGiro / DEG2RAD,
            thetaPDot, posX, velX, xddEst, psiDot / DEG2RAD,
            uF, pwmL, pwmR, tCicloUs, obsTh / DEG2RAD, (unsigned long)jAtrTot,
            (unsigned long)tEjUlt);
  }
  if (dbg == 1) Serial.println(buf);
  // TELEMETRIA BLE (gemelo digital): independiente del dbg del Serial.
  // Solo emite si hay una PC suscripta al servicio TLM (el celular no
  // se suscribe nunca -> no se satura). Tasa reducida Ts*tlmDiv.
  if (streamble && pTlmCharacteristic != nullptr &&
      tlmSuscriptos() > 0 && (contTlm % tlmDiv) == 0) {
    pTlmCharacteristic->setValue((uint8_t*)buf, strlen(buf));
    pTlmCharacteristic->notify();
  }

  // C. Boton (pausa / reanudar con mantener+soltar)
  static bool lastStableBtn = HIGH;
  static unsigned long lastDebounceTime = 0;
  static int btnState = 0;
  const int debounceDelay = 50;
  bool lectura = digitalRead(PIN_BOTON);
  if (lectura != lastStableBtn) {
    if (millis() - lastDebounceTime > debounceDelay) {
      lastStableBtn = lectura;
      if (lectura == LOW) {
        if (!isPaused) {
          freno();
          btnState = 0;
        } else {
          btnState = 1;
        }
      } else {
        if (isPaused && btnState == 1) {
          isPaused = false;
          btPrintln("Reanudando.");
        }
        btnState = 0;
      }
    }
  }

  // D. Banderas del MPU
  if (flagMpuCal) {
    mpuCalibrando = true;
    mpuCalibrarBias();
    Kalman_Init(&kalman);
    kalman.angle = offTilt;
    thetaP = 0;
    mpuCalibrando = false;
    flagMpuCal = false;
    btPrintln("MPU calibrado.");
  }
  if (flagMpuZero) {
    mpuCalibrando = true;
    const int N = 300;
    float sum = 0;
    for (int i = 0; i < N; i++) {
      mpuLeer();
      sum += -atan2f(az_g, ax_g);
      delay(1);
    }
    offTilt = sum / N;
    prefs.begin(NVS_NAMESPACE, false);
    prefs.putFloat("offtilt", offTilt);
    prefs.end();
    mpuCalibrando = false;
    thetaP = 0;
    flagMpuZero = false;
    btPrintln("Cero fijado y guardado en flash.");
  }
  if (flagMpuAccCal) {
    mpuCalibrando = true;
    mpuCalibrarAccel();
    prefs.begin(NVS_NAMESPACE, false);
    prefs.putFloat("accoffx", accOffX);
    prefs.putFloat("accoffz", accOffZ);
    prefs.end();
    Kalman_Init(&kalman);
    kalman.angle = 0;
    thetaP = 0;
    mpuCalibrando = false;
    flagMpuAccCal = false;
    btPrintln("Acelerometro calibrado (offsets guardados).");
  }
  // F3: cero del angulo con el robot COLGADO del eje (parte redonda, libre de
  // girar, quieto). Colgado, el angulo crudo es 180 + offset; girando el
  // vector 180 grados: -atan2(-az, -ax) = offset (sin el salto de +-180).
  if (flagColgadoCero || flagColgadoVer) {
    mpuCalibrando = true;
    const int NC = 200;                // 1 s
    float s = 0, s2 = 0, sa = 0;
    for (int i = 0; i < NC; i++) {
      mpuLeer();
      float d = -atan2f(-az_g, -ax_g);
      s += d; s2 += d * d; sa += aMag;
      delay(5);
    }
    float m = s / NC;
    float sd = sqrtf(fmaxf(s2 / NC - m * m, 0.0f));
    float aMed = sa / NC;
    if (flagColgadoCero) {
      offTilt = m;
      prefs.begin(NVS_NAMESPACE, false);
      prefs.putFloat("offtilt", offTilt);
      prefs.end();
      btPrintln("CERO COLGADO: offset = " + String(m / DEG2RAD, 2) + " deg (sd " +
                String(sd / DEG2RAD, 2) + " deg, |a| " + String(aMed, 3) +
                " g). Guardado. Verificar con 'angcolgado' despues de volver a colgarlo.");
    } else {
      float corr = 180.0f + (m - offTilt) / DEG2RAD;   // angulo colgado corregido (0-360)
      btPrintln("COLGADO: crudo " + String(180.0f + m / DEG2RAD, 2) + " deg, corregido " +
                String(corr, 2) + " deg (sd " + String(sd / DEG2RAD, 2) + ", |a| " +
                String(aMed, 3) + " g). Criterio: 180 +- 0,5 -> " +
                String(fabsf(corr - 180.0f) <= 0.5f ? "CUMPLE" : "NO CUMPLE"));
    }
    if (sd / DEG2RAD > 0.5f || fabsf(aMed - 1.0f) > 0.05f)
      btPrintln("AVISO: no estaba quieto (sd > 0,5 deg o |a| lejos de 1 g): repetir.");
    // el Kalman cruzo +-180 colgado: se reinicia en la vertical
    Kalman_Init(&kalman);
    kalman.angle = offTilt;
    thetaP = 0;
    mpuCalibrando = false;
    flagColgadoCero = false;
    flagColgadoVer = false;
  }

  // E. Cola BLE
  btFlushCola();

  // F. Volcado del registro en RAM por el servicio TLM (solo si la PC esta
  //    suscripta). Hasta 8 muestras por vuelta (~400/s); si la cola de
  //    NimBLE esta llena, notify() devuelve false y se reintenta la misma
  //    muestra en la vuelta siguiente (no se pierden).
  if (volcando && regTipo == 1 && pTlmCharacteristic != nullptr &&
      tlmSuscriptos() > 0) {
    // F3: registro del balance. Primero el encabezado (lineas de texto "H:"
    // con los parametros del intento), despues las muestras en binario:
    // 'B' + indice (uint16, little endian) + MuestraBal (40 B) = 43 B, y al
    // final "FIN:n". Lo lee scripts_python/grabar_balance.py.
    char b[128];
    while (volHdr > 0) {
      int n = 0;
      switch (volHdr) {
        case 1: n = snprintf(b, sizeof(b), "H:fw=F3 cfgN=%d ts=%d vbat=%.3f modo=%d est=%d n=%d",
                             cfgN, Ts, vBat, modo, ::est, regN); break;
        case 2: n = snprintf(b, sizeof(b), "H:k1=%.6g k2=%.6g k3=%.6g k4=%.6g vporn=%.7g",
                             k1, k2, k3, k4, vPorN); break;
        case 3: n = snprintf(b, sizeof(b), "H:ko1=%.6g ko2=%.6g ko3=%.6g ko4=%.6g rmax=%.1f",
                             ko[0], ko[1], ko[2], ko[3], rAccMax); break;
        case 4: n = snprintf(b, sizeof(b), "H:kpw=%.6g kiw=%.6g pisat=%.0f piaw=%d dzpos=%.3f dzneg=%.3f pwmmax=%d",
                             piKp, piKi, piSat, piAw, dzpos, dzneg, pwmMax); break;
        case 5: n = snprintf(b, sizeof(b), "H:rampa_ms=%.0f fv=%.1f angarr=%.2f angmax=%.2f sgn=%.0f rw=%.6g prio=%d",
                             rampaMs, fvHz, angArranque, angMax, sgnCfg, R_WHEEL, prioCtrl); break;
        case 6: n = snprintf(b, sizeof(b), "H:filtro=%d rk=%.4g qang=%.4g qbias=%.4g comp=%d trim=%.3f",
                             filtro, rk, qang, qbias, comp, trim); break;
        case 7: n = snprintf(b, sizeof(b), "H:offtilt_deg=%.4f accoffx=%.6f accoffz=%.6f",
                             offTilt / DEG2RAD, accOffX, accOffZ); break;
        case 9: n = snprintf(b, sizeof(b), "H:kpyaw=%.4g kiyaw=%.4g dumaxyaw=%.3g dw=%.6g girov=%.1f",
                             kpYawG, kiYawG, duMaxYaw, D_WHEELS, giroV); break;
        case 10: n = snprintf(b, sizeof(b), "H:kpyaww=%.4g kiyaww=%.4g dwmaxyaw=%.3g irxv=%.3f irxkv=%.3f irxa=%.3f gira=%.1f",
                             kpYawWG, kiYawWG, dWMaxYaw, irxV, irxKv, irxA, giroA); break;
        case 8: n = snprintf(b, sizeof(b), "H:gbias_dps=%.5f invang=%d invgiro=%d glsb=%.1f alsb=%.0f",
                             gyroBiasY, invAng, invGiro, GYRO_LSB, ACCEL_LSB); break;
        default: n = 0; break;
      }
      if (n == 0) { volHdr = -1; break; }
      if (!pTlmCharacteristic->notify((const uint8_t*)b, (size_t)n)) break;
      volHdr = volHdr + 1;
    }
    if (volHdr < 0) {
      uint8_t pk[3 + sizeof(MuestraBal)];
      for (int k = 0; k < 8 && volIdx < regN; k++) {
        pk[0] = 'B';
        pk[1] = (uint8_t)(volIdx & 0xFF);
        pk[2] = (uint8_t)((volIdx >> 8) & 0xFF);
        memcpy(pk + 3, &regB[volIdx], sizeof(MuestraBal));
        if (!pTlmCharacteristic->notify(pk, sizeof(pk))) break;
        volIdx = volIdx + 1;
      }
      if (volIdx >= regN) {
        int n = snprintf(b, sizeof(b), "FIN:%d", regN);
        if (pTlmCharacteristic->notify((const uint8_t*)b, (size_t)n)) { volcando = false; volHdr = 0; }
      }
    }
  } else if (volcando && pTlmCharacteristic != nullptr &&
      tlmSuscriptos() > 0) {
    // F2: tres campos nuevos AL FINAL (ref, wL, wR en 0,01 rad/s de rueda): los 8
    // primeros quedan como antes (grabar_registro.py lee los dos formatos).
    char b[128];
    for (int k = 0; k < 8 && volIdx < regN; k++) {
      Muestra& m = reg[volIdx];
      int n = snprintf(b, sizeof(b), "R:%d %lu %ld %ld %d %d %d %d %d %d %d", volIdx,
                       (unsigned long)m.t, (long)m.pL, (long)m.pR,
                       m.uL, m.uR, m.ang, m.w, m.ref, m.wL, m.wR);
      if (!pTlmCharacteristic->notify((const uint8_t*)b, (size_t)n)) break;
      volIdx++;
    }
    if (volIdx >= regN) {
      int n = snprintf(b, sizeof(b), "FIN:%d", regN);
      if (pTlmCharacteristic->notify((const uint8_t*)b, (size_t)n)) volcando = false;
    }
  }

  vTaskDelay(pdMS_TO_TICKS(20));
}

// ==================================================
// == FRENO ==
// ==================================================
void freno() {
  setMotors(0, 0);
  isPaused = true;
  armado = false;
  uF = 0;
  flagMotorManual = false;
  // corta un escalon, rampa, seq o vseq en curso. El registro del balance
  // (5) sigue 1 s mas despues del freno (la caida) y se cierra solo.
  if (regModo != 5) regModo = 0;
  btPrintln("--- FRENO ---");
}

// ==================================================
// == SALIDA BLE (COLA) ==
// ==================================================
String txCola = "";
portMUX_TYPE txMux = portMUX_INITIALIZER_UNLOCKED;

void btNotificar(String s) {
  if (!deviceConnected) return;
  portENTER_CRITICAL(&txMux);
  txCola += s;
  if (txCola.length() > 8192) txCola = "";
  portEXIT_CRITICAL(&txMux);
}

void btPrint(String s) {
  Serial.print(s);
  btNotificar(s);
}

void btPrintln(String s) {
  btPrint(s + "\n");
}

void btFlushCola() {
  if (txCola.length() == 0) return;
  if (!deviceConnected || pTxCharacteristic == nullptr) {
    portENTER_CRITICAL(&txMux);
    txCola = "";
    portEXIT_CRITICAL(&txMux);
    return;
  }
  const int CHUNK = 20;
  const int MAX_ENVIOS = 3;
  for (int i = 0; i < MAX_ENVIOS; i++) {
    String chunk;
    portENTER_CRITICAL(&txMux);
    if (txCola.length() == 0) {
      portEXIT_CRITICAL(&txMux);
      break;
    }
    chunk = txCola.substring(0, CHUNK);
    txCola = txCola.substring(CHUNK);
    portEXIT_CRITICAL(&txMux);
    pTxCharacteristic->setValue(chunk.c_str());
    pTxCharacteristic->notify();
  }
}

// ==================================================
// == PERFILES ('perfil n' carga; 'balancear n' carga y arranca) ==
// ==================================================
// Solo se cargan en pausa. Ninguno toca vbat (medirla y 'vbat x.xx'), offtilt
// (medido colgado), los offsets del acelerometro ni el sesgo del giro.
// Perfiles finales (desde el 9/12; equivalencias con la numeracion anterior en
// anexo):
//   1 = LQR + PI: cascada de D9 (modo 2, observador, PI de D6 por motor)  <- por defecto
//   2 = PD + PI: PD de angulo en cascada (modo 3, observador, PI de D6 por motor)
// Los dos con yaw, irx, girar y los limites de movimiento (irxv irxa girov gira).
// El modo 0 (LQR directo en tension) y el modo 2/3 con otras ganancias siguen en el
// codigo, sin perfil, para reproducir los ensayos del anexo (comandos en el protocolo).
#define PB_K1 -11.413f
#define PB_K2 -10.423f
#define PB_K3 -15.655f
#define PB_K4 -1.104f
#define PB_FV 25.0f   // 4/12: 25 Hz mejor que 35 (perfil1_fv25_01/02 contra fv35_02: theta 0,65-0,79 contra 0,94 deg; PWM 17-20 contra 29)
#define PB_ANGMAX 30.0f
// PD de angulo en cascada (D9_control.md 17.2; simulacion/datos/D9/procesado/P17/ley_pd_firmware.md):
// a = -(K_theta theta + K_omega theta_d) [rad/s^2 de rueda]; r = integral de a, saturada a +-PD_RMAX
#define PD_KTH -857.1039f
#define PD_KW -72.94661f
#define PD_RMAX 100.0f

// Base comun: N = 20, ts 5, observador, angmax 30, signos, Kalman rk 5 (solo para armar),
// sin rampa ni zona muerta, yaw y limites de movimiento. Deja el modo 0 con las ganancias B.
void perfilBase() {
  aplicarConfig(20);              // N, r_w, d_w, signos, observador, PI de D6, k de D9
  Ts = 5;
  modo = 0; est = 1;
  k1 = PB_K1; k2 = PB_K2; k3 = PB_K3; k4 = PB_K4;
  fvHz = PB_FV;
  rampaMs = 0.0f;
  angMax = PB_ANGMAX;
  angArranque = 8.0f;
  invAng = 1; invGiro = -1;
  filtro = 0; rk = 5.0f; qang = 0.01f; qbias = 0.003f; comp = 1; trim = 0.0f;
  dzpos = 0.0f; dzneg = 0.0f; pwmMax = 255;
  kpYawG = YAW_KP; kiYawG = YAW_KI;       // yaw encendido (modo 0, en tension)
  kpYawWG = YAW_KPW; kiYawWG = YAW_KIW;   // yaw encendido (modos 2 y 3, en velocidad de rueda)
  irxV = 0.35f; irxA = 0.3f; giroV = 100.0f; giroA = 300.0f;   // limites de los movimientos (6/12)
}

// Perfil 1, LQR + PI: el lazo externo da r = -Ko s [rad/s de rueda] al PI de D6
// de cada motor (Kp 0,282, Ki 7,21, anti-windup). Ko = KO_N20 (D.cas.Ko de
// disenar_D9(20)). fv no actua en el modo 2: queda en 0.
void perfilCascada() {
  perfilBase();
  modo = 2;
  for (int i = 0; i < 4; i++) ko[i] = KO_N20[i];
  piKp = PI_KP_N20_F3; piKi = PI_KI_N20_F3; piAw = 1; piSat = 255.0f; piDz = 0.0f;
  fvHz = 0.0f;
}

// Perfil 2, PD + PI: modo 3. ko = [0 0 K_theta K_omega]; la consigna es la integral de la
// aceleracion, saturada a +-rmax. Sin lazo de posicion: 'irx' no regula x (queda disponible).
void perfilPDPI() {
  perfilCascada();
  modo = 3;
  ko[0] = 0.0f; ko[1] = 0.0f; ko[2] = PD_KTH; ko[3] = PD_KW;
  rAccMax = PD_RMAX;
}

void cargarPerfil(int n) {
  if (n < 1 || n > 2) {
    btPrintln("Perfiles: 1 LQR + PI (cascada) | 2 PD + PI");
    return;
  }
  if (!isPaused) { btPrintln("Perfil: primero 'freno' (solo se carga en pausa)."); return; }
  if (n == 1) perfilCascada(); else perfilPDPI();
  btPrintln("Perfil " + String(n) + (n == 1 ? " (LQR + PI)" : " (PD + PI)") + ": modo=" + String(modo) + " est=" + String(est) +
            " N=" + String(cfgN) + " ko=[" + String(ko[0], 2) + " " + String(ko[1], 2) + " " + String(ko[2], 2) + " " + String(ko[3], 3) +
            "] kpw=" + String(piKp, 3) + " kiw=" + String(piKi, 2) + " yaw=" + String((kpYawG != 0.0f || kpYawWG != 0.0f) ? "ON" : "off") +
            " angmax=" + String(angMax, 0) + " | vbat=" + String(vBat, 2) + " (cargar la medida) offtilt=" + String(offTilt / DEG2RAD, 2) + "deg");
}

// ==================================================
// == INTERPRETE DE COMANDOS ==
// ==================================================
void comandProcess(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() < 1) return;

  // Nombre y valor (F1): si hay un espacio, el nombre es todo lo anterior
  // (asi 'k1 -2' da nombre 'k1'; antes el nombre se cortaba en el digito y
  // quedaba 'k' con valor 1). Sin espacio se mantiene la forma corta
  // pegada ('ts1' = 'ts 1'), que no sirve para nombres con digitos.
  String nombre = "";
  int i = 0;
  int sp0 = cmd.indexOf(' ');
  if (sp0 > 0) {
    nombre = cmd.substring(0, sp0);
    i = sp0;
    while (i < (int)cmd.length() && cmd[i] == ' ') i++;
  } else {
    while (i < (int)cmd.length() && !isDigit(cmd[i]) && cmd[i] != '-' && cmd[i] != '.' && cmd[i] != '+') {
      nombre += cmd[i];
      i++;
    }
  }
  nombre.trim();
  String valorStr = cmd.substring(i);
  float valor = (valorStr.length() > 0) ? valorStr.toFloat() : 0;

  if (nombre == "help") {
    mostrarAyuda();
    return;
  }
  if (nombre == "mostrar") {
    mostrarValores();
    return;
  }
  if (nombre == "freno") {
    freno();
    return;
  }
  if (nombre == "balancear") {
    // Un solo comando: carga el perfil n y arranca. Sin numero: perfil 1 (cascada).
    if (!isPaused) { btPrintln("Ya esta activo."); return; }
    int pb = (valorStr.length() > 0) ? (int)valor : 1;
    if (pb < 1 || pb > 2) { btPrintln("balancear: perfil 1 (LQR + PI) o 2 (PD + PI)."); return; }
    cargarPerfil(pb);
    nombre = "arranque";            // sigue como 'arranque' (mismos chequeos)
  }
  if (nombre == "arranque") {
    if (isPaused) {
      // El control de D9 necesita Ts = 5 ms (matrices del observador) y la
      // bateria cargada en vbat (v -> PWM); con k1..k4 = 0 no hay control.
      if (Ts != 5) { btPrintln("NO: el control de D9 es para ts = 5 ms. 'ts 5'."); return; }
      if (vBat < 5.0f || vBat > 9.0f) { btPrintln("NO: vbat fuera de rango: medir la bateria y 'vbat x.xx'."); return; }
      if (modo >= 2)
        btPrintln("Control D9: modo=" + String(modo) + (modo == 3 ? " (PD + PI)" : " (CASCADA)") + " est=" + String(est) + " N=" + String(cfgN) +
                  " ko=[" + String(ko[0], 2) + " " + String(ko[1], 2) + " " + String(ko[2], 2) + " " + String(ko[3], 3) +
                  "] kpw=" + String(piKp, 3) + " kiw=" + String(piKi, 2) + " vbat=" + String(vBat, 2));
      else
        btPrintln("Control D9: modo=" + String(modo) + " est=" + String(est) + " N=" + String(cfgN) +
                  " k=[" + String(k1, 3) + " " + String(k2, 3) + " " + String(k3, 3) + " " + String(k4, 3) +
                  "] vbat=" + String(vBat, 2) + " rampa=" + String(rampaMs, 0) + " ms");
      if (est == 0 && rk < 1.0f) btPrintln("AVISO: est 0 con rk < 1 (el robot tenia 0,2; usar 'rk 5').");
      if (regPend && regBal) btPrintln("AVISO: hay un registro de balance sin volcar: este intento NO se graba.");
    }
    if (isPaused) {
      isPaused = false;
      btPrintln("Arrancando. El control se arma cuando |angulo| < angarranque.");
    } else {
      btPrintln("Ya esta activo.");
    }
    return;
  }
  if (nombre == "calibrar") {
    if (mpuOK) {
      flagMpuCal = true;
      btPrintln("Calibrando MPU... NO MOVER EL ROBOT.");
    } else {
      btPrintln("MPU no disponible.");
    }
    return;
  }
  if (nombre == "cero") {
    if (mpuOK) {
      flagMpuZero = true;
      btPrintln("Poniendo el angulo en 0.");
    } else {
      btPrintln("MPU no disponible.");
    }
    return;
  }
  if (nombre == "calaccel") {
    if (mpuOK) {
      flagMpuAccCal = true;
      btPrintln("Calibrando offsets del acelerometro... robot VERTICAL.");
    } else {
      btPrintln("MPU no disponible.");
    }
    return;
  }
  if (nombre == "cerocolgado" || nombre == "angcolgado") {
    // F3: offset del acelerometro con el robot colgado del eje (parte redonda,
    // libre de girar), quieto. 'cerocolgado' lo mide y lo guarda; 'angcolgado'
    // solo mide (verificacion: 180 +- 0,5 grados con el offset aplicado).
    if (!mpuOK) { btPrintln("MPU no disponible."); return; }
    if (!isPaused) { btPrintln("Primero 'freno' (el robot tiene que estar en pausa)."); return; }
    if (nombre == "cerocolgado") flagColgadoCero = true; else flagColgadoVer = true;
    btPrintln("Midiendo 1 s colgado... NO TOCAR.");
    return;
  }
  if (nombre == "jitter") {
    // F3: estadistica del periodo del lazo desde el ultimo 'jitter' (y reinicia)
    uint32_t n = jN;
    if (n == 0) { btPrintln("jitter: sin ciclos todavia."); jReset = true; return; }
    float tm = (float)((double)jSumT / n);
    float sd = sqrtf((float)((double)jSumD2 / n));
    float em = (float)((double)jSumEj / n);
    btPrintln("JITTER n=" + String(n) + " Ts=" + String(Ts) + "ms prio=" + String(prioCtrl) +
              " streamble=" + String(streamble) + " tlmdiv=" + String(tlmDiv) +
              " subs=" + String(tlmSuscriptos()));
    btPrintln("  T: media " + String(tm, 1) + " us, min " + String(jTmin) + ", max " + String(jTmax) +
              ", rms(T-Ts) " + String(sd, 1) + " us");
    btPrintln("  atrasados >0,5ms " + String(jAtr) + " (" + String(100.0f * jAtr / n, 3) + " %), >1ms " +
              String(jAtr1) + ", perdidos " + String(jPerd) + ", adelantados " + String(jAdel));
    btPrintln("  ejecucion: media " + String(em, 1) + " us, max " + String(jEjMax) +
              " us, > Ts/2: " + String(jEjMitad));
    jReset = true;
    return;
  }
  if (nombre == "grabar") {
    // F3: empieza ya el registro del balance (p. ej. antes de 'arranque', para
    // tener lo que pasa en la mano). Sigue hasta llenarse, 'regfin' o 1 s
    // despues del freno si se llego a armar.
    if (volcando || regModo != 0) { btPrintln("Registro ocupado."); return; }
    if (regPend) { btPrintln("Hay un registro de balance sin volcar: 'volcar' (o 'regborrar')."); return; }
    regTipo = 1; regN = 0; regCola = 0; regVioArmado = false; regFinPedido = false;
    regModo = 5;
    btPrintln("REG BALANCE: grabando (" + String(REG_NB) + " muestras como maximo).");
    return;
  }
  if (nombre == "regfin") {
    if (regModo == 5) regFinPedido = true;
    btPrintln("regfin.");
    return;
  }
  if (nombre == "regborrar") {
    // marca el registro de balance como ya bajado (el proximo intento lo pisa)
    regPend = false;
    btPrintln("Registro de balance liberado.");
    return;
  }
  if (nombre == "cargard9") {
    cargarD9();
    btPrintln("Ganancias D9 de N=" + String(cfgN) + ": k=[" + String(k1, 4) + " " + String(k2, 4) +
              " " + String(k3, 4) + " " + String(k4, 4) + "] ko=[" + String(ko[0], 3) + " " +
              String(ko[1], 3) + " " + String(ko[2], 3) + " " + String(ko[3], 3) + "]");
    return;
  }
  if (nombre == "perfil") {
    cargarPerfil((int)valor);
    return;
  }
  if (nombre == "tilt") {
    btPrintln("Angulo: " + String(thetaP / DEG2RAD, 2) +
              " deg | Vel: " + String(thetaPDot, 2) +
              " rad/s | bias: " + String(biasKalman, 4) +
              " | obs: " + String(obsTh / DEG2RAD, 2) + " deg, x " + String(obsX * 1000.0f, 1) +
              " mm | acel crudo: " + String(angAccelD / DEG2RAD, 2) + " deg | psi: " +
              String(psiEnc / DEG2RAD, 1) + " deg");
    return;
  }
  if (nombre == "enc") {
    btPrintln("OmegaL: " + String(velX - psiDot * D_WHEELS / 2.0f, 3) +
              " m/s | VelX: " + String(velX, 3) + " | PsiDot: " + String(psiDot / DEG2RAD, 2) + " deg/s");
    return;
  }
  if (nombre == "motor") {
    // Prueba de motor: 'motor L R' (indefinido) o 'motor L R T' (T ms)
    int sp = cmd.indexOf(' ', i + 1);
    float l = valor;
    float r = (sp > 0) ? cmd.substring(sp + 1).toFloat() : 0;
    float t = 0;
    int sp2 = (sp > 0) ? cmd.indexOf(' ', sp + 1) : -1;
    if (sp2 > 0) t = cmd.substring(sp2 + 1).toFloat();
    flagMotorManual = true;
    motorL = l; motorR = r; motorT = t;
    tMotorFin = millis() + (unsigned long)t;
    if (t > 0) {
      btPrintln("Motores: " + String(l) + " / " + String(r) + " durante " + String(t) + " ms.");
    } else {
      btPrintln("Motores: " + String(l) + " / " + String(r) + " (hasta 'motor 0 0' o 'freno').");
    }
    return;
  }
  if (nombre == "escalon" || nombre == "rampa") {
    // 'escalon uL uR ton toff': PWM (uL, uR) durante ton ms y 0 durante toff
    //   (toff: con decay 0 rueda libre -> desaceleracion por friccion)
    // 'rampa pico ton toff': rampa triangular 0 -> pico -> 0 en los dos
    //   motores (ton ms de subida, ton de bajada) y toff ms en 0
    // Graba una muestra por ciclo de control (Ts) hasta REG_N.
    float a[4] = {0, 0, 0, 0};
    int n = 0;
    String resto = cmd.substring(i);
    resto.trim();
    while (resto.length() > 0 && n < 4) {
      int sp = resto.indexOf(' ');
      String tok = (sp < 0) ? resto : resto.substring(0, sp);
      a[n++] = tok.toFloat();
      resto = (sp < 0) ? "" : resto.substring(sp + 1);
      resto.trim();
    }
    if (volcando || regModo != 0) { btPrintln("Registro ocupado."); return; }
    if (regPend) { btPrintln("Hay un registro de balance sin volcar: 'volcar' (o 'regborrar')."); return; }
    bool esc = (nombre == "escalon");
    if ((esc && n < 4) || (!esc && n < 3)) {
      btPrintln(esc ? "Uso: escalon uL uR ton_ms toff_ms" : "Uso: rampa pico ton_ms toff_ms");
      return;
    }
    if (esc) { regUL = a[0]; regUR = a[1]; regT1 = (uint32_t)a[2]; regT2 = (uint32_t)a[3]; }
    else     { regUL = a[0]; regUR = a[0]; regT1 = (uint32_t)a[1]; regT2 = (uint32_t)a[2]; }
    uint32_t dur = esc ? regT1 + regT2 : 2 * regT1 + regT2;
    if (regT1 == 0 || dur / (uint32_t)Ts > REG_N) {
      btPrintln("Duracion invalida: maximo " + String(REG_N * Ts) + " ms con ts=" + String(Ts));
      return;
    }
    flagMotorManual = false;
    regN = 0;
    regT0 = millis();
    regTipo = 0;
    regModo = esc ? 1 : 2;
    btPrintln(String(esc ? "ESCALON" : "RAMPA") + " en curso: " + String(dur) +
              " ms, ts=" + String(Ts) + " ms, decay=" + String(decayLento));
    return;
  }
  if (nombre == "seq") {
    // 'seq dt p1 p2 ... pn': niveles de PWM (los dos motores), dt ms cada uno
    // (hasta SEQ_MAX niveles). Secuencia de validacion: escalera con
    // inversiones de sentido, distinta de los ensayos de identificacion.
    if (volcando || regModo != 0) { btPrintln("Registro ocupado."); return; }
    if (regPend) { btPrintln("Hay un registro de balance sin volcar: 'volcar' (o 'regborrar')."); return; }
    String resto = cmd.substring(i);
    resto.trim();
    float v[SEQ_MAX + 1];
    int n = 0;
    while (resto.length() > 0 && n < SEQ_MAX + 1) {
      int sp = resto.indexOf(' ');
      String tok = (sp < 0) ? resto : resto.substring(0, sp);
      v[n++] = tok.toFloat();
      resto = (sp < 0) ? "" : resto.substring(sp + 1);
      resto.trim();
    }
    if (n < 2 || v[0] < 1) { btPrintln("Uso: seq dt_ms p1 p2 ... (hasta 24 niveles)"); return; }
    uint32_t dt = (uint32_t)v[0];
    if ((uint32_t)(n - 1) * dt / (uint32_t)Ts > REG_N) {
      btPrintln("Secuencia larga: maximo " + String(REG_N * Ts) + " ms con ts=" + String(Ts));
      return;
    }
    for (int k = 1; k < n; k++) seqPwm[k - 1] = (int16_t)constrain(v[k], -255.0f, 255.0f);
    seqN = n - 1;
    flagMotorManual = false;
    regT1 = dt;
    regN = 0;
    regT0 = millis();
    regTipo = 0;
    regModo = 3;
    btPrintln("SEQ en curso: " + String(seqN) + " niveles de " + String(dt) + " ms, ts=" +
              String(Ts) + ", decay=" + String(decayLento));
    return;
  }
  if (nombre == "vseq") {
    // 'vseq dt r1 r2 ... rn' (F2, M8): lazo PI de velocidad por motor con
    // referencias r1..rn (rad/s de RUEDA), dt ms cada una (hasta SEQ_MAX).
    // Un escalon: 'vseq 500 0 15 15 0'.
    // Registra en RAM como 'seq' (t, cuentas, PWM, ref, w estimada).
    if (volcando || regModo != 0) { btPrintln("Registro ocupado."); return; }
    if (regPend) { btPrintln("Hay un registro de balance sin volcar: 'volcar' (o 'regborrar')."); return; }
    String resto = cmd.substring(i);
    resto.trim();
    float v[SEQ_MAX + 1];
    int n = 0;
    while (resto.length() > 0 && n < SEQ_MAX + 1) {
      int sp = resto.indexOf(' ');
      String tok = (sp < 0) ? resto : resto.substring(0, sp);
      v[n++] = tok.toFloat();
      resto = (sp < 0) ? "" : resto.substring(sp + 1);
      resto.trim();
    }
    if (n < 2 || v[0] < 1) { btPrintln("Uso: vseq dt_ms r1 r2 ... (rad/s de rueda, hasta 24)"); return; }
    if (piKp == 0.0f && piKi == 0.0f) { btPrintln("Kp = Ki = 0: cargar 'kpw' y 'kiw' antes."); return; }
    if (vBat < 5.0f || vBat > 9.0f) { btPrintln("vbat fuera de rango: medir la bateria y 'vbat x.xx'."); return; }
    uint32_t dt = (uint32_t)v[0];
    if ((uint32_t)(n - 1) * dt / (uint32_t)Ts > REG_N) {
      btPrintln("Secuencia larga: maximo " + String(REG_N * Ts) + " ms con ts=" + String(Ts));
      return;
    }
    for (int k = 1; k < n; k++) seqRef[k - 1] = constrain(v[k], -150.0f, 150.0f);
    seqN = n - 1;
    flagMotorManual = false;
    regT1 = dt;
    regN = 0;
    regT0 = millis();
    regTipo = 0;
    regModo = 4;
    btPrintln("VSEQ en curso: " + String(seqN) + " refs de " + String(dt) + " ms, ts=" +
              String(Ts) + ", N=" + String(cfgN) + ", vbat=" + String(vBat, 2) +
              ", kpw=" + String(piKp, 4) + ", kiw=" + String(piKi, 4) +
              ", pisat=" + String(piSat, 0) + ", piaw=" + String(piAw) +
              ", pimot=" + String(piMot) + ", decay=" + String(decayLento));
    return;
  }
  if (nombre == "volcar") {
    if (regModo != 0) { btPrintln("Registro en curso."); return; }
    volIdx = 0;
    volHdr = (regTipo == 1) ? 1 : 0;    // F3: el balance manda primero el encabezado
    volcando = true;
    btPrintln("Volcando " + String(regN) + " muestras por TLM.");
    return;
  }
  if (nombre == "borrarflash") {
    // F3: borra TODOS los valores guardados (espacio "balancin": ganancias,
    // offsets del acelerometro, offtilt, vbat, config...) y reinicia. El robot
    // arranca con los valores por defecto de este firmware. Despues hay que
    // medir el cero colgado ('cerocolgado') y, si se quiere, 'calaccel'.
    if (!isPaused) { btPrintln("Primero 'freno'."); return; }
    prefs.begin(NVS_NAMESPACE, false);
    prefs.clear();
    prefs.end();
    btPrintln("Flash borrada. Reiniciando en 1 s...");
    delay(1000);
    ESP.restart();
    return;
  }
  if (nombre == "guardar") {
    prefs.begin(NVS_NAMESPACE, false);
    prefs.putInt("modo", modo);
    prefs.putInt("ts", Ts);
    prefs.putFloat("k1", k1); prefs.putFloat("k2", k2);
    prefs.putFloat("k3", k3); prefs.putFloat("k4", k4);
    prefs.putFloat("vbat", vBat); prefs.putFloat("dzpos", dzpos);
    prefs.putFloat("dzneg", dzneg);
    prefs.putFloat("qang", qang); prefs.putFloat("qbias", qbias);
    prefs.putFloat("rk", rk);
    prefs.putFloat("angarr", angArranque); prefs.putFloat("angmax", angMax);
    prefs.putInt("dirl", dirL); prefs.putInt("dirr", dirR);
    prefs.putInt("invang", invAng); prefs.putInt("invgiro", invGiro);
    prefs.putInt("cfgn", cfgN);
    prefs.putFloat("kpw", piKp); prefs.putFloat("kiw", piKi);
    prefs.putFloat("pisat", piSat);
    prefs.putInt("cfgver", 2);    // F1: marca de valores grabados por este firmware
    prefs.end();
    btPrintln("Guardado en flash.");
    return;
  }

  if (valorStr.length() == 0) {
    btPrintln("Falta el valor. Escribir 'help'.");
    return;
  }

  if (nombre == "modo") { if ((int)valor == 0 || (int)valor == 2 || (int)valor == 3) modo = (int)valor; else { btPrintln("modo: 0 = LQR directo en tension, 2 = cascada (LQR + PI), 3 = PD + PI."); return; } }
  else if (nombre == "est") est = (valor > 0.5f) ? 1 : 0;      // F3: 1 observador, 0 Kalman
  else if (nombre == "ko1") ko[0] = valor;                     // F3: cascada (modo 2)
  else if (nombre == "ko2") ko[1] = valor;
  else if (nombre == "ko3") ko[2] = valor;
  else if (nombre == "ko4") ko[3] = valor;
  else if (nombre == "rmax") rAccMax = constrain(valor, 1, 200);   // modo 3: saturacion de la consigna integrada [rad/s de rueda]
  else if (nombre == "fv") fvHz = constrain(valor, 0, 100);   // F4: pasabajos de v (Hz), 0 = apagado
  else if (nombre == "irx") {                                  // avance [mm]
    irxPend = constrain(valor, -1000, 1000) / 1000.0f; irxFlag = true;
    float Tx = balDuracion(irxPend, irxV, IRX_AC_EF(irxPend));
    if (Tx < 0.5f) Tx = 0.5f;                                   // piso de balIrx
    btPrintln("irx " + String(irxPend * 1000.0f, 0) + " mm en " + String(Tx, 2) + " s (v pico " +
              String(2.0f * fabsf(irxPend) / Tx, 2) + " m/s, a pico " + String(6.2831853f * fabsf(irxPend) / (Tx * Tx), 2) + " m/s2)");
    return;
  }
  else if (nombre == "irxv") irxV = constrain(valor, 0.02, 1.0);   // velocidad maxima del avance [m/s]
  else if (nombre == "irxa") irxA = constrain(valor, 0.05, 5.0);   // aceleracion maxima del avance [m/s^2]
  else if (nombre == "yaw") {                                  // F4: lazo de yaw (modo 0)
    if (valor > 0.5f) { kpYawG = YAW_KP; kiYawG = YAW_KI; kpYawWG = YAW_KPW; kiYawWG = YAW_KIW; }
    else { kpYawG = 0.0f; kiYawG = 0.0f; kpYawWG = 0.0f; kiYawWG = 0.0f; }
    btPrintln("yaw: modo 0 kpyaw=" + String(kpYawG, 3) + " kiyaw=" + String(kiYawG, 3) + " V | modo 2 kpyaww=" +
              String(kpYawWG, 1) + " kiyaww=" + String(kiYawWG, 1) + " rad/s (" +
              String((kpYawG != 0.0f || kiYawG != 0.0f || kpYawWG != 0.0f || kiYawWG != 0.0f) ? "ENCENDIDO" : "apagado") + ")");
    return;
  }
  else if (nombre == "girar") {                                // F4: giro relativo [grados]
    bool yawOn = (modo >= 2) ? (kpYawWG != 0.0f || kiYawWG != 0.0f) : (kpYawG != 0.0f || kiYawG != 0.0f);
    if (!yawOn) { btPrintln("girar: el yaw esta apagado ('yaw 1')."); return; }
    if (!armado || isPaused || (modo != 0 && modo != 2 && modo != 3)) { btPrintln("girar: solo con el control armado (modo 0, 2 o 3)."); return; }
    if (giroFlag || balGiroEnCurso(balE)) { btPrintln("girar: todavia esta girando; esperar a que termine."); return; }
    float g = constrain(valor, -360, 360);
    giroPend = g * DEG2RAD; giroFlag = true;
    float Tg = balDuracion(giroPend, giroV * DEG2RAD, giroA * DEG2RAD);
    if (Tg < 0.5f) Tg = 0.5f;                                   // piso de balGirar
    btPrintln("girar " + String(g, 1) + " deg en " + String(Tg, 2) +
              " s (rumbo de referencia: " + String((psiRefG + giroPend) / DEG2RAD, 1) + " deg)");
    return;
  }
  else if (nombre == "girov") giroV = constrain(valor, 5, 360);   // velocidad maxima del giro [grados/s]
  else if (nombre == "gira") giroA = constrain(valor, 10, 2000);  // aceleracion maxima del giro [grados/s^2]
  else if (nombre == "kpyaww") kpYawWG = constrain(valor, 0, 200);   // F4: yaw del modo 2 [rad/s por rad]
  else if (nombre == "kiyaww") kiYawWG = constrain(valor, 0, 200);
  else if (nombre == "dwmaxyaw") dWMaxYaw = constrain(valor, 0, 40);
  else if (nombre == "kpyaw") kpYawG = constrain(valor, 0, 20);
  else if (nombre == "kiyaw") kiYawG = constrain(valor, 0, 20);
  else if (nombre == "dumaxyaw") duMaxYaw = constrain(valor, 0, 8);
  else if (nombre == "irxkv") irxKv = constrain(valor, 0, 20);     // F4: prealimentacion de tension [V por m/s] (0 = sin)
  else if (nombre == "rampaarr") rampaMs = constrain(valor, 0, 2000);   // arranque suave [ms], 0 = sin rampa ("rampa" es del ensayo T3)
  else if (nombre == "regbal") regBal = (valor > 0.5f) ? 1 : 0;      // F3: grabar al armar
  else if (nombre == "tlmfmt") tlmFmt = constrain((int)valor, 0, 1);
  else if (nombre == "offtilt") {                              // F3: cero del angulo a mano (grados)
    offTilt = constrain(valor, -20, 20) * DEG2RAD;
    btPrintln("offtilt = " + String(offTilt / DEG2RAD, 3) + " deg (no se guarda: 'cerocolgado' lo mide y guarda)");
    return;
  }
  else if (nombre == "prio") {                                 // F3: prioridad de TaskControl
    prioCtrl = constrain((int)valor, 1, 22);
    vTaskPrioritySet(h_TaskControl, prioCtrl);
  }
  else if (nombre == "ts") Ts = constrain((int)valor, 1, 100);
  else if (nombre == "k1") k1 = valor;
  else if (nombre == "k2") k2 = valor;
  else if (nombre == "k3") k3 = valor;
  else if (nombre == "k4") k4 = valor;
  else if (nombre == "vbat") vBat = valor;
  else if (nombre == "dzpos") dzpos = constrain(valor, 0, 1);   // F1: tope 1 V (V0 ~ 0,27 V)
  else if (nombre == "dzneg") dzneg = constrain(valor, 0, 1);
  else if (nombre == "pwmmax") pwmMax = constrain((int)valor, 0, 255);
  else if (nombre == "qang") qang = valor;
  else if (nombre == "qbias") qbias = valor;
  else if (nombre == "rk") rk = constrain(valor, 0.001f, 20.0f);   // F3: hasta 20 (antes 2: no dejaba poner 5)
  else if (nombre == "angarr") angArranque = constrain(valor, 0, 45);
  else if (nombre == "angmax") angMax = constrain(valor, 0, 60);
  else if (nombre == "dirl") dirL = (valor >= 0) ? 1 : -1;
  else if (nombre == "dirr") dirR = (valor >= 0) ? 1 : -1;
  else if (nombre == "invang") invAng = (valor >= 0) ? 1 : -1;
  else if (nombre == "invgiro") invGiro = (valor >= 0) ? 1 : -1;
  else if (nombre == "filtro") filtro = constrain((int)valor, 0, 2);
  else if (nombre == "alphaf") alphaF = constrain(valor, 0.5f, 0.999f);
  else if (nombre == "comp") comp = constrain((int)valor, 0, 1);
  else if (nombre == "streamble") streamble = constrain((int)valor, 0, 1);
  else if (nombre == "tlmdiv") tlmDiv = constrain((int)valor, 1, 40);
  else if (nombre == "trim") trim = constrain(valor, -30, 30);
  else if (nombre == "dbg") dbg = (int)valor;
  else if (nombre == "decay") decayLento = (valor > 0.5f) ? 1 : 0;
  else if (nombre == "config") {
    if ((int)valor != 20 && (int)valor != 40) { btPrintln("Uso: config 20 | config 40"); return; }
    aplicarConfig((int)valor);
    btPrintln("config = " + String(cfgN) + ": N=" + String(N_REDUCTOR, 0) +
              " r_w=" + String(R_WHEEL * 1000.0f, 2) + " mm d_w=" + String(D_WHEELS * 1000.0f, 1) +
              " mm; PI D6: kpw=" + String(piKp, 3) + " kiw=" + String(piKi, 2) +
              "; dirl=dirr=" + String(dirL) + "; D9: k=[" + String(k1, 3) + " " + String(k2, 3) + " " +
              String(k3, 3) + " " + String(k4, 3) + "]");
    return;
  }
  else if (nombre == "kpw") piKp = valor;
  else if (nombre == "kiw") piKi = valor;
  else if (nombre == "pisat") piSat = constrain(valor, 0, 255);
  else if (nombre == "piaw") piAw = (valor > 0.5f) ? 1 : 0;
  else if (nombre == "pimot") piMot = constrain((int)valor, 1, 3);
  else if (nombre == "pidz") piDz = constrain(valor, 0, 1);
  else {
    btPrintln("Comando no reconocido. Escribir 'help'.");
    return;
  }
  btPrintln(nombre + " = " + valorStr);
}

void mostrarAyuda() {
  btPrintln("DEMO: vbat 8.20 | balancear [1-2] | freno");
  btPrintln("perfiles: 1 LQR+PI (cascada) | 2 PD+PI");
  btPrintln("MOVER: irx mm | girar grados | irxv irxa girov gira | yaw 1/0");
  btPrintln("ESTADO: mostrar tilt enc jitter");
  btPrintln("CALIBRAR: calibrar cerocolgado angcolgado calaccel cero offtilt");
  btPrintln("REGISTRO: grabar regfin volcar regborrar regbal tlmfmt streamble tlmdiv");
  btPrintln("ENSAYOS: escalon uL uR ton toff | rampa pico ton toff | seq dt p.. | vseq dt r.. | motor L R ms | decay 0/1");
  btPrintln("CONTROL: modo 0/2/3 est 0/1 config 20/40 ts k1-k4 ko1-ko4 rmax cargard9 fv rampaarr angarr angmax");
  btPrintln("PI Y YAW: kpw kiw pisat piaw pimot pidz | kpyaw kiyaw dumaxyaw kpyaww kiyaww dwmaxyaw irxkv");
  btPrintln("SENSORES: rk qang qbias filtro alphaf comp trim dirl dirr invang invgiro dzpos dzneg pwmmax");
  btPrintln("SISTEMA: guardar borrarflash prio dbg help");
}

void mostrarValores() {
  btPrintln("===== VALORES =====");
  btPrintln("modo=" + String(modo) + " est=" + String(est) + " ts=" + String(Ts) +
            " rampaarr=" + String(rampaMs, 0) + "ms fv=" + String(fvHz, 1) + "Hz prio=" + String(prioCtrl));
  btPrintln("k1=" + String(k1, 3) + " k2=" + String(k2, 3) + " k3=" + String(k3, 3) + " k4=" + String(k4, 3) +
            " vporn=" + String(vPorN, 4));
  btPrintln("ko1=" + String(ko[0], 3) + " ko2=" + String(ko[1], 3) + " ko3=" + String(ko[2], 3) + " ko4=" + String(ko[3], 3) +
            " rmax=" + String(rAccMax, 0));
  btPrintln("yaw: kpyaw=" + String(kpYawG, 3) + " kiyaw=" + String(kiYawG, 3) + " dumaxyaw=" + String(duMaxYaw, 2) +
            " psi=" + String(psiEnc / DEG2RAD, 1) + "deg ref=" + String(psiRefG / DEG2RAD, 1) + "deg du=" + String(duYaw, 3) +
            "V girov=" + String(giroV, 0) + " gira=" + String(giroA, 0) + " irxv=" + String(irxV, 2) + " irxa=" + String(irxA, 2) + " | modo 2: kpyaww=" + String(kpYawWG, 1) + " kiyaww=" + String(kiYawWG, 1) +
            " dwmax=" + String(dWMaxYaw, 1) + " (du en rad/s)");
  btPrintln("offtilt=" + String(offTilt / DEG2RAD, 3) + "deg accoff=" + String(accOffX, 4) + "/" + String(accOffZ, 4) +
            " gbias=" + String(gyroBiasY, 3) + "dps sgn=" + String(sgnCfg, 0) + " regbal=" + String(regBal) +
            " regpend=" + String(regPend ? 1 : 0) + " tlmfmt=" + String(tlmFmt));
  btPrintln("vbat=" + String(vBat, 2) + " dzpos=" + String(dzpos, 2) +
            " dzneg=" + String(dzneg, 2) + " pwmmax=" + String(pwmMax));
  btPrintln("qang=" + String(qang, 4) + " qbias=" + String(qbias, 4) + " rk=" + String(rk, 3));
  btPrintln("comp=" + String(comp) + " streamble=" + String(streamble) + " tlmdiv=" + String(tlmDiv));
  btPrintln("angarr=" + String(angArranque) + " angmax=" + String(angMax));
  btPrintln("dirl=" + String(dirL) + " dirr=" + String(dirR) +
            " invang=" + String(invAng) + " invgiro=" + String(invGiro));
  btPrintln("config=" + String(cfgN) + " N=" + String(N_REDUCTOR, 0) +
            " r_w=" + String(R_WHEEL * 1000.0f, 2) + "mm d_w=" + String(D_WHEELS * 1000.0f, 1) +
            "mm decay=" + String(decayLento));
  btPrintln("kpw=" + String(piKp, 4) + " kiw=" + String(piKi, 4) + " pisat=" + String(piSat, 0) +
            " piaw=" + String(piAw) + " pimot=" + String(piMot) + " pidz=" + String(piDz, 2));
  btPrintln("===================");
}

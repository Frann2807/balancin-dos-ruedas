// ============================================================
// balance_F3.h - Control del balancin de D9 llevado al firmware (F3).
//
// C++ puro (sin Arduino): lo incluyen balancin.ino y la prueba en la PC
// (simulacion/scripts/control/prueba_F3/prueba_balance_F3.cpp), asi la
// prueba corre EXACTAMENTE este codigo contra control_D9_paso.m.
//
// Es la traduccion linea por linea de simulacion/scripts/control/
// control_D9_paso.m (un ciclo de Ts) y observador_paso.m:
//   1) cuentas -> alpha (rueda respecto del cuerpo, + = x adelante) y
//      velocidades por diferencia de cuentas;
//   2) estimacion del estado s = [x, x_d, theta, theta_d]:
//        est = 1: observador de D8 sin acelerometro (encoder + giro),
//                 correccion xa = xp + M (y - C xp);
//        est = 0: como el firmware antes de F3 (Kalman de 2 estados para
//                 theta; posX y velX de los encoders, x = r_w alpha);
//   3) freno si |theta estimado| > angMax (queda frenado);
//   4) ley: modo 0 LQR directo (uF en N, v = uF*vPorN, igual a v = -K s
//      con K en V), modo 2 cascada (r = -Ko s al PI de D6 de cada motor);
//   5) PWM = signo*v/vBat*255, saturado y truncado a entero (setMotor);
//   6) prediccion del observador con la tension REALMENTE aplicada
//      (la del PWM entero; sin la compensacion de zona muerta).
// Convencion: todo en el sentido de alpha. sgn = kappa_bal de variables.m
// (+1 con N = 40, -1 con N = 20): PWM > 0 (argumento de setMotors) da
// cuentas crecientes en las dos configuraciones (T3) y la etapa 1:2
// invierte el sentido de la rueda.
// ============================================================
#pragma once
#include <math.h>
#include <stdint.h>

struct ObsParam {
  float Ad[5][5];
  float Bd[5];
  float C[2][5];
  float M[5][2];
};

struct BalParam {
  const ObsParam* obs;
  float Ts;        // s (el de las matrices: 5 ms)
  float q;         // rad de rueda por cuenta (2 pi / (28 N))
  float r_w;       // m
  float sgn;       // +1 (N = 40) o -1 (N = 20)
  float vBat;      // V que cree el firmware ('vbat')
  int   modo;      // 0 = LQR directo, 2 = cascada, 3 = PD de angulo en cascada (integra la aceleracion)
  int   est;       // 1 = observador, 0 = Kalman del firmware
  float k[4];      // modo 0: N por [m, m/s, rad, rad/s]
  float vPorN;     // modo 0: V por N de uF
  float ko[4];     // modo 2: rad/s de rueda por [m, m/s, rad, rad/s]
  float kp, ki;    // PI de D6: V/(rad/s de rueda), V/rad
  float piSat;     // PWM maximo del PI
  int   aw;        // anti-windup por integracion condicional
  float dzPos, dzNeg;  // V: compensacion de zona muerta (0 = apagada)
  float pwmMax;    // PWM maximo (255)
  float rampa;     // s: arranque suave (0 = sin rampa, como D9)
  float angMax;    // rad: freno
  float aF;        // pasabajos de v en el modo 0: vf = aF vf + (1 - aF) v (0 = apagado; 'fv')
  // F4 (4/12): lazo de yaw en el modo 0 (borrador_yaw.m). PI sobre psi medido con la
  // diferencia de encoders: du = u_R - u_L = Kp e + Ki int(e), e = 0 - psi, y cada
  // motor recibe +-du/2 (la tension media del LQR no cambia). Kp = Ki = 0: apagado,
  // y el modo 0 da exactamente lo mismo que antes. Con valores por defecto para que
  // quien no los cargue (prueba_balance_F3.cpp) lo tenga apagado.
  float kpYaw = 0.0f;   // V por rad de psi
  float kiYaw = 0.0f;   // V por rad s
  float duMax = 2.0f;   // V: |u_R - u_L| maximo (+-1 V por motor)
  float dw = 0.1132f;   // m: distancia entre ruedas (d_w)
  // F4 (5/12): yaw en el modo 2 (cascada). El PI de psi da una consigna DIFERENCIAL de
  // velocidad de rueda: r_R = r + dWo/2, r_L = r - dWo/2 [rad/s de rueda, sentido alpha].
  // Con los PI de velocidad cerrados la planta es casi un integrador, psi_d = (r_w/d_w) dWo:
  // cruce en 5 rad/s -> Kp = 5 d_w/r_w = 34; cero del PI en 1 rad/s -> Ki = 34. Kp = Ki = 0:
  // apagado y el modo 2 da exactamente lo mismo que antes.
  float kpYawW = 0.0f;  // rad/s de rueda por rad de psi
  float kiYawW = 0.0f;  // rad/s de rueda por rad s
  float dWMax = 15.0f;  // rad/s de rueda: |r_R - r_L| maximo
  // F4 (9/12): modo 3, PD puro de angulo en cascada (D9_control.md 17.2). La ley usa ko[]
  // con ko1 = ko2 = 0, ko3 = K_theta, ko4 = K_omega, en rad/s^2 de rueda: a = -(ko . s) fr;
  // la consigna es su integral, racc = sat(racc + Ts a, +-rMax), y r = racc (+ prealimentacion).
  float rMax = 100.0f;  // rad/s de rueda: saturacion (anti-windup) de la consigna del modo 3
};

struct BalEstado {
  float c0;            // cuenta media al armar (alpha = 0)
  long  lastPL, lastPR;
  float t;             // s desde que se armo
  int   freno;
  float posX;          // est = 0: posX como el firmware (x = r_w alpha)
  float IL, IR;        // integradores del PI (cascada), en V
  float xp[5];         // prediccion del observador para este ciclo
  float xa[5];         // estimacion actual (despues de corregir)
  float up;            // tension con la que se predijo
  float vf;            // salida del pasabajos de v (modo 0)
  // F4: referencia de posicion ('irx'): perfil cicloidal de xr0 a xr0 + xrD en xrT s,
  // empezando en t = xrt0. Velocidad y aceleracion nulas al empezar y al terminar.
  float xr0, xrD, xrT, xrt0;
  float xrKv, xrV0;    // prealimentacion de tension (modo 0)
  // F4 (4/12): yaw. Cuentas de cada lado al armar (psi = 0 al armar) e integral del error.
  float c0L, c0R;
  float yI;            // integral de e = psi_r - psi [rad s]
  float racc;          // modo 3: consigna de velocidad de rueda integrada [rad/s] (0 al armar y al frenar)
  // F4 (4/12): referencia de giro ('girar'): perfil cicloidal de yr0 a yr0 + yrD en
  // yrT s desde yrt0, como 'irx'; prealimentacion de du: yrKv psi_r_d + yrV0 tanh(...)
  float yr0, yrD, yrT, yrt0, yrKv, yrV0;
};

struct BalEntrada {
  long  pL, pR;        // cuentas crudas (signo crudo: PWM > 0 -> +)
  float giro;          // rad/s, en el sentido de theta (sin restar sesgo)
  float thK, thdK;     // est = 0: salida del Kalman (thetaP, thetaPDot)
};

struct BalSalida {
  int   pwmL, pwmR;    // argumento de setMotors (entero, saturado)
  float v;             // V pedida (sentido alpha, despues de la rampa, sin saturar ni dz)
  float ua;            // V aplicada (la que ve el observador)
  float s[4];          // estado usado por la ley
  float r;             // cascada: referencia de rueda (rad/s, sentido alpha)
  float fr;            // factor de la rampa
  int   freno;
  float psi;           // F4: yaw desde el armado [rad] (+ = la rueda R avanzo mas que la L)
  float du;            // F4: modo 0: u_R - u_L [V]; modo 2: r_R - r_L [rad/s de rueda] (0 si esta apagado)
};

// F4: yaw [rad] desde las cuentas de referencia, con el signo de la configuracion:
// psi = r_w (alpha_R - alpha_L) / d_w, alpha = sgn q (cuentas - c0) de cada lado
static inline float balPsi(const BalParam& P, const BalEstado& E, long pL, long pR) {
  return P.r_w * P.sgn * P.q * (((float)pR - E.c0R) - ((float)pL - E.c0L)) / P.dw;
}

// alpha [rad] con la cuenta media de referencia c0
static inline float balAlpha(const BalParam& P, const BalEstado& E, long pL, long pR) {
  return P.sgn * (((float)pL + (float)pR) * 0.5f - E.c0) * P.q;
}

// Correccion del observador (sin acelerometro: D = 0)
static inline void balObsCorregir(const BalParam& P, BalEstado& E, float alpha, float giro) {
  const ObsParam& O = *P.obs;
  float y[2] = {alpha, giro};
  float e[2];
  for (int i = 0; i < 2; i++) {
    float cx = 0.0f;
    for (int j = 0; j < 5; j++) cx += O.C[i][j] * E.xp[j];
    e[i] = y[i] - cx;
  }
  for (int i = 0; i < 5; i++) E.xa[i] = E.xp[i] + O.M[i][0] * e[0] + O.M[i][1] * e[1];
}

// Prediccion para el ciclo siguiente con la tension aplicada u [V]
static inline void balObsPredecir(const BalParam& P, BalEstado& E, float u) {
  const ObsParam& O = *P.obs;
  float xn[5];
  for (int i = 0; i < 5; i++) {
    float acc = O.Bd[i] * u;
    for (int j = 0; j < 5; j++) acc += O.Ad[i][j] * E.xa[j];
    xn[i] = acc;
  }
  for (int i = 0; i < 5; i++) E.xp[i] = xn[i];
  E.up = u;
}

// Tension media aplicada (sentido alpha) a partir del PWM entero, como la
// calcula control_D9_paso.m: ua = sgn*(pwmL + pwmR)/2/255*vBat
static inline float balTensionAplicada(const BalParam& P, int pwmL, int pwmR) {
  return P.sgn * (float)(pwmL + pwmR) * 0.5f / 255.0f * P.vBat;
}

// Inicio al armar (control_D9_inicio.m): alpha = 0 en la cuenta actual; la
// prediccion del observador se corre en x para que x = r_w (alpha + theta)
// siga valiendo con el alpha nuevo; tiempo, freno, posX y PI en cero.
static inline void balArmar(const BalParam& P, BalEstado& E, long pL, long pR) {
  float alphaViejo = balAlpha(P, E, pL, pR);
  E.xp[0] -= P.r_w * alphaViejo;
  E.xa[0] -= P.r_w * alphaViejo;
  E.c0 = ((float)pL + (float)pR) * 0.5f;
  E.lastPL = pL; E.lastPR = pR;
  E.t = 0.0f; E.freno = 0; E.posX = 0.0f; E.IL = 0.0f; E.IR = 0.0f;
  E.vf = 0.0f;
  E.c0L = (float)pL; E.c0R = (float)pR; E.yI = 0.0f; E.racc = 0.0f;
  E.yr0 = 0.0f; E.yrD = 0.0f; E.yrT = 1.0f; E.yrt0 = 0.0f; E.yrKv = 0.0f; E.yrV0 = 0.0f;
  E.xr0 = 0.0f; E.xrD = 0.0f; E.xrT = 1.0f; E.xrt0 = 0.0f; E.xrKv = 0.0f; E.xrV0 = 0.0f;
}

// F4: referencia en el instante actual: r = [x_r, v_r, theta_r = a_r/g, thetad_r = j_r/g]
// y la tension de prealimentacion para rodar a v_r (fem + Coulomb del motor), en V
static inline void balRef(const BalEstado& E, float r[4], float& uff) {
  const float G = 9.81f, DOSPI = 6.2831853f;
  float tau = E.t - E.xrt0;
  r[1] = r[2] = r[3] = 0.0f; uff = 0.0f;
  if (E.xrD == 0.0f || tau <= 0.0f) { r[0] = E.xr0; return; }
  if (tau >= E.xrT) { r[0] = E.xr0 + E.xrD; return; }
  const float w = DOSPI / E.xrT, k = E.xrD / E.xrT;
  r[0] = E.xr0 + E.xrD * (tau / E.xrT - sinf(w * tau) / DOSPI);
  r[1] = k * (1.0f - cosf(w * tau));
  r[2] = k * w * sinf(w * tau) / G;
  r[3] = k * w * w * cosf(w * tau) / G;
  uff = E.xrKv * r[1] + E.xrV0 * tanhf(r[1] / 0.01f);
}

// F4 (6/12): duracion de un movimiento cicloidal de |D| con limite de velocidad y de
// aceleracion. El perfil cicloidal tiene v_pico = 2 |D| / T y a_pico = 2 pi |D| / T^2, asi
// que con T = 2 |D| / v_max siempre llega a v_max y a_pico = pi v_max^2 / (2 |D|) crece
// al acortar D (con 0,5 m/s y 10 mm: 39 m/s^2). Se toma el T mas largo de los dos limites:
//   T = max( 2 |D| / v_max , sqrt( 2 pi |D| / a_max ) )
// Sirve igual para el giro (D en rad, v_max en rad/s, a_max en rad/s^2). Cruce de
// limites: |D| = pi v_max^2 / (2 a_max); por encima manda la velocidad, por debajo la aceleracion.
static inline float balDuracion(float D, float vmax, float amax) {
  const float DOSPI = 6.2831853f;
  float aD = (D < 0.0f) ? -D : D;
  float vm = (vmax > 1e-4f) ? vmax : 1e-4f, am = (amax > 1e-4f) ? amax : 1e-4f;
  float Tv = 2.0f * aD / vm, Ta = sqrtf(DOSPI * aD / am);
  return (Tv > Ta) ? Tv : Ta;
}

// F4: empieza un avance de D [m] en T [s] desde el final del avance anterior
// (pedir el siguiente cuando el anterior termino: si no, la referencia salta).
// kv [V por m/s] = k_e N / r_w; v0 [V] = Coulomb del motor (D1, ~0,25 V)
static inline void balIrx(BalEstado& E, float D, float T, float kv, float v0) {
  E.xr0 = E.xr0 + E.xrD;
  E.xrD = D; E.xrT = (T > 0.5f) ? T : 0.5f; E.xrt0 = E.t;
  E.xrKv = kv; E.xrV0 = v0;
}

// F4 (4/12): referencia de yaw en el instante actual: psi_r [rad], psi_r_d [rad/s]
// y la prealimentacion de du [V] para girar a psi_r_d (fem de los dos motores y
// Coulomb de cada lado, suavizado con tanh como en 'irx')
static inline void balYawRef(const BalEstado& E, float& pr, float& prd, float& duff) {
  const float DOSPI = 6.2831853f;
  float tau = E.t - E.yrt0;
  prd = 0.0f; duff = 0.0f;
  if (E.yrD == 0.0f || tau <= 0.0f) { pr = E.yr0; return; }
  if (tau >= E.yrT) { pr = E.yr0 + E.yrD; return; }
  const float w = DOSPI / E.yrT, k = E.yrD / E.yrT;
  pr = E.yr0 + E.yrD * (tau / E.yrT - sinf(w * tau) / DOSPI);
  prd = k * (1.0f - cosf(w * tau));
  duff = E.yrKv * prd + E.yrV0 * tanhf(prd / 0.05f);
}

// F4 (4/12): empieza un giro de D [rad] en T [s] desde el final del anterior (relativo
// y acumulable). kv [V por rad/s] = k_e N d_w / r_w; v0 [V] = Coulomb de los dos lados.
static inline bool balGiroEnCurso(const BalEstado& E) {
  return E.yrD != 0.0f && (E.t - E.yrt0) < E.yrT;
}
static inline void balGirar(BalEstado& E, float D, float T, float kv, float v0) {
  E.yr0 = E.yr0 + E.yrD;
  E.yrD = D; E.yrT = (T > 0.5f) ? T : 0.5f; E.yrt0 = E.t;
  E.yrKv = kv; E.yrV0 = v0;
}

static inline float balSat(float x, float m) { return x > m ? m : (x < -m ? -m : x); }
static inline float balSign(float x) { return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f); }

// PI de velocidad de D6/F2 (pi_motor de control_D9_paso.m). e en rad/s de
// rueda con el signo crudo de las cuentas. Devuelve el PWM entero; vo = V
// pedida saturada a +-vBat (sin la compensacion de zona muerta).
static inline int balPI(const BalParam& P, float e, float& I, float& vo) {
  float v = P.kp * e + I;
  vo = balSat(v, P.vBat);
  float dz = (v > 0.0f) ? P.dzPos : P.dzNeg;
  if (fabsf(v) > 0.01f) v = v + balSign(v) * dz;
  float u = v / P.vBat * 255.0f;
  if (!(P.aw && fabsf(u) > P.piSat && balSign(e) == balSign(u))) I = I + P.ki * P.Ts * e;
  u = balSat(u, P.piSat);
  return (int)u;   // trunca hacia cero (fix)
}

// Un ciclo con el control armado (control_D9_paso.m, modos 1 y 2 de la simulacion)
static inline void balPaso(const BalParam& P, BalEstado& E, const BalEntrada& in, BalSalida& out) {
  E.t += P.Ts;
  // --- Encoders ---
  long dL = in.pL - E.lastPL, dR = in.pR - E.lastPR;
  E.lastPL = in.pL; E.lastPR = in.pR;
  float alpha = balAlpha(P, E, in.pL, in.pR);
  float dalpha = P.sgn * (float)(dL + dR) * 0.5f * P.q / P.Ts;
  float wL = (float)dL * P.q / P.Ts, wR = (float)dR * P.q / P.Ts;   // signo crudo (PI)
  // --- Estimacion ---
  float s[4];
  balObsCorregir(P, E, alpha, in.giro);      // corre siempre (se registra)
  if (P.est == 0) {
    float velX = P.r_w * dalpha;             // firmware: velX = omega_rueda*R_WHEEL
    E.posX += velX * P.Ts;
    s[0] = E.posX; s[1] = velX; s[2] = in.thK; s[3] = in.thdK;
  } else {
    for (int i = 0; i < 4; i++) s[i] = E.xa[i];
  }
  // --- Freno ---
  if (fabsf(s[2]) > P.angMax) E.freno = 1;
  float fr = 1.0f;
  if (P.rampa > 0.0f) { fr = E.t / P.rampa; if (fr > 1.0f) fr = 1.0f; }
  // F4: la ley ve el error respecto de la referencia (sin 'irx': r = 0, igual que antes)
  float ref[4], uff;
  balRef(E, ref, uff);
  for (int i = 0; i < 4; i++) s[i] -= ref[i];
  float v = 0.0f, vo = 0.0f, r = 0.0f, du = 0.0f;
  float psi = balPsi(P, E, in.pL, in.pR);
  int uL = 0, uR = 0;
  if (E.freno) {
    uL = 0; uR = 0;                          // decaimiento lento: PWM 0 = freno
    E.racc = 0.0f;                           // modo 3: integrador en cero al frenar
  } else if (P.modo == 0) {
    // LQR directo en la forma del firmware: uF [N] -> v por motor = uF*vPorN [V]
    float uF = -(P.k[0] * s[0] + P.k[1] * s[1] + P.k[2] * s[2] + P.k[3] * s[3]);
    uF *= fr;
    v = uF * P.vPorN + uff;                  // F4: + prealimentacion de la referencia ('irx')
    // Pasabajos de primer orden sobre v (F4: baja la vibracion de 20-23 Hz;
    // D9_control.md, 15.14). aF = 0: apagado, igual que control_D9_paso.m.
    E.vf = P.aF * E.vf + (1.0f - P.aF) * v;
    v = E.vf;
    vo = balSat(v, P.vBat);
    if (P.kpYaw == 0.0f && P.kiYaw == 0.0f) {
      // sin yaw: exactamente lo de antes (los dos motores con la misma v)
      float vd = v;
      float dz = (vd > 0.0f) ? P.dzPos : P.dzNeg;
      if (fabsf(vd) > 0.01f) vd = vd + balSign(vd) * dz;
      float u = P.sgn * vd / P.vBat * 255.0f;
      u = balSat(u, P.pwmMax);
      uL = (int)u; uR = uL;
    } else {
      // F4: yaw. e = 0 - psi; du = Kp e + Ki int(e), saturado a +-duMax, con
      // anti-windup por integracion condicional (no integra si esta saturado y
      // e empuja hacia la saturacion). R recibe v + du/2 y L, v - du/2: du > 0
      // hace avanzar mas a R, que hace crecer psi; por eso e = -psi da
      // realimentacion negativa, sea cual sea el lado fisico de cada rueda.
      float psr, psrd, duff;
      balYawRef(E, psr, psrd, duff);           // F4: 'girar' (sin giro: psr = 0, duff = 0)
      float e = psr - psi;
      float duc = P.kpYaw * e + P.kiYaw * E.yI + duff;
      du = balSat(duc, P.duMax);
      if (!(fabsf(duc) > P.duMax && e * duc > 0.0f)) E.yI += e * P.Ts;
      float vm[2] = {v - 0.5f * du, v + 0.5f * du};   // L, R (sentido alpha)
      int um[2];
      for (int m = 0; m < 2; m++) {
        float vd = vm[m];
        float dz = (vd > 0.0f) ? P.dzPos : P.dzNeg;
        if (fabsf(vd) > 0.01f) vd = vd + balSign(vd) * dz;
        float u = P.sgn * vd / P.vBat * 255.0f;
        um[m] = (int)balSat(u, P.pwmMax);
      }
      uL = um[0]; uR = um[1];
    }
    E.IL = 0.0f; E.IR = 0.0f;
  } else {
    // Cascada: r [rad/s de rueda, sentido alpha] al PI de cada motor
    r = -(P.ko[0] * s[0] + P.ko[1] * s[1] + P.ko[2] * s[2] + P.ko[3] * s[3]) * fr;
    // F4 (9/12): modo 3, la ley da la aceleracion de rueda y la consigna de velocidad es su
    // integral con saturacion (anti-windup): r_k = sat(r_{k-1} + Ts a_k, +-rMax)
    if (P.modo == 3) { E.racc = balSat(E.racc + P.Ts * r, P.rMax); r = E.racc; }
    // F4 (5/12): prealimentacion de la referencia de posicion ('irx') en velocidad:
    // rodar a v_r con theta_r variando pide alpha_d = v_r/r_w - theta_r_d
    // (x = r_w (alpha + theta)). Sin 'irx': ref = 0 y r queda igual que antes.
    r += ref[1] / P.r_w - ref[3];
    float rL = r, rR = r;
    if (P.kpYawW != 0.0f || P.kiYawW != 0.0f) {
      // F4 (5/12): yaw en velocidad. e = psi_r - psi; dWo = Kp e + Ki int(e) + ff,
      // ff = d_w psi_r_d / r_w ('girar'); saturado a +-dWMax con anti-windup por
      // integracion condicional. R recibe r + dWo/2 y L, r - dWo/2: dWo > 0 hace
      // crecer psi (mismo razonamiento de signos que en el modo 0).
      float psr, psrd, duffV;
      balYawRef(E, psr, psrd, duffV);         // duffV (tension) no se usa en el modo 2
      float e = psr - psi;
      float dwff = P.dw * psrd / P.r_w;
      float dwc = P.kpYawW * e + P.kiYawW * E.yI + dwff;
      du = balSat(dwc, P.dWMax);              // en el modo 2, du es dWo [rad/s de rueda]
      if (!(fabsf(dwc) > P.dWMax && e * dwc > 0.0f)) E.yI += e * P.Ts;
      rL = r - 0.5f * du; rR = r + 0.5f * du;
    }
    float voL, voR;
    uL = balPI(P, P.sgn * rL - wL, E.IL, voL);  // el PI trabaja con el signo crudo de las cuentas
    uR = balPI(P, P.sgn * rR - wR, E.IR, voR);
    vo = P.sgn * (voL + voR) * 0.5f;
    v = vo;
  }
  if (E.freno) vo = 0.0f;
  float ua = balTensionAplicada(P, uL, uR);
  if (P.dzPos > 0.0f || P.dzNeg > 0.0f) ua = vo;
  balObsPredecir(P, E, ua);
  out.pwmL = uL; out.pwmR = uR;
  out.v = v; out.ua = ua; out.r = r; out.fr = fr; out.freno = E.freno;
  out.psi = psi; out.du = du;
  for (int i = 0; i < 4; i++) out.s[i] = s[i];
  for (int i = 0; i < 4; i++) out.s[i] += ref[i];   // F4: se registra el estado, no el error
}

// Un ciclo SIN el control armado: el observador corre igual (correccion y
// prediccion con la tension aplicada). Si 'anclar', despues de corregir se
// lo ata al Kalman (que tiene el acelerometro): theta, theta_d y el sesgo
// del Kalman, x = r_w (alpha + theta) y x_d = r_w (alpha_d + theta_d). Sin
// acelerometro, con el robot quieto en la mano el observador no ve la
// inclinacion (D9, seccion 9.2); asi arranca "convergido" como en la
// simulacion (control_D9_inicio.m).
static inline void balLibre(const BalParam& P, BalEstado& E, long pL, long pR, float giro,
                            int pwmL, int pwmR, bool anclar, float thK, float thdK, float bK) {
  long dL = pL - E.lastPL, dR = pR - E.lastPR;
  E.lastPL = pL; E.lastPR = pR;
  float alpha = balAlpha(P, E, pL, pR);
  float dalpha = P.sgn * (float)(dL + dR) * 0.5f * P.q / P.Ts;
  balObsCorregir(P, E, alpha, giro);
  if (anclar) {
    E.xa[0] = P.r_w * (alpha + thK);
    E.xa[1] = P.r_w * (dalpha + thdK);
    E.xa[2] = thK;
    E.xa[3] = thdK;
    E.xa[4] = bK;
  }
  balObsPredecir(P, E, balTensionAplicada(P, pwmL, pwmR));
}

// Compilar desde la raiz: g++ -std=c++17 -O2 -Wall -I firmware/balancin firmware/pruebas_pc/prueba_yaw_modo2.cpp -o prueba_yaw_modo2.exe
// F4 (5/12): prueba de la logica del yaw y de 'irx' en el modo 2 (cascada) de balance_F3.h.
// Se anula el lazo de balance (ko = 0, la consigna media r solo tiene la prealimentacion)
// para aislar el reparto diferencial. Cada rueda es un motor de primer orden con Coulomb,
// a la rueda (N = 20, D1-D2 aproximados): w_d = (K (u - V0 sign) - w) / Tm, con
// K = 273/20 rad/s/V, Tm = 40 ms, V0 = 0,27 V (L: 0,37 V, asimetria que hace derivar).
// El yaw es cinematico: psi = r_w (alpha_R - alpha_L) / d_w (no hay inercia de giro ni
// deslizamiento). Es una prueba de la logica y del signo, no una validacion.
#include <cstdio>
#include <cstring>
#include <cmath>
#include <initializer_list>
#include "balance_F3_param.h"
static const double PI_D = 3.14159265358979323846;

struct Motor { double w = 0; double V0; };
// un paso de 1 ms; u en V (signo crudo: + = cuentas crecientes); devuelve w [rad/s de rueda]
static void motorPaso(Motor& m, double u) {
  const double K = 273.0 / 20.0, Tm = 0.040;
  double ue;
  if (fabs(m.w) < 1e-3 && fabs(u) <= m.V0) { m.w = 0; return; }   // adherido
  ue = u - m.V0 * ((fabs(m.w) >= 1e-3) ? (m.w > 0 ? 1 : -1) : (u > 0 ? 1 : -1));
  m.w += (K * ue - m.w) / Tm * 0.001;
}

struct Res { double psiFin, sobrep, maxdW, errV; };

// giroDeg: 'girar' a t = 1 s; empujeDeg: giro a mano de psi a t = 1 s; irxM: avance a t = 1 s
Res correr(float kpw, float kiw, double signo, double giroDeg, double empujeDeg, double irxM, double dur) {
  BalParam P; P.obs = &OBS_N20; P.Ts = 0.005f; P.q = Q_N20_F3; P.r_w = RW_N20_F3; P.sgn = SGN_N20_F3;
  P.vBat = 8.2f; P.modo = 2; P.est = 1;
  for (int i = 0; i < 4; i++) { P.k[i] = 0; P.ko[i] = 0; }
  P.vPorN = VPORN_N20; P.kp = PI_KP_N20_F3; P.ki = PI_KI_N20_F3; P.piSat = 255; P.aw = 1;
  P.dzPos = P.dzNeg = 0; P.pwmMax = 255; P.rampa = 0; P.angMax = 1.0f; P.aF = 0;
  P.kpYawW = kpw; P.kiYawW = kiw; P.dWMax = 15.0f; P.dw = 0.1132f;
  BalEstado E; memset(&E, 0, sizeof(E));
  long c = 10000;
  E.c0 = (float)c; E.lastPL = c; E.lastPR = c;
  balArmar(P, E, c, c);
  Motor mL, mR; mL.V0 = 0.37; mR.V0 = 0.27;
  double cntL = c, cntR = c;                       // cuentas (continuas; se redondean al medir)
  const double rw = RW_N20_F3, dw = 0.1132, q = Q_N20_F3, sgn = SGN_N20_F3;
  const double D = giroDeg * PI_D / 180, T = (giroDeg != 0) ? 2 * fabs(D) / (45 * PI_D / 180) : 0;
  Res r = {0, 0, 0, 0};
  double ext = 0, psi = 0;
  for (int k = 0; k < (int)(dur / 0.005); k++) {
    double t = k * 0.005;
    if (k == 200) {
      if (giroDeg != 0) balGirar(E, (float)D, (float)T, 0.0f, 0.0f);
      if (irxM != 0) balIrx(E, (float)irxM, (float)(2 * fabs(irxM) / 0.15), 0.0f, 0.0f);
      if (empujeDeg != 0) {                        // giro a mano: R adelante y L atras
        double dA = empujeDeg * PI_D / 180 * dw / (2 * rw);
        cntR += sgn * dA / q; cntL -= sgn * dA / q;
      }
    }
    BalEntrada in; in.pL = lround(cntL); in.pR = lround(cntR); in.giro = 0; in.thK = 0; in.thdK = 0;
    BalSalida o;
    balPaso(P, E, in, o);
    double uL = signo * o.pwmL / 255.0 * P.vBat, uR = o.pwmR / 255.0 * P.vBat;   // signo: L al reves a proposito
    for (int m = 0; m < 5; m++) {
      motorPaso(mL, uL); motorPaso(mR, uR);
      cntL += mL.w * 0.001 / q; cntR += mR.w * 0.001 / q;
    }
    psi = rw * sgn * q * ((cntR - c) - (cntL - c)) / dw;
    r.maxdW = fmax(r.maxdW, fabs((double)o.du));
    if (giroDeg != 0) ext = (D > 0) ? fmax(ext, psi) : fmin(ext, psi);
    if (empujeDeg != 0 && t > 1.0) ext = fmin(ext, psi);       // cuanto se pasa para el otro lado
    if (irxM != 0 && t > 1.5 && t < 1.0 + 2 * fabs(irxM) / 0.15 - 0.5) {
      // velocidad media de avance (sin theta: el balance esta anulado) contra la referencia
      double vmed = rw * sgn * (mL.w + mR.w) / 2;
      double tau = t - 1.0, Tx = 2 * fabs(irxM) / 0.15, vref = irxM / Tx * (1 - cos(2 * PI_D * tau / Tx));
      r.errV = fmax(r.errV, fabs(vmed - vref));
    }
    if (fabs(psi) > 4) break;
  }
  r.psiFin = psi;
  r.sobrep = (giroDeg != 0) ? (fabs(ext) - fabs(D)) * 180 / PI_D : -ext * 180 / PI_D;
  return r;
}

int main() {
  bool ok = true;
  const float KP = 34.0f, KI = 34.0f;
  printf("Yaw en el modo 2 (balance_F3.h, PI de velocidad de D6 por motor), N = 20; L con 0,1 V mas de Coulomb:\n");
  // mantener el rumbo mientras avanza 300 mm con 'irx' (la asimetria de friccion lo hace derivar)
  Res a = correr(0, 0, 1, 0, 0, 0.3, 8);
  Res b = correr(KP, KI, 1, 0, 0, 0.3, 8);
  Res c = correr(-KP, -KI, 1, 0, 0, 0.3, 8);
  printf("  avance de 300 mm sin yaw:            psi final %7.2f grados\n", a.psiFin * 180 / PI_D);
  printf("  avance de 300 mm con yaw:            psi final %7.2f grados, |dW| max %.2f rad/s\n", b.psiFin * 180 / PI_D, b.maxdW);
  printf("  avance con el yaw al reves (prueba): psi final %7.2f grados\n", c.psiFin * 180 / PI_D);
  // En la cascada el PI de velocidad de cada motor ya rechaza la asimetria de friccion:
  // sin yaw casi no deriva. El yaw corrige el angulo acumulado (giro a mano, deslizamiento,
  // transitorios), que los PI de velocidad no ven. Con el signo al reves tiene que irse.
  ok = ok && fabs(b.psiFin * 180 / PI_D) < 1.5 && fabs(c.psiFin * 180 / PI_D) > 20;
  Res e = correr(KP, KI, 1, 0, 22, 0, 8);
  printf("  giro a mano de 22 grados:  psi final %5.2f grados, se pasa al otro lado %5.2f grados, |dW| max %.2f rad/s\n",
         e.psiFin * 180 / PI_D, e.sobrep, e.maxdW);
  ok = ok && fabs(b.psiFin * 180 / PI_D) < 1.5 && fabs(e.psiFin * 180 / PI_D) < 1.5 && e.sobrep < 5;
  printf("Girar (45 grad/s pico, prealimentacion d_w psi_r_d / r_w):\n");
  for (double g : {90.0, -90.0}) {
    Res r = correr(KP, KI, 1, g, 0, 0, 9);
    printf("  girar %+4.0f: sobrepaso %5.2f grados, error final %5.2f grados, |dW| max %.2f rad/s\n",
           g, r.sobrep, (fabs(r.psiFin) - fabs(g * PI_D / 180)) * 180 / PI_D, r.maxdW);
    ok = ok && r.sobrep < 5 && fabs((fabs(r.psiFin) - fabs(g * PI_D / 180)) * 180 / PI_D) < 2;
  }
  printf("irx en el modo 2 (prealimentacion r = v_r / r_w - theta_r_d), avance de 300 mm a 0,15 m/s pico:\n");
  Res x = correr(KP, KI, 1, 0, 0, 0.3, 6);
  printf("  |v media - v_ref| max (lejos de los extremos) = %.3f m/s (v pico 0,15); psi final %.2f grados\n",
         x.errV, x.psiFin * 180 / PI_D);
  ok = ok && x.errV < 0.03 && fabs(x.psiFin * 180 / PI_D) < 1.5;
  printf("%s\n", ok ? "RESULTADO: OK" : "RESULTADO: FALLA");
  return !ok;
}

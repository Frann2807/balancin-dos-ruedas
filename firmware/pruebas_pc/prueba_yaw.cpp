// Compilar desde la raiz: g++ -std=c++17 -O2 -Wall -I firmware/balancin firmware/pruebas_pc/prueba_yaw.cpp -o prueba_yaw.exe
// (F4, 4/12; J_z supuesto como en borrador_yaw.m; es una prueba de la logica y del signo, no una validacion)
// Prueba del lazo de yaw de balance_F3.h (balPaso, modo 0) en lazo cerrado contra el
// modelo lineal de giro de borrador_yaw.m: Jz psi_dd = a_u (u_R - u_L) - c psi_d + Md,
// con friccion de Coulomb opcional (equivalente a 'coul' V de du, con adherencia).
// El balance se anula (k = 0) para aislar el yaw: v = 0 y solo queda +-du/2.
#include <cstdio>
#include <cstring>
#include <cmath>
#include "balance_F3_param.h"
static const double PI_D = 3.14159265358979323846;

struct Res { double psiFin, maxpsiT2, maxdu, sobrepaso, tIn; };

// kp, ki: ganancias; signoPlanta: -1 invierte el signo a proposito; Md: deriva sin control
// (rad/s equivalentes); coul: Coulomb [V de du]; giro: grados pedidos con balGirar a t = 1 s;
// vpico: grados/s; kv, v0: prealimentacion del giro; dur: s
Res correr(float kp, float ki, double signoPlanta, double deriva, double coul,
           double giro, double vpico, float kv, float v0, double dur) {
  BalParam P; P.obs = &OBS_N20; P.Ts = 0.005f; P.q = Q_N20_F3; P.r_w = RW_N20_F3; P.sgn = SGN_N20_F3;
  P.vBat = 8.2f; P.modo = 0; P.est = 1;
  for (int i = 0; i < 4; i++) { P.k[i] = 0; P.ko[i] = 0; }
  P.vPorN = VPORN_N20; P.kp = 0; P.ki = 0; P.piSat = 255; P.aw = 1; P.dzPos = P.dzNeg = 0; P.pwmMax = 255;
  P.rampa = 0; P.angMax = 1.0f; P.aF = 0;
  P.kpYaw = kp; P.kiYaw = ki; P.duMax = 2.0f; P.dw = 0.1132f;
  BalEstado E; memset(&E, 0, sizeof(E));
  long c = 10000;
  E.c0 = (float)c; E.lastPL = c; E.lastPR = c;   // como TaskControl al encender
  balArmar(P, E, c, c);
  const double N = 20, kt = 2.88e-3, ke = 3.607e-3, Ra = 10.5, rw = 0.01651, dw = 0.1132, Jz = 1.5e-4;
  const double au = N * kt * dw / (2 * Ra * rw), cy = N * N * kt * ke * dw * dw / (2 * Ra * rw * rw);
  const double Md = cy * deriva;
  const double D = giro * PI_D / 180, T = (giro != 0) ? 2 * fabs(D) / (vpico * PI_D / 180) : 0;
  Res r = {0, 0, 0, 0, -1};
  double psi = 0, w = 0, ext = 0;
  const int n = (int)(dur / 0.005);
  for (int k = 0; k < n; k++) {
    double t = k * 0.005;
    if (giro != 0 && k == 200) balGirar(E, (float)D, (float)T, kv, v0);
    double dA = psi * dw / (2 * rw);
    BalEntrada in;
    in.pL = c + lround(P.sgn * (-dA) / P.q);
    in.pR = c + lround(P.sgn * dA / P.q);
    in.giro = 0; in.thK = 0; in.thdK = 0;
    BalSalida o;
    balPaso(P, E, in, o);
    double vL = P.sgn * o.pwmL / 255.0 * P.vBat, vR = P.sgn * o.pwmR / 255.0 * P.vBat;
    double du = signoPlanta * (vR - vL);
    for (int m = 0; m < 5; m++) {
      double tq = au * du - cy * w + Md, tf = au * coul;
      if (coul > 0 && fabs(w) < 1e-3 && fabs(tq) <= tf) { w = 0; continue; }   // adherido
      double fr = 0;
      if (coul > 0) fr = (fabs(w) >= 1e-3) ? tf * (w > 0 ? 1 : -1) : tf * (tq > 0 ? 1 : -1);
      w += (tq - fr) / Jz * 0.001;
      psi += w * 0.001;
    }
    if (t > 2) r.maxpsiT2 = fmax(r.maxpsiT2, fabs(psi));
    r.maxdu = fmax(r.maxdu, fabs((double)o.du));
    if (giro != 0) {
      ext = (D > 0) ? fmax(ext, psi) : fmin(ext, psi);
      bool dentro = fabs(psi - D) < 3 * PI_D / 180;
      if (t > 1.0 + T) { if (dentro && r.tIn < 0) r.tIn = t - 1.0; if (!dentro) r.tIn = -1; }
    }
    if (fabs(psi) > 3.0 + fabs(D)) break;
  }
  r.psiFin = psi;
  r.sobrepaso = (giro != 0) ? (fabs(ext) - fabs(D)) * 180 / PI_D : 0;
  return r;
}

int main() {
  bool ok = true;
  const double der = 30 * PI_D / 180 / 20;       // deriva 30 grados en 20 s sin control
  printf("Lazo de yaw (balance_F3.h) contra el modelo de borrador_yaw.m, N = 20, 20 s:\n");
  Res a = correr(0, 0, 1, der, 0, 0, 45, 0, 0, 20);
  Res b = correr(0.84f, 1.0f, 1, der, 0, 0, 45, 0, 0, 20);
  Res c = correr(0.84f, 1.0f, -1, der, 0, 0, 45, 0, 0, 20);
  printf("  sin lazo:            psi final %7.2f grados\n", a.psiFin * 180 / PI_D);
  printf("  con lazo:            psi final %7.2f grados, |psi| max (t > 2 s) %.2f grados, |du| max %.2f V\n",
         b.psiFin * 180 / PI_D, b.maxpsiT2 * 180 / PI_D, b.maxdu);
  printf("  signo al reves:      psi final %7.2f grados\n", c.psiFin * 180 / PI_D);
  ok = ok && fabs(a.psiFin * 180 / PI_D) > 20 && fabs(b.psiFin * 180 / PI_D) < 2 && fabs(c.psiFin * 180 / PI_D) > 20;

  const float kvF = 4.37f * 0.1132f;              // irxkv * d_w (k_e N d_w / r_w)
  printf("Giro ('girar'), 45 grad/s pico, prealimentacion del firmware (kv %.3f V/(rad/s), v0 0,5 V):\n", kvF);
  struct { double g, coul; float kv, v0; const char* nom; bool cuenta; } C[] = {
    { 90, 0.0, kvF, 0.5f, "+90, planta del borrador        ", true},
    { 90, 0.5, kvF, 0.5f, "+90, Coulomb 0,25 V por lado    ", true},
    {-90, 0.5, kvF, 0.5f, "-90, Coulomb 0,25 V por lado    ", true},
    { 90, 0.0, 0.0f, 0.0f, "+90, borrador, SIN prealimentar ", false},
    { 90, 0.5, 0.0f, 0.0f, "+90, Coulomb, SIN prealimentar  ", false}};
  for (auto& k : C) {
    Res r = correr(0.84f, 1.0f, 1, 0, k.coul, k.g, 45, k.kv, k.v0, 12);
    printf("  %s: sobrepaso %5.2f grados, error final %5.2f grados, |du| max %.2f V\n",
           k.nom, r.sobrepaso, (fabs(r.psiFin) - fabs(k.g * PI_D / 180)) * 180 / PI_D,
           r.maxdu);
    if (r.tIn >= 0) printf("      (%.2f s despues de empezar; el giro dura %.1f s)\n", r.tIn, 2 * fabs(k.g) / 45);
    if (k.cuenta) ok = ok && r.sobrepaso < 10 && fabs((fabs(r.psiFin) - fabs(k.g * PI_D / 180)) * 180 / PI_D) < 3;
  }
  printf("%s\n", ok ? "RESULTADO: OK" : "RESULTADO: FALLA");
  return !ok;
}

// Compilar desde la raiz: g++ -std=c++17 -O2 -Wall -I firmware/balancin firmware/pruebas_pc/prueba_duracion.cpp -o prueba_duracion.exe
// F4 (6/12): duracion de 'irx' y 'girar' con limite de velocidad y de aceleracion.
//   T = max( 2 |D| / v_max , sqrt( 2 pi |D| / a_max ) )     (balDuracion, balance_F3.h)
// El perfil es cicloidal: v_pico = 2 |D| / T y a_pico = 2 pi |D| / T^2. Se mide con el codigo
// real del firmware (balIrx + balRef, balGirar + balYawRef): se muestrea el perfil cada 1 ms
// y se busca el pico de velocidad y de aceleracion (por diferencias de la velocidad), y se
// compara con la formula. 'piso' = T minimo de balIrx/balGirar (0,5 s).
#include <cstdio>
#include <cstring>
#include <cmath>
#include <initializer_list>
#include "balance_F3_param.h"
static const double PI_D = 3.14159265358979323846;

struct Medida { double T, vpico, apico, Dfin; };

static Medida medirIrx(double D, double vmax, double amax) {
  BalEstado E; memset(&E, 0, sizeof(E));
  float T = balDuracion((float)D, (float)vmax, (float)amax);
  balIrx(E, (float)D, T, 4.37f, 0.25f);
  E.t = 0;
  Medida m = {E.xrT, 0, 0, 0};
  double vprev = 0;
  for (int k = 0; k <= (int)((E.xrT + 0.2) * 1000); k++) {
    E.t = k * 0.001f;
    float r[4], uff;
    balRef(E, r, uff);
    double v = r[1];
    if (fabs(v) > m.vpico) m.vpico = fabs(v);
    if (k > 0 && fabs(v - vprev) / 0.001 > m.apico) m.apico = fabs(v - vprev) / 0.001;
    vprev = v; m.Dfin = r[0];
  }
  return m;
}

static Medida medirGiro(double Dgrad, double vmaxg, double amaxg) {
  const double D = Dgrad * PI_D / 180;
  BalEstado E; memset(&E, 0, sizeof(E));
  float T = balDuracion((float)D, (float)(vmaxg * PI_D / 180), (float)(amaxg * PI_D / 180));
  balGirar(E, (float)D, T, 0.5f, 0.5f);
  Medida m = {E.yrT, 0, 0, 0};
  double vprev = 0;
  for (int k = 0; k <= (int)((E.yrT + 0.2) * 1000); k++) {
    E.t = k * 0.001f;
    float pr, prd, ff;
    balYawRef(E, pr, prd, ff);
    double v = prd * 180 / PI_D;
    if (fabs(v) > m.vpico) m.vpico = fabs(v);
    if (k > 0 && fabs(v - vprev) / 0.001 > m.apico) m.apico = fabs(v - vprev) / 0.001;
    vprev = v; m.Dfin = pr * 180 / PI_D;
  }
  return m;
}

int main() {
  bool ok = true;
  const double V = 0.5, A = 1.2, VG = 120, AG = 300, PISO = 0.5;
  printf("irx: v_max %.2f m/s, a_max %.2f m/s2 (cruce de limites en %.0f mm)\n", V, A, 1000 * PI_D * V * V / (2 * A));
  printf("  D [mm] | Tv [s] | Ta [s] | T formula | T aplicado (piso %.1f s) | v pico [m/s] | a pico [m/s2] | limite | a pico con el T viejo (2D/v)\n", PISO);
  for (double Dmm : {10.0, 50.0, 300.0}) {
    double D = Dmm / 1000, Tv = 2 * D / V, Ta = sqrt(2 * PI_D * D / A), Tf = fmax(Tv, Ta), Tap = fmax(Tf, PISO);
    Medida m = medirIrx(D, V, A);
    double aEsp = 2 * PI_D * D / (Tap * Tap), vEsp = 2 * D / Tap, aViejo = PI_D * V * V / (2 * D);
    printf("  %6.0f | %6.3f | %6.3f | %9.3f | %24.3f | %12.3f | %13.3f | %-6s | %.1f\n", Dmm, Tv, Ta, Tf, m.T, m.vpico, m.apico,
           Ta > Tv ? "a" : "v", aViejo);
    ok = ok && fabs(m.T - Tap) < 1e-3 && fabs(m.vpico - vEsp) < 0.01 * vEsp + 1e-4 && fabs(m.apico - aEsp) < 0.02 * aEsp + 1e-3
         && m.apico <= A * 1.02 && m.vpico <= V * 1.001 && fabs(m.Dfin - D) < 1e-5;
  }
  printf("girar: v_max %.0f grad/s, a_max %.0f grad/s2 (cruce de limites en %.1f grados)\n", VG, AG, PI_D * VG * VG / (2 * AG));
  printf("  D [grados] | Tv [s] | Ta [s] | T formula | T aplicado | v pico [grad/s] | a pico [grad/s2] | limite\n");
  for (double Dg : {30.0, 90.0}) {
    double Tv = 2 * Dg / VG, Ta = sqrt(2 * PI_D * Dg / AG), Tf = fmax(Tv, Ta), Tap = fmax(Tf, PISO);
    Medida m = medirGiro(Dg, VG, AG);
    double aEsp = 2 * PI_D * Dg / (Tap * Tap), vEsp = 2 * Dg / Tap;
    printf("  %10.0f | %6.3f | %6.3f | %9.3f | %10.3f | %15.2f | %16.1f | %s\n", Dg, Tv, Ta, Tf, m.T, m.vpico, m.apico, Ta > Tv ? "a" : "v");
    ok = ok && fabs(m.T - Tap) < 1e-3 && fabs(m.vpico - vEsp) < 0.01 * vEsp + 1e-3 && fabs(m.apico - aEsp) < 0.02 * aEsp + 1e-2
         && m.apico <= AG * 1.02 && m.vpico <= VG * 1.001 && fabs(m.Dfin - Dg) < 1e-3;
  }
  // 90 grados debe quedar limitado por la velocidad (Ta <= Tv) y con a pico <= a_max
  ok = ok && sqrt(2 * PI_D * 90 / AG) <= 2 * 90 / VG;
  printf("%s\n", ok ? "RESULTADO: OK" : "RESULTADO: FALLA");
  return !ok;
}

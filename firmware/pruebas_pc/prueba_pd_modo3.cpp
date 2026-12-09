// Compilar desde la raiz: g++ -std=c++17 -O2 -Wall -I firmware/balancin firmware/pruebas_pc/prueba_pd_modo3.cpp -o prueba_pd_modo3.exe
// Correr: ./prueba_pd_modo3.exe simulacion/datos/D9/procesado/P17
// F4 (9/12): prueba del modo 3 (PD puro de angulo en cascada) de balance_F3.h contra el vector de
// D9 (simulacion/datos/D9/procesado/P17/vector_pd.csv, generado con control_D9_paso.m, rama
// p.modo == 3): 3 casos de 200 ciclos (nominal desde 5, desde 20 grados, y anti-windup con
// r_max = 5 rad/s). Se alimenta balPaso con las mismas entradas (cuentas, giro) y se comparan el
// PWM entero, la tension aplicada, el estado del observador usado por la ley, la consigna r
// (despues del integrador) y el freno. La ley usa ko = [0 0 K_theta K_omega] [rad/s^2 de rueda].
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <map>
#include "balance_F3_param.h"

static const double PI_D = 3.14159265358979323846;

static std::vector<std::vector<std::string>> leerCSV(const std::string& f) {
  std::vector<std::vector<std::string>> out;
  FILE* fp = fopen(f.c_str(), "r");
  if (!fp) { fprintf(stderr, "No se pudo abrir %s\n", f.c_str()); exit(1); }
  char linea[4096];
  bool cab = true;
  while (fgets(linea, sizeof(linea), fp)) {
    if (cab) { cab = false; continue; }
    std::vector<std::string> c;
    char* t = strtok(linea, ",\r\n");
    while (t) { c.push_back(t); t = strtok(nullptr, ",\r\n"); }
    if (!c.empty()) out.push_back(c);
  }
  fclose(fp);
  return out;
}

struct Fila { long pL, pR; double giro; int pwmL, pwmR; double ua, s[4], r; int freno; };

int main(int argc, char** argv) {
  std::string dir = (argc > 1) ? argv[1] : "simulacion/datos/D9/procesado/P17";
  auto rc = leerCSV(dir + "/vector_pd_casos.csv");
  auto rv = leerCSV(dir + "/vector_pd.csv");
  std::map<int, std::vector<Fila>> filas;
  for (auto& c : rv) {
    Fila f;
    f.pL = atol(c[2].c_str()); f.pR = atol(c[3].c_str()); f.giro = atof(c[4].c_str());
    f.pwmL = atoi(c[7].c_str()); f.pwmR = atoi(c[8].c_str()); f.ua = atof(c[9].c_str());
    for (int i = 0; i < 4; i++) f.s[i] = atof(c[10 + i].c_str());
    f.r = atof(c[14].c_str()); f.freno = atoi(c[15].c_str());
    filas[atoi(c[0].c_str())].push_back(f);
  }
  printf("Prueba del modo 3 (PD + PI) de balance_F3.h contra vector_pd.csv (control_D9_paso.m, modo 3)\n");
  printf("caso r_max | ciclos | PWM distintos (max |dif|) | max|ua| dif [V] | max|th| dif [grados] | max|thd| dif [rad/s] | max|x| dif [mm] | max|r| dif [rad/s] | freno igual | PWM max | r max [rad/s] (ciclos en r_max)\n");
  bool todoOK = true;
  for (auto& c : rc) {
    int id = atoi(c[0].c_str());
    double th0 = atof(c[4].c_str()), vbat = atof(c[5].c_str()), angMax = atof(c[6].c_str()),
           rMax = atof(c[7].c_str()), Kth = atof(c[8].c_str()), Kw = atof(c[9].c_str());
    BalParam P;
    P.obs = &OBS_N20; P.Ts = F3_TS_S; P.q = Q_N20_F3; P.r_w = RW_N20_F3; P.sgn = SGN_N20_F3;
    P.vBat = (float)vbat; P.modo = 3; P.est = 1;
    for (int i = 0; i < 4; i++) P.k[i] = 0;
    P.ko[0] = 0.0f; P.ko[1] = 0.0f; P.ko[2] = (float)Kth; P.ko[3] = (float)Kw;
    P.vPorN = VPORN_N20; P.kp = PI_KP_N20_F3; P.ki = PI_KI_N20_F3; P.piSat = 255.0f; P.aw = 1;
    P.dzPos = 0.0f; P.dzNeg = 0.0f; P.pwmMax = 255.0f; P.rampa = 0.0f; P.angMax = (float)angMax; P.aF = 0.0f;
    P.rMax = (float)rMax;
    BalEstado E; memset(&E, 0, sizeof(E));
    E.c0 = 1000.0f; E.lastPL = 1000; E.lastPR = 1000;   // como control_D9_inicio.m
    float t0 = (float)th0;
    E.xp[0] = P.r_w * t0; E.xp[2] = t0;
    const auto& F = filas[id];
    int nPwm = 0, maxDp = 0, pwmMax = 0, nSat = 0; bool frenoOK = true;
    double eUa = 0, eTh = 0, eThd = 0, eX = 0, eR = 0, rmaxv = 0;
    for (const Fila& f : F) {
      BalEntrada in; in.pL = f.pL; in.pR = f.pR; in.giro = (float)f.giro; in.thK = 0; in.thdK = 0;
      BalSalida o;
      balPaso(P, E, in, o);
      int dp = std::max(std::abs(o.pwmL - f.pwmL), std::abs(o.pwmR - f.pwmR));
      if (dp) nPwm++;
      if (dp > maxDp) maxDp = dp;
      pwmMax = std::max(pwmMax, std::max(std::abs(f.pwmL), std::abs(f.pwmR)));
      eUa = std::max(eUa, std::fabs(o.ua - f.ua));
      eX = std::max(eX, std::fabs(o.s[0] - f.s[0]));
      eTh = std::max(eTh, std::fabs(o.s[2] - f.s[2]));
      eThd = std::max(eThd, std::fabs(o.s[3] - f.s[3]));
      eR = std::max(eR, std::fabs(o.r - f.r));
      rmaxv = std::max(rmaxv, std::fabs(f.r));
      if (std::fabs(std::fabs(f.r) - rMax) < 1e-9) nSat++;
      if (o.freno != f.freno) frenoOK = false;
    }
    printf("%4d %5.0f | %6zu | %4d (%d) | %.2e | %.2e | %.2e | %.2e | %.2e | %s | %d | %.2f (%d)\n",
           id, rMax, F.size(), nPwm, maxDp, eUa, eTh * 180.0 / PI_D, eThd, eX * 1000.0, eR,
           frenoOK ? "si" : "NO", pwmMax, rmaxv, nSat);
    // criterio de la prueba F3: PWM igual (+-1 en ciclos aislados), r y s dentro del redondeo de float
    // (vectores de 200 ciclos: hasta 3 % de ciclos con 1 de diferencia; en doble precision dan 0, ver
    //  prueba_pd_modo3_doble.py: el unico origen es el redondeo de float del integrador y del observador)
    bool ok = frenoOK && maxDp <= 1 && nPwm <= (int)(F.size() * 3 / 100) && eTh * 180.0 / PI_D < 1e-3 &&
              eX * 1000.0 < 1e-2 && eR < 1e-3 && eUa < 0.04;
    if (!ok) todoOK = false;
  }
  printf("%s\n", todoOK ? "RESULTADO: COINCIDE" : "RESULTADO: HAY DIFERENCIAS (ver tabla)");
  return todoOK ? 0 : 1;
}

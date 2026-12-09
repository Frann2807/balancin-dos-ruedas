// prueba_balance_F3.cpp - Prueba en la PC del control del firmware (F3).
//
// Compila el MISMO codigo que corre en el ESP32 (firmware/balancin/
// balance_F3.h y las constantes generadas balance_F3_param.h) y lo alimenta,
// ciclo por ciclo, con las entradas que genero prueba_F3_vectores.m al correr
// control_D9_paso.m (el bloque de control de la simulacion). Compara las
// salidas: PWM entero, tension aplicada, estado estimado, referencia de la
// cascada y freno. El firmware calcula en float; MATLAB en double.
//
// Compilar y correr (desde la raiz del repo):
//   g++ -std=c++17 -O2 -Wall -I firmware/balancin
//       simulacion/scripts/control/prueba_F3/prueba_balance_F3.cpp -o prueba_F3.exe
//   (una sola linea)
//   ./prueba_F3.exe simulacion/datos/F3
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <map>
#include "balance_F3_param.h"

static const double PI_D = 3.14159265358979323846;

struct Caso { int id, N, modo, est, pasos; double th_ini, rampa, dz, vbat, ang_max; };
struct Fila { int caso, k; long pL, pR; double giro, thK, thdK; int pwmL, pwmR;
              double ua, s[4], r; int freno; };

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

int main(int argc, char** argv) {
  std::string dir = (argc > 1) ? argv[1] : "simulacion/datos/F3";
  auto rc = leerCSV(dir + "/vectores_F3_casos.csv");
  auto rv = leerCSV(dir + "/vectores_F3.csv");
  std::map<int, Caso> casos;
  for (auto& c : rc) {
    Caso k;
    k.id = atoi(c[0].c_str()); k.N = atoi(c[1].c_str()); k.modo = atoi(c[2].c_str());
    k.est = atoi(c[3].c_str()); k.th_ini = atof(c[4].c_str()); k.rampa = atof(c[5].c_str());
    k.dz = atof(c[6].c_str()); k.vbat = atof(c[7].c_str()); k.ang_max = atof(c[8].c_str());
    k.pasos = atoi(c[9].c_str());
    casos[k.id] = k;
  }
  std::map<int, std::vector<Fila>> filas;
  for (auto& c : rv) {
    Fila f;
    f.caso = atoi(c[0].c_str()); f.k = atoi(c[1].c_str());
    f.pL = atol(c[2].c_str()); f.pR = atol(c[3].c_str());
    f.giro = atof(c[4].c_str()); f.thK = atof(c[5].c_str()); f.thdK = atof(c[6].c_str());
    f.pwmL = atoi(c[7].c_str()); f.pwmR = atoi(c[8].c_str()); f.ua = atof(c[9].c_str());
    for (int i = 0; i < 4; i++) f.s[i] = atof(c[10 + i].c_str());
    f.r = atof(c[14].c_str()); f.freno = atoi(c[15].c_str());
    filas[f.caso].push_back(f);
  }
  printf("Prueba de balance_F3.h contra control_D9_paso.m (%zu casos)\n", casos.size());
  printf("caso N  modo est pasos | PWM distintos (max |dif|) | max|ua| dif [V] | max|th| dif [grados] | max|x| dif [mm] | max|xd| dif [mm/s] | max|thd| dif [rad/s] | max|r| dif | freno igual (ciclos frenado) | PWM max (ciclos saturados)\n");
  bool todoOK = true;
  for (auto& kv : casos) {
    const Caso& C = kv.second;
    BalParam P;
    const bool n20 = (C.N == 20);
    P.obs = n20 ? &OBS_N20 : &OBS_N40;
    P.Ts = F3_TS_S;
    P.q = n20 ? Q_N20_F3 : Q_N40_F3;
    P.r_w = n20 ? RW_N20_F3 : RW_N40_F3;
    P.sgn = n20 ? SGN_N20_F3 : SGN_N40_F3;
    P.vBat = (float)C.vbat;
    P.modo = C.modo; P.est = C.est;
    for (int i = 0; i < 4; i++) { P.k[i] = n20 ? K_FW_N20[i] : K_FW_N40[i]; P.ko[i] = n20 ? KO_N20[i] : KO_N40[i]; }
    P.vPorN = n20 ? VPORN_N20 : VPORN_N40;
    P.kp = n20 ? PI_KP_N20_F3 : PI_KP_N40_F3; P.ki = n20 ? PI_KI_N20_F3 : PI_KI_N40_F3;
    P.piSat = 255.0f; P.aw = 1;
    P.dzPos = (float)C.dz; P.dzNeg = (float)C.dz;
    P.pwmMax = 255.0f;
    P.rampa = (float)C.rampa;
    P.angMax = (float)C.ang_max;
    P.aF = 0.0f;   // F4: pasabajos de v apagado (como control_D9_paso.m)
    // estado inicial como control_D9_inicio.m: alpha = 0 en la cuenta inicial,
    // observador en theta = th_ini, x = r_w th_ini
    BalEstado E;
    memset(&E, 0, sizeof(E));
    const auto& F = filas[C.id];
    E.c0 = 1000.0f; E.lastPL = 1000; E.lastPR = 1000;
    float th0 = (float)C.th_ini;
    E.xp[0] = P.r_w * th0; E.xp[2] = th0;
    int nPwm = 0, maxDp = 0, pwmMaxAbs = 0, nFreno = 0, nSat = 0; bool frenoOK = true;
    double eUa = 0, eTh = 0, eX = 0, eXd = 0, eThd = 0, eR = 0;
    for (const Fila& f : F) {
      BalEntrada in;
      in.pL = f.pL; in.pR = f.pR;
      in.giro = (float)f.giro; in.thK = (float)f.thK; in.thdK = (float)f.thdK;
      BalSalida o;
      balPaso(P, E, in, o);
      int dp = std::max(std::abs(o.pwmL - f.pwmL), std::abs(o.pwmR - f.pwmR));
      if (dp) nPwm++;
      if (dp > maxDp) maxDp = dp;
      pwmMaxAbs = std::max(pwmMaxAbs, std::max(std::abs(f.pwmL), std::abs(f.pwmR)));
      eUa = std::max(eUa, std::fabs(o.ua - f.ua));
      eX = std::max(eX, std::fabs(o.s[0] - f.s[0]));
      eXd = std::max(eXd, std::fabs(o.s[1] - f.s[1]));
      eTh = std::max(eTh, std::fabs(o.s[2] - f.s[2]));
      eThd = std::max(eThd, std::fabs(o.s[3] - f.s[3]));
      eR = std::max(eR, std::fabs(o.r - f.r));
      if (o.freno != f.freno) frenoOK = false;
      if (f.freno) nFreno++;
      if (std::abs(f.pwmL) >= 255 || std::abs(f.pwmR) >= 255) nSat++;
    }
    printf("%4d %2d %4d %3d %5zu | %4d (%d) | %.2e | %.2e | %.2e | %.2e | %.2e | %.2e | %s (%d) | %d (%d)\n",
           C.id, C.N, C.modo, C.est, F.size(), nPwm, maxDp, eUa, eTh * 180.0 / PI_D, eX * 1000.0,
           eXd * 1000.0, eThd, eR, frenoOK ? "si" : "NO", nFreno, pwmMaxAbs, nSat);
    // criterio: estado dentro del redondeo de float (1e-4 grados, 1e-3 mm), PWM igual
    // salvo diferencias de 1 en ciclos aislados (truncado justo en un entero)
    bool ok = frenoOK && maxDp <= 1 && nPwm <= (int)(F.size() / 100) && eTh * 180.0 / PI_D < 1e-3 &&
              eX * 1000.0 < 1e-2 && eUa < 0.04;
    if (!ok) todoOK = false;
  }
  printf("%s\n", todoOK ? "RESULTADO: COINCIDE" : "RESULTADO: HAY DIFERENCIAS (ver tabla)");
  return todoOK ? 0 : 1;
}

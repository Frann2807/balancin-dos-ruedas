// ============================================================
// balance_F3_param.h  (GENERADO: no editar a mano)
// Generado por simulacion/scripts/control/exportar_F3.m el 2026-12-02 11:13
// Origen: disenar_D9(cfg) sobre variables.m (D9, anexo).
// Observador de D8 SIN acelerometro (encoder + giro), Ts = 5 ms, forma de
// estimacion actual:  xa = xp + M (y - C xp);  xp+ = Ad xa + Bd u.
// Estado [x (m), x_d (m/s), theta (rad), theta_d (rad/s), b (rad/s)];
// y = [alpha (rad de rueda respecto del cuerpo), giro (rad/s)]; u = tension
// media de los motores (V) en el sentido de alpha.
// LQR (modo 0): uF = -(k1 x + k2 x_d + k3 th + k4 th_d) [N]; v = uF*VPORN [V].
// Cascada (modo 2): r = -(ko . s) [rad/s de rueda] al PI de D6 (KP, KI).
// ============================================================
#pragma once
#include "balance_F3.h"

#define F3_TS_S 0.0050f   // periodo para el que se calcularon las matrices

// ---- N = 20 ----
static const ObsParam OBS_N20 = {
  { {1.000000000e+00f, 4.812843098e-03f, -6.881591827e-06f, 3.078118319e-06f, 0.000000000e+00f},
    {0.000000000e+00f, 9.264127281e-01f, -2.575684785e-03f, 1.208044267e-03f, 0.000000000e+00f},
    {0.000000000e+00f, 3.905538754e-03f, 1.001704543e+00f, 4.938367941e-03f, 0.000000000e+00f},
    {0.000000000e+00f, 1.536013645e+00f, 6.783029889e-01f, 9.763449574e-01f, 0.000000000e+00f},
    {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 1.000000000e+00f} },
  {4.283283128e-05f, 1.684122343e-02f, -8.938237431e-04f, -3.515329261e-01f, 0.000000000e+00f},
  { {6.056935191e+01f, 0.000000000e+00f, -1.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}, {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 1.000000000e+00f, 1.000000000e+00f} },
  { {2.025399947e-02f, 8.055335925e-05f}, {4.087716892e-01f, -4.377550540e-02f}, {2.369233165e-01f, 4.977581896e-03f}, {2.168587441e-03f, 1.000022206e+00f}, {-2.190859007e-03f, -2.251609414e-05f} }
};
static const float K_FW_N20[4] = {-1.352932981e+01f, -1.169076317e+01f, -1.809684709e+01f, -1.267778885e+00f};   // N por [m, m/s, rad, rad/s]
static const float VPORN_N20 = 1.669631076e+00f;    // V por N de uF (R_TOTAL r_w/(2 N K_T))
static const float KO_N20[4] = {-7.053871353e+01f, -1.082835411e+02f, -8.993934261e+01f, -5.977024736e+00f};   // rad/s de rueda por [m, m/s, rad, rad/s]
static const float PI_KP_N20_F3 = 2.820000000e-01f, PI_KI_N20_F3 = 7.210000000e+00f;
static const float RW_N20_F3 = 1.651000000e-02f, Q_N20_F3 = 1.121997376e-02f, SGN_N20_F3 = -1.0f;

// ---- N = 40 ----
static const ObsParam OBS_N40 = {
  { {1.000000000e+00f, 4.772543117e-03f, 6.488922572e-06f, 3.922855092e-06f, 0.000000000e+00f},
    {0.000000000e+00f, 9.108760396e-01f, 2.699120620e-03f, 1.539421042e-03f, 0.000000000e+00f},
    {0.000000000e+00f, 4.216834201e-03f, 1.001344599e+00f, 4.929715274e-03f, 0.000000000e+00f},
    {0.000000000e+00f, 1.652695358e+00f, 5.360516723e-01f, 9.729182388e-01f, 0.000000000e+00f},
    {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 1.000000000e+00f} },
  {2.711573596e-05f, 1.062470280e-02f, -5.026999463e-04f, -1.970221802e-01f, 0.000000000e+00f},
  { {5.813953488e+01f, 0.000000000e+00f, -1.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f}, {0.000000000e+00f, 0.000000000e+00f, 0.000000000e+00f, 1.000000000e+00f, 1.000000000e+00f} },
  { {2.041033896e-02f, 8.001955284e-05f}, {7.142200490e-01f, -4.609188209e-02f}, {2.112614917e-01f, 4.903714055e-03f}, {6.569182657e-03f, 1.000072164e+00f}, {-6.796529678e-03f, -7.567436898e-05f} }
};
static const float K_FW_N40[4] = {-2.936324743e+01f, -3.068569258e+01f, -4.258751458e+01f, -3.173420412e+00f};   // N por [m, m/s, rad, rad/s]
static const float VPORN_N40 = 8.697048611e-01f;    // V por N de uF (R_TOTAL r_w/(2 N K_T))
static const float KO_N40[4] = {-4.086823671e+01f, -8.784349573e+01f, -5.672503366e+01f, -3.733128729e+00f};   // rad/s de rueda por [m, m/s, rad, rad/s]
static const float PI_KP_N40_F3 = 5.270000000e-01f, PI_KI_N40_F3 = 1.440000000e+01f;
static const float RW_N40_F3 = 1.720000000e-02f, Q_N40_F3 = 5.609986881e-03f, SGN_N40_F3 = 1.0f;


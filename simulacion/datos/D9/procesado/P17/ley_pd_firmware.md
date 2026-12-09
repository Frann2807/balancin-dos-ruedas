# Ley del PD puro de ángulo (modo 3) para el firmware F3

Diseño y simulación: `anexo` §17.2. Referencia de implementación, línea por línea: `simulacion/scripts/control/control_D9_paso.m`, rama `p.modo == 3`. Hay que implementarla igual.

## Ecuación discreta (Ts = 5 ms, ciclo de 200 Hz)
En cada ciclo k, en este orden (es el mismo ciclo que el modo 2, cascada):
1. Encoders: α, wL y wR, igual que en el modo 2.
2. Observador (est = 1): corrección con [α; giro] y estado s = [x, ẋ, θ̂, θ̂̇] = xa(1:4). θ y θ̇ son los del observador de D8 (encoder + giro), igual que en la cascada. No se usa el Kalman.
3. Freno: si |θ̂| > angmax (30°), freno = 1. Con el freno, PWM = 0 y `racc = 0`.
4. Ley (sentido α, rad/s² de rueda):
   a_k = −(K_θ · θ̂_k + K_ω · θ̂̇_k) · fr      (fr = factor de rampa; con rampa 0, fr = 1)
5. Integrador de la consigna, con saturación (anti-windup):
   racc_k = sat(racc_{k−1} + Ts · a_k, −r_máx, +r_máx)
   r_k = racc_k + r_ff,k      (r_ff = prealimentación de irx; 0 sin irx)
6. Yaw, igual que la cascada: r_L = r − ΔW/2, r_R = r + ΔW/2. ΔW sale del PI de ψ (kpyaww, kiyaww), saturado a ±dWMax.
7. PI de velocidad de cada motor (D6), sin cambios: e = signo·r_lado − w_lado; v = Kp·e + I; anti-windup condicional; PWM = fix(sat(v/V_bat·255, ±pisat)).
8. Predicción del observador con la tensión media aplicada, igual que el modo 2.

## Ganancias (unidades del firmware)
| | Valor | Unidad |
|---|---|---|
| K_θ | −857.1039 | rad/s² de rueda por rad |
| K_ω | −72.94661 | rad/s² de rueda por rad/s |
| r_máx | 100 | rad/s de rueda |
| Ts | 0.005 | s |

Si se reusa el arreglo `ko[]` de la cascada: ko1 = ko2 = 0, ko3 = K_θ y ko4 = K_ω, con el modo 3 decidiendo que la salida es aceleración e integrarla. El signo sigue la convención de la cascada: todo en el sentido de α, y el PI recibe `signo·r`.

## Saturación y anti-windup del integrador
- `racc` se recorta a ±r_máx en cada ciclo, después de sumar Ts·a_k. Es un anti-windup por saturación: nunca acumula más allá del límite, así que sale de la saturación en cuanto a_k cambia de signo.
- r_máx = 100 rad/s porque, a 8,2 V, la rueda llega a ~114 rad/s (V_bat/(k_e N)). Por encima, el PI de cada motor satura de todos modos.
- El PI de cada motor conserva su anti-windup condicional, sin cambios.

## Reinicio del integrador
- Al armar (`balArmar`): `racc = 0`, junto con el resto del estado (I_L, I_R, posX, t).
- Al frenar: `racc = 0` mientras freno = 1. Al pausar: lo mismo que al armar.

## Advertencias para el ensayo
- No hay término de posición: el robot conserva la velocidad que tenga al soltarlo y se va rodando. En la simulación, desde 5° rueda a ~6 cm/s y hace 1,3 m en 20 s. Hace falta piso libre de varios metros, o atajarlo a los pocos segundos.
- Calibrar bien el sesgo del giróscopo antes de armar. En la simulación, con un sesgo residual de −3,2 °/s acelera hasta caerse a los 8 s.
- `irx` no tiene sentido en el modo 3, porque no hay lazo de posición: no usarlo. `girar` (yaw) funciona igual que en la cascada.

## Vector de prueba
- `vector_pd.csv`: mismo formato que `datos/F3/vectores_F3.csv`: caso, k, pL, pR, giro [rad/s, sentido θ], thK, thdK (no usados, est = 1), pwmL, pwmR, ua, s1..s4 (estado del observador usado por la ley), r [rad/s de rueda, después del integrador], freno.
- `vector_pd_casos.csv`: parámetros de cada caso: th_ini (arranque del observador), vbat, ang_max, r_max, K_θ, K_ω, pasos.
- Generado con `scripts/control/P17/vector_pd.m`: `control_D9_paso` en modo 3, en lazo cerrado con la planta lineal de D9, cuentas cuantizadas, giro con ruido y sesgo de 0,23 °/s; c0 = 1000 cuentas.
- Casos, de 200 ciclos cada uno:
  1. Nominal desde 5°: r entre 0,38 y 5,0 rad/s, PWM máx 33.
  2. Desde 20°: r hasta 20,5 rad/s, PWM máx 72.
  3. Anti-windup: igual que el 1, pero con r_máx = 5 rad/s. r se queda en 5,00.
- Ningún caso frena.
- Criterio sugerido, el mismo de la prueba F3: PWM igual (±1 en ciclos aislados), r y s dentro del redondeo de float.
- Para correrlo con `prueba_balance_F3.cpp`, hay que agregarle el modo 3 a `balance_F3.h` y leer `r_max`, `Kth` y `Kw` de `vector_pd_casos.csv`.

%% ident_D1_motor.m - Capa D1: motor desnudo (M9, motor izquierdo sin caja 1:20)
% Ajusta J, tau_c y k_e del motor (b = 0, ver abajo) contra la posicion medida en los 20 escalones
% de M9 (T3_esc_desnudoL_d1_*), con el banco banco_motor_N0.slx (driver +
% motor de lib_balancin), V_bat interpolada por registro. R_a, L_a y k_t
% quedan fijos: en regimen y en T_m solo se ven k_e, tau_c R/k_t y
% J R/(k_t k_e), asi que J y tau_c quedan referidos a esos R y k_t.
% k_e es libre porque el k_e viejo (ensayo como generador) no se midio en
% estas condiciones: es un k_e EFECTIVO, que incluye la ganancia real del
% driver (V media / (PWM/255 V_bat)), que no se puede separar. (Con solo
% los puntos de regimen, la recta w = (V - V0)/k_e da k_e = 3,674e-3 y
% tau_c = 4,1e-5; el ajuste usa el registro entero, frenado incluido, y da
% 3,607e-3 y 5,75e-5: ver anexo.)
% Valida con las rampas M2 (zona muerta) y la secuencia M3 (no usadas).
% Correr desde la raiz del repo:
%   addpath('simulacion/scripts/ident'); ident_D1_motor
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(raiz, 'scripts', 'validacion'));
dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas'); if ~isfolder(dOut), mkdir(dOut); end
diary(fullfile(dOut, 'D1_ident_log.txt')); diary on
fprintf('\n===== D1: con los parametros previos (variables.m) =====\n');
S0 = evaluar_capa(0, 'desnudoL', 'L', struct(), 'D1_antes');
% b = 0: un viscoso b frena igual que la fem (k_e w); en regimen y en T_m
% solo aparece k_e + R b/k_t, asi que b y k_e no se pueden separar (un
% primer ajuste con los dos libres dio k_e -> 0 y b -> 8,8e-7). Se deja
% todo en k_e (motor lineal, como muestran las rampas).
fprintf('\n===== D1: ajuste J, tau_c, k_e (b = 0) =====\n');
o.escala = [0 0 0];
[par, x, info] = ident_capa(0, 'desnudoL', 'L', {'mot.J', 'mot.tau_c', 'mot.k_e'}, struct(), o);
fprintf('Correlacion entre parametros:\n'); disp(round(info.corr, 2));
% Friccion estatica (Stribeck): las rampas M2 arrancan por encima de la
% tension de Coulomb (0,44-0,61 V contra ~0,41 V simulado). En el arranque
% w = 0 e i = V/R, asi que tau_s = k_t V_arr / R, con V_arr el promedio
% medido. w_st (velocidad a la que tau_s decae a tau_c) no se puede resolver
% con un encoder de 28 cuentas por vuelta: se toma 10 rad/s, por debajo del
% umbral de 30 rad/s con que se miden arranque y parada.
fprintf('\n===== D1: friccion estatica desde las rampas M2 =====\n');
Z = S0.zona; V_arr = mean(Z(:,1));
Rtot = par.mot.R_a + par.drv.R;
par.mot.tau_s = par.mot.k_t*V_arr/Rtot; par.mot.w_st = 10;
fprintf('V_arr medio = %.3f V (%.3f a %.3f) -> tau_s = %.3g N m (tau_c = %.3g), w_st = %g rad/s\n', ...
    V_arr, min(Z(:,1)), max(Z(:,1)), par.mot.tau_s, par.mot.tau_c, par.mot.w_st);
fprintf('\n===== D1: validacion con los parametros ajustados =====\n');
S1 = evaluar_capa(0, 'desnudoL', 'L', par, 'D1');
save(fullfile(dOut, 'D1_resultado.mat'), 'par', 'x', 'info', 'S0', 'S1');
diary off

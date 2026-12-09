%% ident_D2_caja20.m - Capa D2: caja 1:20 (sin etapa, rueda directa)
% Con el motor de D1 fijo (D1_resultado.mat), ajusta lo que agrega la caja:
% friccion referida al eje del motor (tau_c, b) e inercia de sus engranajes
% referida al eje del motor (J_in). La rueda (rueda.J, de T1) queda fija;
% caja rigida (sin juego: validacion/sensibilidad_juego.m). Banco banco_motor_N20.slx.
% Identifica con los escalones M1 sin etapa del motor L (el mismo motor de
% M9) y valida con rampas M2 y secuencia M3. El motor R se evalua con los
% mismos parametros (no se ensayo desnudo): es un control cruzado.
% Correr desde la raiz del repo:
%   addpath('simulacion/scripts/ident'); ident_D2_caja20
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(raiz, 'scripts', 'validacion'));
dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas');
D1 = load(fullfile(dOut, 'D1_resultado.mat'));
par0.mot = D1.par.mot;
% la caja arranca SIN friccion ni inercia propias (lo que se va a identificar),
% aunque variables.m ya tenga los valores de una corrida anterior
par0.caja20 = D1.par.caja20;
par0.caja20.tau_c = 0; par0.caja20.tau_s = 0; par0.caja20.b = 0; par0.caja20.J_in = 0;
diary(fullfile(dOut, 'D2_ident_log.txt')); diary on
fprintf('\n===== D2: motor de D1 + caja sin friccion ni inercia propias =====\n');
S0 = evaluar_capa(20, 'sinetapa', 'L', par0, 'D2_antes');
% 2/12: el viscoso b ya no se ajusta. El bloque Caja reductora tiene solo
% friccion de Coulomb, tau_c tanh(omega/w_s): b y tau_s no entran al modelo.
% Cuando se ajustaba, lsqnonlin lo llevaba a 0 (+-5e-10 en D2, +-2e-7 en D3).
fprintf('\n===== D2: ajuste caja20.tau_c, caja20.J_in =====\n');
o.escala = [1e-5 1e-9];
o.x0 = [1e-6 5e-10];   % interior: desde 0 (el borde) lsqnonlin no avanza
[par, x, info] = ident_capa(20, 'sinetapa', 'L', {'caja20.tau_c', 'caja20.J_in'}, par0, o);
fprintf('Correlacion entre parametros:\n'); disp(round(info.corr, 2));
% Inercia de la caja por T_m. El ajuste por posicion lleva J_in a 0: el error
% de regimen de los tramos lentos (simulado 1-4 % mas lento) se acumula en la
% posicion y pesa mas que el transitorio. Con el motor lineal T_m es
% proporcional a la inercia total, asi que la que falta sale del cociente de
% T_m medido y simulado (|PWM| >= 40, mismo estimador para los dos):
%   J_in = J_m (T_m,medido / T_m,sim - 1), referida al eje del motor.
J_in_ajuste = par.caja20.J_in;
par.caja20.J_in = par.mot.J*(S0.Tm_real/S0.Tm_sim - 1);
fprintf('J_in por T_m: %.3g kg m2 (%.1f %% del rotor); el ajuste por posicion daba %.2g\n', ...
    par.caja20.J_in, 100*par.caja20.J_in/par.mot.J, J_in_ajuste);
fprintf('\n===== D2: validacion =====\n');
p2.mot = par.mot; p2.caja20 = par.caja20;
S1 = evaluar_capa(20, 'sinetapa', 'L', p2, 'D2');
S1R = evaluar_capa(20, 'sinetapa', 'R', p2, 'D2');
save(fullfile(dOut, 'D2_resultado.mat'), 'par', 'x', 'info', 'S0', 'S1', 'S1R');
diary off

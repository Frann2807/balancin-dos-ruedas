%% ident_D3_etapa.m - Capa D3: etapa impresa 1:2 (N = 40)
% Con motor (D1) y caja 1:20 (D2) fijos, ajusta lo que agrega la etapa:
% friccion referida a su entrada (eje intermedio: tau_c, b) e inercia del
% pinon en el eje intermedio (J_in). Caja y etapa rigidas (sin juego).
% Banco banco_motor_N40.slx. Identifica con M1 con etapa (motor L), valida
% con M2 y M3; el motor R se evalua con los mismos parametros.
% Correr desde la raiz del repo:
%   addpath('simulacion/scripts/ident'); ident_D3_etapa
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(raiz, 'scripts', 'validacion'));
dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas');
D2 = load(fullfile(dOut, 'D2_resultado.mat'));
par0.mot = D2.par.mot; par0.caja20 = D2.par.caja20;
% la etapa arranca SIN friccion ni inercia propias (lo que se va a identificar)
par0.etapa = D2.par.etapa;
par0.etapa.tau_c = 0; par0.etapa.tau_s = 0; par0.etapa.b = 0; par0.etapa.J_in = 0;
diary(fullfile(dOut, 'D3_ident_log.txt')); diary on
fprintf('\n===== D3: motor D1 + caja D2 + etapa sin friccion ni inercia propias =====\n');
S0 = evaluar_capa(40, 'conetapa', 'L', par0, 'D3_antes');
% 2/12: el viscoso b ya no se ajusta. El bloque Caja reductora tiene solo
% friccion de Coulomb, tau_c tanh(omega/w_s): b y tau_s no entran al modelo.
% Cuando se ajustaba, lsqnonlin lo llevaba a 0 (+-5e-10 en D2, +-2e-7 en D3).
fprintf('\n===== D3: ajuste etapa.tau_c, etapa.J_in =====\n');
o.escala = [1e-4 1e-7];
o.x0 = [1e-5 5e-8];    % interior: desde 0 (el borde) lsqnonlin no avanza
[par, x, info] = ident_capa(40, 'conetapa', 'L', {'etapa.tau_c', 'etapa.J_in'}, par0, o);
fprintf('Correlacion entre parametros:\n'); disp(round(info.corr, 2));
% Inercia de la etapa por T_m (ver ident_D2_caja20), referida al eje
% intermedio: J_in = (J_m + caja20.J_in) 20^2 (T_m,medido / T_m,sim - 1).
% Si sale negativa, la etapa no agrega inercia medible: se deja en 0.
J_in_ajuste = par.etapa.J_in;
J_in_Tm = (par.mot.J + par.caja20.J_in)*20^2*(S0.Tm_real/S0.Tm_sim - 1);
par.etapa.J_in = max(J_in_Tm, 0);
fprintf('J_in por T_m: %.3g kg m2 en el eje intermedio (%.1f %% del rotor, referida al motor); el ajuste por posicion daba %.2g\n', ...
    J_in_Tm, 100*J_in_Tm/20^2/par.mot.J, J_in_ajuste);
fprintf('\n===== D3: validacion =====\n');
p3.mot = par.mot; p3.caja20 = par.caja20; p3.etapa = par.etapa;
S1 = evaluar_capa(40, 'conetapa', 'L', p3, 'D3');
% (caja rigida: el juego no se simula; ver validacion/sensibilidad_juego.m)
S1R = evaluar_capa(40, 'conetapa', 'R', p3, 'D3');
save(fullfile(dOut, 'D3_resultado.mat'), 'par', 'x', 'info', 'S0', 'S1', 'S1R');
diary off

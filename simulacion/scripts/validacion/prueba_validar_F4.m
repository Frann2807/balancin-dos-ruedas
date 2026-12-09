function prueba_validar_F4()
% PRUEBA_VALIDAR_F4  Prueba de punta a punta de validar_F4.m con un intento
% SINTETICO (no es un ensayo): se simula un balance (LQR + observador, N = 20,
% 4 grados) y se escribe en el mismo formato que grabar_balance.py (CSV con los
% datos crudos + _param.json, con la semantica del firmware F3: una fila de
% armado con PWM 0 y el observador atado, y despues un ciclo por fila).
% validar_F4 tiene que reconstruir el observador y reproducir el intento:
% verifica signos, unidades y conversiones del camino robot -> MATLAB.
% Salida: simulacion/datos/F4/sintetico/ (marcado SINTETICO en el nombre).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'scripts', 'control'), fullfile(raiz, 'scripts', 'sensores'), ...
    fullfile(raiz, 'scripts', 'validacion'));
cfg = 20;
config_N = cfg; variables_silencio = true; %#ok<NASGU>
run(fullfile(raiz, 'variables.m'));
S = load(fullfile(raiz, 'datos', 'F3', 'diseno_F3.mat'));
D = S.DD.N20;
deg = pi/180;
th0 = 4*deg;  vbat = 8.2;  tfin = 6;
dv = drv; dv.V_bat = vbat;
o = simular_D9(D, 'lqr', 'obs', struct('th0', th0, 't_fin', tfin, 'drv', dv, ...
    'ctrl_cambios', struct('V_bat', vbat)));
Ts = D.Ts;
tk = (0:Ts:tfin - Ts)';                        % instantes de control
smp = @(sig, col) interp1(sig.t, sig.y(:, col), tk + 1e-9, 'previous', 'extrap');
pL = smp(o.cuentas_L, 1);  pR = smp(o.cuentas_R, 1);
gy = smp(o.gy, 1);  ax = smp(o.ax, 1);  az = smp(o.az, 1);
cy = interp1(o.ctrl.t, o.ctrl.y, tk + 1e-9, 'previous', 'extrap');
pw = interp1(o.pwm.t, o.pwm.y, tk + 1e-9, 'previous', 'extrap');
thK = smp(o.est_theta, 1);
n = numel(tk);
% fila de armado (firmware): observador atado con prediccion = estado inicial de la simulacion
O = D.obs0;
xp0 = [r_w*th0; 0; th0; 0; 0];
xa0 = O.Ad\xp0;
glsb = 32.8; alsb = 8192;
Tt = table();
Tt.k = (0:n)';
Tt.t_s = [0; tk + Ts];
Tt.pL = round([pL(1); pL]);  Tt.pR = round([pR(1); pR]);
Tt.ax_raw = round([ax(1); ax]*alsb);  Tt.az_raw = round([az(1); az]*alsb);
Tt.gy_raw = round([gy(1); gy]*glsb);
Tt.uL = [0; pw(:,1)];  Tt.uR = [0; pw(:,2)];
Tt.v_cmd = [0; cy(:,1)];
Tt.th_rad = round([xa0(3); cy(:,4)]*1e4)/1e4;
Tt.thd_rad_s = round([xa0(4); cy(:,5)]*1e3)/1e3;
Tt.x_m = round([xa0(1); cy(:,2)]*1e4)/1e4;
Tt.xd_m_s = round([xa0(2); cy(:,3)]*1e4)/1e4;
Tt.b_rad_s = zeros(n + 1, 1);
Tt.thK_rad = [th0; thK];
Tt.tej_us = 400*ones(n + 1, 1);  Tt.dT_ms = zeros(n + 1, 1);
Tt.armado = ones(n + 1, 1);  Tt.pausa = zeros(n + 1, 1);  Tt.freno = [0; cy(:,7)];
Tt.est = ones(n + 1, 1);  Tt.modo = zeros(n + 1, 1);  Tt.atrasado = zeros(n + 1, 1);
dirS = fullfile(raiz, 'datos', 'F4', 'sintetico');
if ~exist(dirS, 'dir'), mkdir(dirS); end
arch = fullfile(dirS, 'F4_SINTETICO_lqr_obs.csv');
writetable(Tt, arch);
VporN = 11.65*r_w/(2*cfg*0.00288);
k = D.K_lqr/VporN;
H = struct('fw', 'SINTETICO', 'cfgN', cfg, 'ts', 5, 'vbat', vbat, 'modo', 0, 'est', 1, 'n', n + 1, ...
    'k1', k(1), 'k2', k(2), 'k3', k(3), 'k4', k(4), 'vporn', VporN, ...
    'ko1', 0, 'ko2', 0, 'ko3', 0, 'ko4', 0, 'kpw', D.Kp, 'kiw', D.Ki, 'pisat', 255, 'piaw', 1, ...
    'dzpos', 0, 'dzneg', 0, 'pwmmax', 255, 'rampa_ms', 0, 'angarr', 8, 'angmax', 60, ...
    'sgn', -1, 'rw', r_w, 'prio', 7, 'filtro', 0, 'rk', 5, 'qang', 0.01, 'qbias', 0.003, 'comp', 1, ...
    'trim', 0, 'offtilt_deg', 0, 'accoffx', 0, 'accoffz', 0, 'gbias_dps', 0, 'invang', 1, ...
    'invgiro', 1, 'glsb', glsb, 'alsb', alsb);
fid = fopen(fullfile(dirS, 'F4_SINTETICO_lqr_obs_param.json'), 'w');
fprintf(fid, '%s', jsonencode(H));
fclose(fid);
fprintf('Intento sintetico escrito en %s\n', arch);
R = validar_F4(arch);
fprintf('Prueba: cae robot/sim %d/%d; theta: semiamplitud %.3f / %.3f grados; periodo %.3f / %.3f s\n', ...
    R.cae_real, R.cae_sim, R.real.th_amp, R.sim.th_amp, R.real.per_th, R.sim.per_th);
end

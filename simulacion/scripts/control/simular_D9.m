function o = simular_D9(D, tipo, est, cambios)
% SIMULAR_D9  Corre balancin.slx (planta D1-D7, IMU y estimador D8) con el
% control D9 cerrado. D: diseno (disenar_D9). tipo: 'lqr', 'pd' o 'cas'.
% est: 'fw' (Kalman del firmware, rk del robot = 0,2), 'fw5' (rk = 5),
% 'obs' (observador D8 sin acelerometro: encoder + giro), 'obs_acel' (con acel).
% cambios: struct para simular_balancin (th0, t_fin, juego_L, J_p, ent_emp,
% drv, imu, ...) y ademas: ctrl_cambios (campos de ctrl), K (ganancias).
% Devuelve la salida de simular_balancin mas o.met (metricas, metricas_D9).
if nargin < 4, cambios = struct(); end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'scripts', 'validacion'));
config_N = D.cfg; variables_silencio = true; %#ok<NASGU>
run(fullfile(raiz, 'variables.m'));
c = ctrl;
switch tipo
    case 'lqr', c.modo = 1; c.K = D.K_lqr;
    case 'pd',  c.modo = 1; c.K = D.K_pd;
    case 'cas', c.modo = 2; c.K = D.cas.Ko;
    case 'pda', c.modo = 3; c.K = zeros(1, 4);   % PD de angulo en aceleracion (17): K = [0 0 Kth Kw] por cambios.K
    otherwise, error('tipo: lqr, pd o cas');
end
kk = kal;
switch est
    case 'fw',  c.est = 0;
    case 'fw5', c.est = 0; kk.rk = 5;
    case 'obs', c.est = 1; O = D.obs0;
    case 'obs_acel', c.est = 1; O = D.obs1;
    otherwise, error('est: fw, fw5, obs u obs_acel');
end
if c.est == 1
    c.obs = struct('Ad', O.Ad, 'Bd', O.Bd, 'C', O.C, 'D', O.D, 'M', O.M);
end
im = imu; im.sig_a = D9.sig_a;     % ruido del acel medido en E2 (2/12)
V = struct('imu', im, 'Ts_banco', D.Ts, 'Ts_imu', D.Ts, 't_fin', 5, 'th0', D.op.th0, 'ent_emp', [0 0; 1 0]);
if isfield(cambios, 'K'), c.K = cambios.K; end
if isfield(cambios, 'ctrl_cambios')
    for f = fieldnames(cambios.ctrl_cambios)', c.(f{1}) = cambios.ctrl_cambios.(f{1}); end
end
for f = fieldnames(cambios)'
    if any(strcmp(f{1}, {'K', 'ctrl_cambios'})), continue; end
    V.(f{1}) = cambios.(f{1});
end
if isfield(cambios, 'kal'), kk = cambios.kal; if strcmp(est, 'fw5'), kk.rk = 5; end; end
kk.ang0 = V.th0;                 % el Kalman del robot corre desde antes de armar: arranca convergido
V.kal = kk;
c.th_ini = V.th0;                % observador arrancado (convergido), como el Kalman
% offset del acelerometro (sensibilidad): el observador sin acel arranca con ese error
if isfield(cambios, 'th_ini_err'), c.th_ini = c.th_ini + cambios.th_ini_err; V = rmfield(V, 'th_ini_err'); end
V.ctrl = c;
o = simular_balancin(D.cfg, V);
o.par = c; o.tipo = tipo; o.est = est;   % (o.ctrl: senal de diagnostico del bloque)
o.met = metricas_D9(o);
end

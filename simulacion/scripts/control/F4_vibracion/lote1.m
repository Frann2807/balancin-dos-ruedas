raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
cd(raiz); addpath('scripts','scripts/control','scripts/validacion','scripts/sensores', fileparts(mfilename('fullpath')));
config_N = 20; variables_silencio = true; run('variables.m');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20;
K = [-13.5293 -11.6908 -18.0968 -1.26778]*1.669631;
dv = drv; dv.V_bat = 7.97; deg = pi/180;
tic; M = {};
M{end+1} = corrida_f4(D, K, struct('drv', dv), 'base (juego 2,8)');
toc
M{end+1} = corrida_f4(D, K, struct('drv', dv, 'juego_L', 0, 'juego_R', 0), 'juego 0');
M{end+1} = corrida_f4(D, K, struct('drv', dv, 'juego_L', 5.6*deg, 'juego_R', 5.6*deg), 'juego x2');
M{end+1} = corrida_f4(D, K, struct('drv', dv, 'juego_L', 1.4*deg, 'juego_R', 1.4*deg), 'juego /2');
save(fullfile(raiz, 'datos', 'F4', 'procesado', 'F4_vibracion_lote1.mat'), 'M');

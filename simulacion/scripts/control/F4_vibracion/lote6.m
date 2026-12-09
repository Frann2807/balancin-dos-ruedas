% lote6: robustez del candidato LQR v_max 1,0 (J_p +-20 %, V_bat 6,5 V) en Mkc y base
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
cd(raiz); addpath('scripts','scripts/control','scripts/validacion','scripts/sensores', fileparts(mfilename('fullpath')));
config_N = 20; variables_silencio = true; run('variables.m');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20;
Dv = disenar_D9(20, struct('v_max', 1.0)); K = Dv.K_lqr;
dv = drv; dv.V_bat = 7.97; deg = pi/180; M = {};
b = struct('drv', dv);
kc = @(c, k, z) setfield(setfield(c, 'k_c', k), 'c_c', 2*z*sqrt(k*J_m*N^2));
mods = {kc(b, 0.2, 0.25), 'Mkc'; b, 'base'};
for i = 1:2
    for f = [0.8 1.2]
        c = mods{i,1}; c.J_p = f*J_p; M{end+1} = corrida_f4(D, K, c, sprintf('%s v1,0 J_p x%.1f', mods{i,2}, f));
    end
    c = mods{i,1}; c.drv.V_bat = 6.5; M{end+1} = corrida_f4(D, K, c, sprintf('%s v1,0 V_bat 6,5', mods{i,2}));
end
c = mods{1,1}; c.th0 = 15*deg; M{end+1} = corrida_f4(D, K, c, 'Mkc v1,0 th0 15');
c = mods{1,1}; c.th0 = 15*deg; M{end+1} = corrida_f4(D, D.K_lqr, c, 'Mkc actual th0 15');
save(fullfile(raiz, 'datos', 'F4', 'procesado', 'F4_vibracion_lote6.mat'), 'M');

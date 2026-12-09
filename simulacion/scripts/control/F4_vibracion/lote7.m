% lote7: PD + posicion de D9 (y variantes del lazo de angulo) con el observador, en Mkc y base, desde 7 y 15 grados
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
cd(raiz); addpath('scripts','scripts/control','scripts/validacion','scripts/sensores', fileparts(mfilename('fullpath')));
config_N = 20; variables_silencio = true; run('variables.m');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20; vpn = 1.669631;
dv = drv; dv.V_bat = 8.14; deg = pi/180; M = {};
b = struct('drv', dv);
kc = @(c, k, z) setfield(setfield(c, 'k_c', k), 'c_c', 2*z*sqrt(k*J_m*N^2));
disp(['biblioteca: ' which('lib_balancin')]);
mods = {kc(b, 0.2, 0.25), 'Mkc'; b, 'base'};
c = mods{1,1}; c.drv.V_bat = 7.97; M{end+1} = corrida_f4(D, [-13.5293 -11.6908 -18.0968 -1.26778]*vpn, c, 'CONTROL Mkc actual (lote5: 23,6 Hz, pwm 89/53)');
var = {50 60 'PD D9 (wc 50, MF 60)'; 35 60 'PD wc 35 MF 60'; 50 75 'PD wc 50 MF 75'};
for j = 1:size(var, 1)
    pd = D9.pd; pd.wc_in = var{j,1}; pd.mf_in = var{j,2};
    Dp = disenar_D9(20, struct('pd', pd)); m = Dp.m_pd_obs0; K = Dp.K_pd;
    fprintf('DISENO %s: K = %s V; firmware k = %s; margenes obs: %.2f-%.2f, MF %.0f, DM %.1f ms; estable %d\n', var{j,3}, mat2str(K, 5), mat2str(K/vpn, 4), m.gm_bajo, m.gm_alto, m.mf, 1e3*m.dm, m.estable);
    for i = 1:2
        for th0 = [7 15]
            c = mods{i,1}; c.th0 = th0*deg; c.tipo_ = 'pd';
            try
                M{end+1} = corrida_f4(Dp, K, c, sprintf('%s %s th0 %d', mods{i,2}, var{j,3}, th0));
            catch e, fprintf('%s: ERROR %s\n', var{j,3}, e.message); end
        end
    end
end
save(fullfile(raiz, 'datos', 'F4', 'procesado', 'F4_vibracion_lote7.mat'), 'M');

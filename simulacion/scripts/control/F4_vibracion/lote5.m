raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
cd(raiz); addpath('scripts','scripts/control','scripts/validacion','scripts/sensores', fileparts(mfilename('fullpath')));
config_N = 20; variables_silencio = true; run('variables.m');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20;
vpn = 1.669631; K0 = [-13.5293 -11.6908 -18.0968 -1.26778]*vpn;
dv = drv; dv.V_bat = 7.97; deg = pi/180; M = {};
b = struct('drv', dv);
kc = @(c, k, z) setfield(setfield(c, 'k_c', k), 'c_c', 2*z*sqrt(k*J_m*N^2));
mods = {kc(b, 0.2, 0.25), 'Mkc'; b, 'base'; setfield(setfield(b, 'juego_L', 5.6*deg), 'juego_R', 5.6*deg), 'jx2'};
Ks = {K0, 'actual (v_max 1,5)'; 0.7*K0, 'K x0,7'};
for vm = [1.2 1.0 0.85]
    Dv = disenar_D9(20, struct('v_max', vm)); mg = Dv.m_lqr_obs0;
    fprintf('DISENO v_max %.2f: K = %s V; firmware k = %s; margenes obs: %.2f-%.2f, MF %.0f, DM %.1f ms; polos lentos %s\n', vm, mat2str(Dv.K_lqr, 5), mat2str(Dv.K_lqr/vpn, 5), mg.gm_bajo, mg.gm_alto, mg.mf, 1e3*mg.dm, mat2str(sort(abs(log(eig(Dv.Ad - Dv.Bd*Dv.K_lqr))/Dv.Ts)), 3));
    Ks(end+1, :) = {Dv.K_lqr, sprintf('LQR v_max %.2f', vm)};
end
mg = D.m_lqr_obs0; fprintf('DISENO actual: margenes obs %.2f-%.2f MF %.0f DM %.1f ms\n', mg.gm_bajo, mg.gm_alto, mg.mf, 1e3*mg.dm);
fprintf('Cascada Ko = %s\n', mat2str(D.cas.Ko, 5));
for i = 1:size(mods, 1)
    for j = 1:size(Ks, 1)
        M{end+1} = corrida_f4(D, Ks{j,1}, mods{i,1}, [mods{i,2} ': ' Ks{j,2}]);
    end
    c = mods{i,1}; c.tipo_ = 'cas'; M{end+1} = corrida_f4(D, D.cas.Ko, c, [mods{i,2} ': cascada']);
end
save(fullfile(raiz, 'datos', 'F4', 'procesado', 'F4_vibracion_lote5.mat'), 'M');

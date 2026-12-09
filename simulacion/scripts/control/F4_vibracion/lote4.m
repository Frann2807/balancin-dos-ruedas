raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
cd(raiz); addpath('scripts','scripts/control','scripts/validacion','scripts/sensores', fileparts(mfilename('fullpath')));
config_N = 20; variables_silencio = true; run('variables.m');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20;
vpn = 1.669631;
K = [-13.5293 -11.6908 -18.0968 -1.26778]*vpn;
dv = drv; dv.V_bat = 7.97; deg = pi/180; M = {};
b = struct('drv', dv);
kc = @(c, k, z) setfield(setfield(c, 'k_c', k), 'c_c', 2*z*sqrt(k*J_m*N^2));
mk = kc(b, 0.2, 0.25);
% acotar el modelo
c = kc(b, 0.3, 0.25); M{end+1} = corrida_f4(D, K, c, 'k_c 0,3 z 0,25');
c = kc(b, 0.15, 0.25); M{end+1} = corrida_f4(D, K, c, 'k_c 0,15 z 0,25');
c = kc(b, 0.2, 0.5); M{end+1} = corrida_f4(D, K, c, 'k_c 0,2 z 0,5');
c = mk; c.juego_L = 1.4*deg; c.juego_R = 1.4*deg; M{end+1} = corrida_f4(D, K, c, 'k_c 0,2 juego 1,4');
c = mk; c.juego_L = 0; c.juego_R = 0; M{end+1} = corrida_f4(D, K, c, 'k_c 0,2 juego 0');
% cambios de ganancias en el modelo k_c 0,2
M{end+1} = corrida_f4(D, K.*[1 1 1 0.5], mk, 'Mkc: k4 x0,5');
M{end+1} = corrida_f4(D, K.*[1 0.5 1 1], mk, 'Mkc: k2 x0,5');
M{end+1} = corrida_f4(D, K.*[1 0.5 1 0.5], mk, 'Mkc: k2 k4 x0,5');
for vm = [1.0 0.7]
    Dv = disenar_D9(20, struct('v_max', vm)); 
    fprintf('v_max %.1f: K = %s\n', vm, mat2str(Dv.K_lqr, 4));
    M{end+1} = corrida_f4(D, Dv.K_lqr, mk, sprintf('Mkc: LQR v_max %.1f', vm));
end
Ds = disenar_D9(20, struct('s_max', [0.05 0.5 3*deg 3.0])); fprintf('thd_max 3: K = %s\n', mat2str(Ds.K_lqr, 4));
M{end+1} = corrida_f4(D, Ds.K_lqr, mk, 'Mkc: LQR thd_max 3');
save(fullfile(raiz, 'datos', 'F4', 'procesado', 'F4_vibracion_lote4.mat'), 'M');

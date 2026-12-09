function out = simular_balancin(cfg, cambios)
% SIMULAR_BALANCIN  Corre balancin.slx con los parametros de variables.m
% (config_N = cfg) y los cambios del struct "cambios" (cualquier variable
% que use el modelo: juego_L, juego_R, rho_bal, apoyo, th0, thd0, alpha0,
% ent_pwm, t_fin, Ts_banco, R_ext_bal, k_c, c_c, b_piv, drv, ...).
% Devuelve un struct con t y las senales registradas (columnas).
% D8: tambien imu, kal (structs de la seccion 5b), Ts_imu, obs (observador;
% si no se da, se disena con disenar_D8_observador(cfg, Ts_imu, obs_op)).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'modelos'));
addpath(fullfile(raiz, 'scripts', 'sensores'), fullfile(raiz, 'scripts', 'control'));
config_N = cfg; variables_silencio = true; %#ok<NASGU>
run(fullfile(raiz, 'variables.m'));
V = struct();
nombres = {'M_tot', 'M_p', 'l_p', 'J_p', 'J_w', 'r_w', 'g', 'apoyo', 'b_piv', 'th0', 'thd0', ...
    'alpha0', 'juego_L', 'juego_R', 'k_c', 'c_c', 'rho_bal', 'kappa_bal', 'etapa_bal', ...
    'caja20', 'mot', 'drv', 'enc', 'J_extra_bal', 'R_ext_bal', 'N', 'imu', 'kal', ...
    'ctrl', 'ent_emp', ...   % D9: control (ctrl.modo = 0: apagado) y empujon
    'd_w', 'm_w', 'J_z'};    % F4 5/12: rumbo (yaw) en la planta
for k = 1:numel(nombres), V.(nombres{k}) = eval(nombres{k}); end
V.Ts_banco = 0.002; V.t_fin = 1; V.ent_pwm = [0 0 0; 1 0 0];
V.Ts_imu = imu.Ts;
obs_op = struct();
if nargin > 1
    for f = fieldnames(cambios)'
        if strcmp(f{1}, 'obs_op'), obs_op = cambios.obs_op; else, V.(f{1}) = cambios.(f{1}); end
    end
end
if ~isfield(V, 'obs')
    O = disenar_D8_observador(cfg, V.Ts_imu, obs_op);
    V.obs = struct('Ad', O.Ad, 'Bd', O.Bd, 'C', O.C, 'D', O.D, 'M', O.M, ...
        'q_alpha', O.q_alpha, 'r_w', O.r_w);
end
load_system('balancin');
si = Simulink.SimulationInput('balancin');
for f = fieldnames(V)', si = si.setVariable(f{1}, V.(f{1})); end
so = sim(si, 'ShowProgress', 'off');
if ~isempty(so.ErrorMessage), error('balancin: %s', so.ErrorMessage); end
out.V = V;
for s = {'sim_theta', 'sim_theta_d', 'sim_alpha', 'sim_theta_m_L', 'sim_theta_m_R', ...
         'sim_tau_c_L', 'sim_tau_c_R', 'sim_Delta_L', 'sim_Delta_R', 'sim_cuentas_L', 'sim_cuentas_R', ...
         'sim_ax', 'sim_az', 'sim_gy', 'sim_est_theta', 'sim_est_theta_d', 'sim_est_acc', ...
         'sim_est_bias', 'sim_obs', 'sim_x_dd', 'sim_theta_dd', 'sim_pwm', 'sim_ctrl'}
    if ~any(strcmp(so.who, s{1})), continue; end
    ts = so.(s{1});
    yy = squeeze(ts.Data);
    if size(yy, 1) ~= numel(ts.Time), yy = yy.'; end   % senales vectoriales: una fila por instante
    out.(s{1}(5:end)) = struct('t', ts.Time, 'y', yy);
end
end

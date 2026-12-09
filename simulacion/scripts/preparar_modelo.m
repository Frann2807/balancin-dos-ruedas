% PREPARAR_MODELO  Deja en el workspace base todas las variables que usa
% balancin.slx, para abrirlo a mano y recorrerlo sin carteles rojos.
% No hace falta para simular: simular_balancin, simular_D9, validar_F4 y
% probar_escenario pasan las variables solas (Simulink.SimulationInput).
% Uso (desde cualquier carpeta):
%   run('C:\Users\Francisco Miranda\Desktop\ProyectoCyS\simulacion\scripts\preparar_modelo.m')
% Por defecto N = 20 y el control apagado (ctrl.modo de variables.m).
raiz_pm = fullfile(fileparts(mfilename('fullpath')), '..');
cd(raiz_pm);
addpath(fullfile(raiz_pm, 'modelos'), fullfile(raiz_pm, 'scripts'), ...
    fullfile(raiz_pm, 'scripts', 'validacion'), fullfile(raiz_pm, 'scripts', 'control'), ...
    fullfile(raiz_pm, 'scripts', 'sensores'));
if ~exist('config_N', 'var'), config_N = 20; end
variables_silencio = true;
run(fullfile(raiz_pm, 'variables.m'));
% Las mismas que agrega simular_balancin
Ts_banco = 0.002; t_fin = 1; ent_pwm = [0 0 0; 1 0 0];
Ts_imu = imu.Ts;
O_pm = disenar_D8_observador(config_N, Ts_imu, struct());
obs = struct('Ad', O_pm.Ad, 'Bd', O_pm.Bd, 'C', O_pm.C, 'D', O_pm.D, 'M', O_pm.M, ...
    'q_alpha', O_pm.q_alpha, 'r_w', O_pm.r_w);
clear O_pm raiz_pm
open_system('balancin');
fprintf('balancin.slx abierto con las variables de N = %d en el workspace.\n', config_N);

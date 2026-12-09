function abrir_banco(cfg, archivo, lado, capa)
% ABRIR_BANCO  Abre banco_motor_N<cfg>.slx listo para simular un registro.
% Carga en el workspace base los parametros (variables.m, o los de la capa
% identificada si se pide), el PWM medido, t_fin, Ts_banco y la V_bat del
% registro. Despues se puede apretar Run en Simulink.
%
%   abrir_banco(20, 'T3_seq_sinetapa_d1_01.csv')          % variables.m
%   abrir_banco(40, 'T3_seq_conetapa_d1_01.csv', 'L', 'D3') % parametros de D3
if nargin < 3 || isempty(lado), lado = 'L'; end
if nargin < 4, capa = ''; end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'modelos'));
if cfg == 20, config_N = 20; else, config_N = 40; end %#ok<NASGU>
variables_silencio = true; run(fullfile(raiz, 'variables.m'));
if ~isempty(capa)
    r = load(fullfile(raiz, 'datos', 'T3', 'procesado', 'capas', [capa '_resultado.mat']));
    for f = fieldnames(r.par)', eval([f{1} ' = r.par.(f{1});']); end
end
if ~isfile(archivo), archivo = fullfile(raiz, 'datos', 'T3', archivo); end
D = readtable(archivo);
ent_pwm = [D.t_s D.(['u' lado])];
t_fin = D.t_s(end); Ts_banco = 1e-3;
drv.V_bat = vbat_registro(archivo); %#ok<STRNU>
for v = {'drv', 'mot', 'caja20', 'etapa', 'rueda', 'enc', 'carga', 'ent_pwm', 't_fin', 'Ts_banco'}
    assignin('base', v{1}, eval(v{1}));
end
open_system(sprintf('banco_motor_N%d', cfg));
fprintf('banco_motor_N%d abierto con %s (motor %s, V_bat %.2f V)\n', cfg, archivo, lado, drv.V_bat);
end

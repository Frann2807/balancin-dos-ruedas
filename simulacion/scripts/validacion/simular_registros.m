function R = simular_registros(archivos, cfg, lado, par)
% SIMULAR_REGISTROS  Corre banco_motor_N<cfg>.slx con el PWM MEDIDO de cada
% registro en RAM y devuelve medido y simulado sobre la misma grilla.
%
%   R = simular_registros({'...csv'}, 20, 'L')        parametros de variables.m
%   R = simular_registros({'...csv'}, 20, 'L', par)   par.drv, par.mot, ... (los
%                                                     que falten, de variables.m)
% Para cada registro: entrada = columna uL/uR (escalera, como la aplica el
% firmware); drv.V_bat = bateria interpolada a la hora del registro
% (vbat_registro.m). Usa Fast Restart: todos los registros con el mismo
% modelo compilado (rapido para la identificacion).
% Salida R(k): nombre, t, u, th (medido, rad del motor), th_sim, V_bat.
%
% D4 (encoder): con par.encoder = true, th_sim es la salida CUANTIZADA del
% bloque Encoder de la biblioteca (cuentas*2*pi/cuentas_rev, muestreadas al
% periodo del registro), igual que lo que mide el firmware; ademas se
% devuelven R(k).th_cont (posicion continua del motor), R(k).Ts (periodo
% del registro), R(k).c y R(k).c_sim (cuentas medidas y simuladas).
% Sin par.encoder (D1-D3) th_sim es la posicion continua, como antes.

if ischar(archivos) || isstring(archivos), archivos = cellstr(archivos); end
if nargin < 3 || isempty(lado), lado = 'L'; end
if nargin < 4, par = struct(); end
usar_enc = isfield(par, 'encoder') && par.encoder;
if isfield(par, 'encoder'), par = rmfield(par, 'encoder'); end
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(fullfile(raiz, 'modelos'));
if cfg == 20, config_N = 20; else, config_N = 40; end %#ok<NASGU>
variables_silencio = true; run(fullfile(raiz, 'variables.m'));
base = struct('drv', drv, 'mot', mot, 'caja20', caja20, 'etapa', etapa, ...
    'rueda', rueda, 'enc', enc, 'carga', carga); %#ok<NODEF>
for f = fieldnames(par)', base.(f{1}) = par.(f{1}); end
mdl = sprintf('banco_motor_N%d', cfg);
load_system(fullfile(raiz, 'modelos', [mdl '.slx']));

n = numel(archivos);
R = struct('nombre', cell(1, n), 't', [], 'u', [], 'th', [], 'th_sim', [], 'V_bat', [], ...
    'th_cont', [], 'Ts', [], 'c', [], 'c_sim', []);
si = Simulink.SimulationInput.empty;
for k = 1:n
    D = readtable(archivos{k});
    t = D.t_s; u = D.(['u' lado]); p = D.(['p' lado]);
    [~, nom] = fileparts(archivos{k});
    R(k).nombre = nom; R(k).t = t; R(k).u = u;
    R(k).th = (p - p(1)) * 2*pi/base.enc.cuentas_rev;
    R(k).c = p - p(1);
    R(k).Ts = median(diff(t));   % periodo del lazo del registro (1 o 2 ms; jitter < 0,05 ms)
    R(k).V_bat = vbat_registro(archivos{k});
    d = base.drv; d.V_bat = R(k).V_bat;
    s = Simulink.SimulationInput(mdl);
    s = s.setVariable('ent_pwm', [t u]);
    s = s.setVariable('t_fin', t(end));
    s = s.setVariable('Ts_banco', R(k).Ts);   % encoder al periodo del registro (D4)
    s = s.setVariable('drv', d);
    for f = {'mot', 'caja20', 'etapa', 'rueda', 'enc', 'carga'}
        s = s.setVariable(f{1}, base.(f{1}));
    end
    si(k) = s;
end
% Fast Restart exige el mismo periodo de muestreo del encoder en todos
fr = 'on'; if numel(unique(round([R.Ts]*1e5))) > 1, fr = 'off'; end
so = sim(si, 'UseFastRestart', fr, 'ShowProgress', 'off', 'ShowSimulationManager', 'off');
for k = 1:n
    if ~isempty(so(k).ErrorMessage), error('%s: %s', R(k).nombre, so(k).ErrorMessage); end
    ts = so(k).sim_theta_m;
    R(k).th_cont = interp1(ts.Time, squeeze(ts.Data), R(k).t, 'linear', 'extrap');
    R(k).th_sim = R(k).th_cont;
    if usar_enc
        % cuentas del bloque Encoder (ZOH a Ts): la muestra k del registro
        % corresponde a la muestra k del bloque; se lee a mitad del periodo
        % (en el instante exacto del muestreo el registro de Simulink puede
        % tener todavia el valor anterior)
        cs = so(k).sim_cuentas; kk = round(R(k).t/R(k).Ts);
        R(k).c_sim = interp1(cs.Time, squeeze(cs.Data), (kk + 0.5)*R(k).Ts, 'previous', 'extrap');
        R(k).th_sim = R(k).c_sim * 2*pi/base.enc.cuentas_rev;
    end
end
end

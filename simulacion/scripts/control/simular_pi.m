function S = simular_pi(cfg, ref, par)
% SIMULAR_PI  Corre banco_pi_N<cfg>.slx con una referencia de velocidad de
% rueda y devuelve las senales en la grilla del lazo (Ts).
%   S = simular_pi(20, [t r])                 parametros de variables.m
%   S = simular_pi(20, [t r], par)            par.carga, par.pi_vel, par.drv, ...
%                                             (los que falten, de variables.m)
% ref: [t r], escalera (r en rad/s de rueda). par.V_bat (opcional): bateria
% real y vBat del firmware a la vez.
% Salida: t (grilla Ts), r, w (rueda real), w_hat (lo que ve el PI),
% c (cuentas del encoder), pwm, I, i (corriente), Ts.
if nargin < 3, par = struct(); end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'modelos'));
config_N = cfg; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
base = struct('drv', drv, 'mot', mot, 'caja20', caja20, 'etapa', etapa, ...
    'rueda', rueda, 'enc', enc, 'carga', carga, 'pi_vel', pi_vel);
if isfield(par, 'V_bat')
    base.drv.V_bat = par.V_bat; base.pi_vel.V_bat = par.V_bat; par = rmfield(par, 'V_bat');
end
for f = fieldnames(par)'
    if isstruct(par.(f{1}))   % reemplazo campo por campo
        for g = fieldnames(par.(f{1}))', base.(f{1}).(g{1}) = par.(f{1}).(g{1}); end
    else
        base.(f{1}) = par.(f{1});
    end
end
mdl = sprintf('banco_pi_N%d', cfg);
load_system(fullfile(raiz, 'modelos', [mdl '.slx']));
si = Simulink.SimulationInput(mdl);
si = si.setVariable('ent_ref', ref);
si = si.setVariable('t_fin', ref(end, 1));
for f = fieldnames(base)', si = si.setVariable(f{1}, base.(f{1})); end
so = sim(si, 'ShowProgress', 'off', 'ShowSimulationManager', 'off');
if ~isempty(so.ErrorMessage), error(so.ErrorMessage); end
Ts = base.pi_vel.Ts;
t = (0:Ts:ref(end, 1))';
% senales discretas: se leen a mitad del periodo (en el instante del muestreo
% el registro de Simulink puede tener todavia el valor anterior)
g = @(x) interp1(x.Time, squeeze(x.Data), t + Ts/2, 'previous', 'extrap');
gc = @(x) interp1(x.Time, squeeze(x.Data), t, 'linear', 'extrap');
S.t = t; S.Ts = Ts; S.cfg = cfg; S.par = base;
S.r = interp1(ref(:,1), ref(:,2), t, 'previous', 'extrap');
S.w = gc(so.sim_w_rueda); S.w_hat = g(so.sim_w_hat); S.c = round(g(so.sim_cuentas));
S.pwm = g(so.sim_pwm); S.I = g(so.sim_I); S.i = gc(so.sim_i);
end

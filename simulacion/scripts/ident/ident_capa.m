function [par, x, info] = ident_capa(cfg, config, lado, libres, par0, opciones)
% IDENT_CAPA  Ajusta parametros de una capa del accionamiento con lsqnonlin,
% comparando la POSICION del motor medida (encoder) contra la simulada por el
% banco de Simulink (el mismo modelo que despues se valida), en los
% escalones M1 de la configuracion (T3_esc_<config>_d1_*_01.csv).
%
%   libres: {'mot.J', 'mot.tau_c', ...}  campos a ajustar (struct.campo)
%   par0:   struct con las capas ya identificadas (p. ej. par0.mot de D1)
%
% Residuo: (th_sim - th_medido)/(rango del registro), cada 4 muestras, para
% que todos los escalones pesen igual (los lentos son los que muestran la
% friccion; los rapidos, la inercia y k_e). Variables escaladas por su
% valor inicial (o por opciones.escala si el inicial es 0), acotadas >= 0.
if nargin < 5, par0 = struct(); end
if nargin < 6, opciones = struct(); end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'scripts', 'validacion'));
dT3 = fullfile(raiz, 'datos', 'T3');
d = dir(fullfile(dT3, sprintf('T3_esc_%s_d1_*_01.csv', config)));
arch = arrayfun(@(e) fullfile(e.folder, e.name), d, 'UniformOutput', false);
base = cargar_variables(raiz, cfg);
for f = fieldnames(par0)', base.(f{1}) = par0.(f{1}); end

n = numel(libres); x0 = zeros(1, n); esc = zeros(1, n);
for k = 1:n
    x0(k) = leer(base, libres{k});
    if isfield(opciones, 'escala') && opciones.escala(k) > 0, esc(k) = opciones.escala(k);
    else, esc(k) = abs(x0(k)); end
    if esc(k) == 0, error('ident_capa: %s vale 0; dar opciones.escala', libres{k}); end
end
lb = zeros(1, n); ub = inf(1, n);
if isfield(opciones, 'lb'), lb = opciones.lb./esc; end
if isfield(opciones, 'ub'), ub = opciones.ub./esc; end
if isfield(opciones, 'x0'), x0 = opciones.x0; end

mdl = sprintf('banco_motor_N%d', cfg);
load_system(fullfile(raiz, 'modelos', [mdl '.slx']));
set_param(mdl, 'FastRestart', 'on');
limpiar = onCleanup(@() set_param(mdl, 'FastRestart', 'off'));
op = optimoptions('lsqnonlin', 'Display', 'iter', 'MaxIterations', 25, ...
    'FunctionTolerance', 1e-5, 'StepTolerance', 1e-4, 'FiniteDifferenceStepSize', 1e-3);
fprintf('ident_capa %s (%s, motor %s): %d escalones, libres %s\n', config, mdl, lado, numel(arch), strjoin(libres, ', '));
[z, resn, res, ~, out, ~, Jac] = lsqnonlin(@(z) residuo(z.*esc), x0./esc, lb, ub, op);
x = z.*esc;
par = poner(base, libres, x);
% incertidumbre aproximada (1 sigma) a partir del jacobiano y del residuo
m = numel(res); s2 = resn/(m - n);
C = s2*inv(full(Jac'*Jac)); %#ok<MINV>
info.sigma = sqrt(diag(C))'.*esc;
info.corr = C./sqrt(diag(C)*diag(C)');
info.rms = sqrt(resn/m); info.iter = out.iterations; info.libres = libres;
fprintf('Resultado:\n');
for k = 1:n
    fprintf('  %-14s = %11.4g  (+- %.2g, 1 sigma; inicial %.4g)\n', libres{k}, x(k), info.sigma(k), x0(k));
end
fprintf('  residuo rms = %.4f (fraccion del rango de cada registro)\n', info.rms);

    function r = residuo(xv)
        p = poner(base, libres, xv);
        R = simular_registros(arch, cfg, lado, p);
        r = [];
        for j = 1:numel(R)
            i = 1:4:numel(R(j).t);
            rg = max(abs(R(j).th));
            r = [r; (R(j).th_sim(i) - R(j).th(i))/rg]; %#ok<AGROW>
        end
    end
end

function base = cargar_variables(raiz, cfg)
% fuera de la funcion principal: run() no puede crear variables en un
% workspace con funciones anidadas
if cfg == 20, config_N = 20; else, config_N = 40; end %#ok<NASGU>
variables_silencio = true; run(fullfile(raiz, 'variables.m'));
base = struct('drv', drv, 'mot', mot, 'caja20', caja20, 'etapa', etapa, 'rueda', rueda, 'enc', enc);
end

function v = leer(base, nombre)
p = strsplit(nombre, '.'); v = base.(p{1}).(p{2});
end

function base = poner(base, libres, x)
for k = 1:numel(libres)
    p = strsplit(libres{k}, '.'); base.(p{1}).(p{2}) = x(k);
end
% en la capa que se ajusta, sin Stribeck libre la friccion estatica sigue a
% la de Coulomb (las capas ya identificadas no se tocan)
for c = {'mot', 'caja20', 'etapa'}
    if any(strcmp(libres, [c{1} '.tau_c'])) && ~any(strcmp(libres, [c{1} '.tau_s']))
        base.(c{1}).tau_s = base.(c{1}).tau_c;
    end
end
end

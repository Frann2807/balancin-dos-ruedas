function R = validar_M8_limite(lista)
% VALIDAR_M8_LIMITE  Ensayos del limite del PI (1/12 noche) contra la
% prediccion del banco D6 (la misma de limite_encoder_pi.m).
%   validar_M8_limite                         usa datos/M8/M8_noche_ensayos.csv
%   validar_M8_limite('M8_ensayos.csv')       (prueba con los registros de M8)
% Lista (en datos/M8/): archivo, config, vbat_V, piaw, valido, nota y, si
% estan, ts_ms, kpw, kiw y carga ('aire' o 'carrito'). Las que faltan valen
% lo de M8: Ts = 5 ms, ganancias de D6 (variables.m) y aire.
% Se saltean las filas con valido ~= 1 y los archivos que no existen.
% Para cada registro valido:
%  - simulado: simular_pi con la referencia del registro, la V_bat, Kp, Ki,
%    Ts y la carga del ensayo (piaw = 0 no se simula: el banco no tiene llave)
%  - RMSE de w(t) (ventana de 20 ms sobre las cuentas, igual a los dos), en %
%    del rango de la referencia
%  - por escalon (metricas_escalon): subida 10-90 % y sobrepico; el resumen
%    usa solo los escalones que no saturan el PWM en el simulado
%  - ONDULACION en regimen (lo que predice el barrido): en la segunda mitad
%    de cada nivel con r ~= 0, desvio y pico del PWM aplicado y desvio de la
%    w que uso el PI (wL/wR), medido L/R y simulado; y el analitico
%    dPWM = Kp q/(Ts N) 255/V por cuenta
%  - control del firmware: wL/wR = diferencia de cuentas / Ts / N
% Salida: datos/M8/procesado/limite/<lista>_log.txt, _resultado.mat,
% fig_<lista>_ondulacion.png y fig_<lista>_registros.png
if nargin < 1, lista = 'M8_noche_ensayos.csv'; end
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(raiz, 'scripts', 'control'));
dDat = fullfile(raiz, 'datos', 'M8');
dOut = fullfile(dDat, 'procesado', 'limite'); if ~exist(dOut, 'dir'), mkdir(dOut); end
nomL = erase(lista, '.csv');
flog = fullfile(dOut, [nomL '_log.txt']); if isfile(flog), delete(flog); end
diary(flog); diary on
fprintf('\n===== Limite del PI: robot contra el banco D6 (%s, %s) =====\n', lista, char(datetime('now')));
L = readtable(fullfile(dDat, lista), 'TextType', 'string', 'Delimiter', ',');
n = height(L);
if ~ismember('ts_ms', L.Properties.VariableNames), L.ts_ms = 5*ones(n, 1); end
if ~ismember('kpw', L.Properties.VariableNames), L.kpw = NaN(n, 1); end
if ~ismember('kiw', L.Properties.VariableNames), L.kiw = NaN(n, 1); end
if ~ismember('carga', L.Properties.VariableNames), L.carga = repmat("aire", n, 1); end
L.carga(ismissing(L.carga) | L.carga == "") = "aire";
q = 2*pi/28; lados = {'L', 'R'};
R = struct(); res = table();
for e = 1:n
    arch = fullfile(dDat, L.archivo(e));
    if L.valido(e) ~= 1, fprintf('%s: excluido (%s)\n', L.archivo(e), L.nota(e)); continue; end
    if ~isfile(arch), fprintf('%s: no existe todavia, se saltea\n', L.archivo(e)); continue; end
    cfg = L.config(e); V = L.vbat_V(e);
    config_N = cfg; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
    Ts = L.ts_ms(e)/1000;            % despues de variables.m, que define su propio Ts
    Kp = L.kpw(e); Ki = L.kiw(e);
    if isnan(Kp), Kp = pi_vel.Kp; end
    if isnan(Ki), Ki = pi_vel.Ki; end
    Rm = mot.R_a + drv.R; Kw = 1/(mot.k_e*cfg);
    Tm = (mot.J + caja20.J_in + etapa.J_in/20^2*(cfg == 40) + rueda.J/cfg^2)*Rm/(mot.k_t*mot.k_e);
    td = Tm/(Kw*Kp);                               % tau_d equivalente (si Ti = T_m)
    Jc = 0; if L.carga(e) == "carrito", Jc = carga.J_carrito; end
    D = readtable(arch);
    t = D.t_s - D.t_s(1); r = D.ref_rad_s;
    nom = erase(L.archivo(e), '.csv');
    E = struct('archivo', nom, 'cfg', cfg, 'V', V, 'Ts', Ts, 'Kp', Kp, 'Ki', Ki, 'tau_d', td, ...
        'Ti', Kp/Ki, 'piaw', L.piaw(e), 'carga', L.carga(e), 't', t, 'r', r);
    E.dpwm = Kp*q/(Ts*cfg)*255/V;                  % PWM por cuenta de diferencia
    E.Ts_med = median(diff(t));
    % niveles: segunda mitad de cada tramo con r ~= 0
    kk = [1; find(diff(r) ~= 0) + 1; numel(r) + 1];
    niv = {};
    for j = 1:numel(kk) - 1
        if r(kk(j)) == 0, continue; end
        niv{end+1} = round((kk(j) + kk(j+1))/2):kk(j+1) - 1; %#ok<AGROW>
    end
    % --- simulado ---
    if L.piaw(e) == 1
        k = [1; find(diff(r) ~= 0) + 1];
        ref = [t(k), r(k); t(end), r(end)];
        par = struct('V_bat', V, 'pi_vel', struct('Kp', Kp, 'Ki', Ki, 'Ts', Ts), 'carga', struct('J', Jc));
        S = simular_pi(cfg, ref, par);
        E.sim.t = S.t; E.sim.r = S.r; E.sim.pwm = S.pwm; E.sim.w_hat = S.w_hat; E.sim.w_real = S.w;
        E.sim.w = velocidad_ventana(S.t, S.c*q)/cfg;
        E.sim.M = metricas_escalon(S.t, E.sim.w, S.r);
        E.sim.ond = ondulacion(S.t, S.pwm, S.w_hat, t, niv);
        % escalones lineales: el simulado no satura en los primeros 50 ms
        lin = false(1, numel(E.sim.M));
        for j = 1:numel(E.sim.M)
            i0 = find(S.t >= E.sim.M(j).t0, 1);
            lin(j) = all(abs(S.pwm(i0:min(i0 + round(0.05/Ts), end))) < 254.5);
        end
        E.lin = lin;
    end
    % --- medido ---
    for s = 1:2
        p = D.(['p' lados{s}]) - D.(['p' lados{s}])(1);
        w = velocidad_ventana(t, p*q)/cfg;
        wf = [0; diff(p)]*q/Ts/cfg;
        X = struct('w', w, 'pwm', D.(['u' lados{s}]), 'w_hat', D.(['w' lados{s} '_rad_s']));
        X.dfw = max(abs(wf - X.w_hat));
        X.M = metricas_escalon(t, w, r);
        X.ond = ondulacion(t, X.pwm, X.w_hat, t, niv);
        if isfield(E, 'sim')
            ws = interp1(E.sim.t, E.sim.w, t);
            ok = isfinite(w) & isfinite(ws);
            X.rmse = 100*sqrt(mean((w(ok) - ws(ok)).^2))/(max(r) - min(r));
        end
        E.(lados{s}) = X;
    end
    R.(char(nom)) = E;
    % --- log ---
    fprintf('\n--- %s: N = %d, %s, V_bat %.2f V, Ts %g ms (medido %.2f), Kp %.3g, Ki %.3g (Ti %.1f ms, tau_d eq. %.1f ms), piaw %d ---\n', ...
        nom, cfg, E.carga, V, 1e3*Ts, 1e3*E.Ts_med, Kp, Ki, 1e3*E.Ti, 1e3*td, E.piaw);
    fprintf('control firmware: max |w_fw - diff(p)| = %.3g (L), %.3g (R) rad/s\n', E.L.dfw, E.R.dfw);
    fprintf('analitico: 1 cuenta de diferencia = %.2f rad/s de rueda = %.1f de PWM\n', q/(Ts*cfg), E.dpwm);
    o = [E.L.ond; E.R.ond];
    sim_o = struct('pwm_std', NaN, 'pwm_pico', NaN, 'w_hat_std', NaN, 'sat', NaN);
    if isfield(E, 'sim'), sim_o = E.sim.ond; end
    fprintf('ondulacion en regimen      %10s %10s %10s\n', 'L', 'R', 'banco');
    fprintf('  desvio del PWM           %10.1f %10.1f %10.1f\n', o(1).pwm_std, o(2).pwm_std, sim_o.pwm_std);
    fprintf('  pico |PWM - media|       %10.0f %10.0f %10.0f\n', o(1).pwm_pico, o(2).pwm_pico, sim_o.pwm_pico);
    fprintf('  PWM saturado [%%]         %10.1f %10.1f %10.1f\n', 100*o(1).sat, 100*o(2).sat, 100*sim_o.sat);
    fprintf('  desvio de w_hat [rad/s]  %10.2f %10.2f %10.2f\n', o(1).w_hat_std, o(2).w_hat_std, sim_o.w_hat_std);
    trm = NaN(1, 3); mpm = NaN(1, 3);
    if isfield(E, 'sim')
        fprintf('RMSE de w(t) contra el banco (%% del rango %g rad/s): L %.2f %%, R %.2f %%\n', ...
            max(r) - min(r), E.L.rmse, E.R.rmse);
        fprintf('%-14s %4s | %-21s | %-21s\n', 'escalon', 'lin', 'tr ms L / R / sim', 'Mp %  L / R / sim');
        for j = 1:numel(E.L.M)
            a = E.L.M(j); b = E.R.M(j); c = E.sim.M(j);
            fprintf('%5.1f -> %5.1f %4d | %5.0f / %5.0f / %5.0f | %5.1f / %5.1f / %5.1f\n', a.r0, a.r1, E.lin(j), ...
                1e3*a.tr, 1e3*b.tr, 1e3*c.tr, a.Mp, b.Mp, c.Mp);
        end
        j = find(E.lin);
        trm = 1e3*[mean([E.L.M(j).tr], 'omitnan'), mean([E.R.M(j).tr], 'omitnan'), mean([E.sim.M(j).tr], 'omitnan')];
        mpm = [mean([E.L.M(j).Mp]), mean([E.R.M(j).Mp]), mean([E.sim.M(j).Mp])];
        fprintf('promedio de los escalones lineales: tr %.0f / %.0f / %.0f ms; Mp %.1f / %.1f / %.1f %%\n', trm, mpm);
    end
    rm = [NaN NaN]; if isfield(E.L, 'rmse'), rm = [E.L.rmse E.R.rmse]; end
    res = [res; table(nom, cfg, E.carga, V, 1e3*Ts, Kp, Ki, 1e3*td, E.piaw, E.dpwm, ...
        o(1).pwm_std, o(2).pwm_std, sim_o.pwm_std, o(1).pwm_pico, o(2).pwm_pico, sim_o.pwm_pico, ...
        o(1).w_hat_std, o(2).w_hat_std, sim_o.w_hat_std, trm(1), trm(2), trm(3), mpm(1), mpm(2), mpm(3), rm(1), rm(2), ...
        'VariableNames', {'archivo', 'N', 'carga', 'V', 'Ts_ms', 'Kp', 'Ki', 'tau_d_ms', 'piaw', 'dpwm', ...
        'pwm_std_L', 'pwm_std_R', 'pwm_std_sim', 'pwm_pico_L', 'pwm_pico_R', 'pwm_pico_sim', ...
        'what_std_L', 'what_std_R', 'what_std_sim', 'tr_L', 'tr_R', 'tr_sim', 'Mp_L', 'Mp_R', 'Mp_sim', ...
        'rmse_L', 'rmse_R'})]; %#ok<AGROW>
end
if isempty(res), fprintf('\nNo hay registros validos en %s.\n', lista); diary off; return; end
fprintf('\n=== Resumen (%s) ===\n', lista);
disp(res(:, {'archivo', 'Ts_ms', 'tau_d_ms', 'dpwm', 'pwm_std_L', 'pwm_std_R', 'pwm_std_sim', ...
    'what_std_L', 'what_std_R', 'what_std_sim', 'tr_L', 'tr_R', 'tr_sim', 'Mp_L', 'Mp_R', 'Mp_sim', 'rmse_L', 'rmse_R'}));
save(fullfile(dOut, [nomL '_resultado.mat']), 'R', 'res');

%% figura 1: ondulacion y subida, medido contra predicho
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 18 8]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Limite del PI: medido contra el banco D6 (%s)', strrep(nomL, '_', '\_')), 'FontSize', 9);
ax = nexttile; hold on; grid on
plot(res.pwm_std_sim, res.pwm_std_L, 'o', res.pwm_std_sim, res.pwm_std_R, 's');
text(res.pwm_std_sim, res.pwm_std_L, "  " + string(round(res.tau_d_ms, 1)) + " ms, Ts " + string(res.Ts_ms), 'FontSize', 6);
mx = max([res.pwm_std_sim; res.pwm_std_L; res.pwm_std_R; 1])*1.15; plot([0 mx], [0 mx], 'k:');
xlabel('desvio del PWM, banco'); ylabel('desvio del PWM, medido'); legend('L', 'R', '1:1', 'Location', 'northwest');
ax2 = nexttile; hold on; grid on
plot(res.tr_sim, res.tr_L, 'o', res.tr_sim, res.tr_R, 's');
mx = max([res.tr_sim; res.tr_L; res.tr_R; 1])*1.15; plot([0 mx], [0 mx], 'k:');
xlabel('subida 10-90 %, banco [ms]'); ylabel('subida 10-90 %, medido [ms]'); legend('L', 'R', '1:1', 'Location', 'northwest');
exportgraphics(f, fullfile(dOut, ['fig_' nomL '_ondulacion.png']), 'Resolution', 150);
close(f);

%% figura 2: cada registro (velocidad y PWM)
nn = fieldnames(R);
f = figure('Visible', 'off', 'Position', [50 50 1100 260*numel(nn)]);
tl = tiledlayout(f, numel(nn), 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for i = 1:numel(nn)
    E = R.(nn{i});
    ax = nexttile; hold on; grid on
    stairs(E.t, E.r, 'k:'); plot(E.t, E.L.w); plot(E.t, E.R.w);
    if isfield(E, 'sim'), plot(E.sim.t, E.sim.w, 'k'); end
    ylabel('\omega_r [rad/s]');
    title(sprintf('%s: T_s %g ms, \\tau_d eq. %.1f ms', strrep(nn{i}, '_', '\_'), 1e3*E.Ts, 1e3*E.tau_d), 'FontSize', 8);
    ax = nexttile; hold on; grid on
    stairs(E.t, E.L.pwm, 'DisplayName', 'L'); stairs(E.t, E.R.pwm, 'DisplayName', 'R');
    if isfield(E, 'sim'), stairs(E.sim.t, E.sim.pwm, 'k', 'DisplayName', 'banco'); end
    % regimen del segundo nivel (segunda mitad del tramo)
    k = find(diff(E.r) ~= 0, 2);
    if numel(k) == 2, d = E.t(k(2) + 1) - E.t(k(1) + 1); xlim(E.t(k(2) + 1) - [d/2 0]); end
    ylabel('PWM'); legend('Location', 'eastoutside', 'FontSize', 7);
end
exportgraphics(f, fullfile(dOut, ['fig_' nomL '_registros.png']), 'Resolution', 120);
close(f);
diary off
end

function o = ondulacion(t, pwm, w_hat, tg, niv)
% desvio y pico del PWM y desvio de w_hat en los tramos niv (indices de tg),
% promedio de los tramos; t es la grilla de pwm/w_hat (puede diferir de tg)
s = []; p = []; sw = []; sat = [];
for j = 1:numel(niv)
    m = t >= tg(niv{j}(1)) & t <= tg(niv{j}(end));
    if nnz(m) < 5, continue; end
    s(end+1) = std(pwm(m)); p(end+1) = max(abs(pwm(m) - mean(pwm(m)))); %#ok<AGROW>
    sw(end+1) = std(w_hat(m)); sat(end+1) = mean(abs(pwm(m)) >= 254.5); %#ok<AGROW>
end
o = struct('pwm_std', mean(s), 'pwm_pico', max(p), 'w_hat_std', mean(sw), 'sat', mean(sat));
end

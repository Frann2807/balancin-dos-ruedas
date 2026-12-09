%% validar_M8.m - M8: PI de velocidad en el robot contra la prediccion de D6
% Para cada registro valido de datos/M8/M8_ensayos.csv (columna valido = 1):
%  - medido: w = velocidad_ventana (20 ms) sobre las cuentas pL/pR, / N
%  - simulado: banco_pi_N<cfg>.slx (simular_pi) con la MISMA referencia del
%    registro y la V_bat del ensayo; mismo estimador sobre las cuentas
%  - metricas por escalon (metricas_escalon) y RMSE de w(t) en toda la
%    escalera, en % del rango de la referencia
%  - control del firmware: wL/wR del registro = diferencia de cuentas / Ts / N
% El banco no tiene llave para apagar el anti-windup: los registros con
% piaw = 0 se comparan solo contra los medidos con piaw = 1.
% Salida: datos/M8/procesado/ (log, .mat, figuras).
% Correr desde simulacion/:  addpath('scripts/validacion','scripts/control'); validar_M8
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(raiz, 'scripts', 'control'));
dDat = fullfile(raiz, 'datos', 'M8');
dOut = fullfile(dDat, 'procesado'); if ~exist(dOut, 'dir'), mkdir(dOut); end
diary(fullfile(dOut, 'M8_log.txt')); diary on
fprintf('\n===== M8: PI de velocidad, robot contra D6 (%s) =====\n', char(datetime('now')));
L = readtable(fullfile(dDat, 'M8_ensayos.csv'), 'TextType', 'string');
R = struct(); lados = {'L', 'R'};
for e = 1:height(L)
    if L.valido(e) ~= 1, fprintf('%s: excluido (%s)\n', L.archivo(e), L.nota(e)); continue; end
    D = readtable(fullfile(dDat, L.archivo(e)));
    cfg = L.config(e); V = L.vbat_V(e);
    t = D.t_s; r = D.ref_rad_s; Ts = median(diff(t));
    q = 2*pi/28;
    nom = erase(L.archivo(e), '.csv');
    E = struct('archivo', nom, 'cfg', cfg, 'V', V, 'piaw', L.piaw(e), 't', t, 'r', r);
    % referencia del registro como escalera [t r] para el banco
    k = [1; find(diff(r) ~= 0) + 1];
    ref = [t(k) - t(1), r(k); t(end) - t(1), r(end)];
    if L.piaw(e) == 1
        S = simular_pi(cfg, ref, struct('V_bat', V));
        E.sim.t = S.t; E.sim.r = S.r;
        E.sim.w = velocidad_ventana(S.t, S.c*q)/cfg; E.sim.pwm = S.pwm;
        E.sim.M = metricas_escalon(S.t, E.sim.w, S.r);
    end
    for s = 1:2
        p = D.(['p' lados{s}]) - D.(['p' lados{s}])(1);
        w = velocidad_ventana(t, p*q)/cfg;
        % control del firmware: su w (diferencia de un ciclo, Ts nominal)
        wf = [0; diff(p)]*q/0.005/cfg;
        dfw = max(abs(wf - D.(['w' lados{s} '_rad_s'])));
        M = metricas_escalon(t - t(1), w, r);
        X = struct('w', w, 'pwm', D.(['u' lados{s}]), 'M', M, 'dfw', dfw);
        if L.piaw(e) == 1
            ws = interp1(E.sim.t, E.sim.w, t - t(1));
            ok = isfinite(w) & isfinite(ws);
            X.rmse = 100*sqrt(mean((w(ok) - ws(ok)).^2))/(max(r) - min(r));
        end
        E.(lados{s}) = X;
    end
    R.(char(nom)) = E;
    fprintf('\n--- %s (N = %d, V_bat = %.2f V, piaw = %d, Ts medido %.2f ms) ---\n', ...
        nom, cfg, V, L.piaw(e), 1000*Ts);
    fprintf('control firmware: max |w_fw - diff(p)| = %.3g (L), %.3g (R) rad/s\n', E.L.dfw, E.R.dfw);
    if isfield(E.L, 'rmse')
        fprintf('RMSE de w(t) contra el banco (%% del rango %g rad/s): L %.2f %%, R %.2f %%\n', ...
            max(r) - min(r), E.L.rmse, E.R.rmse);
    end
    fprintf('%-14s | %-21s | %-21s | %-21s | %-17s\n', 'escalon', 'Mp %  L / R / sim', ...
        'ts5%% ms L / R / sim', 'tr ms L / R / sim', 'ess L / R');
    for j = 1:numel(E.L.M)
        a = E.L.M(j); b = E.R.M(j);
        if isfield(E, 'sim'), c = E.sim.M(j); else, c = struct('Mp', NaN, 'ts', NaN, 'tr', NaN); end
        fprintf('%5.1f -> %5.1f | %5.1f / %5.1f / %5.1f | %5.0f / %5.0f / %5.0f | %5.0f / %5.0f / %5.0f | %6.2f / %6.2f\n', ...
            a.r0, a.r1, a.Mp, b.Mp, c.Mp, 1000*a.ts, 1000*b.ts, 1000*c.ts, ...
            1000*a.tr, 1000*b.tr, 1000*c.tr, a.ess, b.ess);
    end
end
save(fullfile(dOut, 'M8_resultado.mat'), 'R');

% figura: el registro con anti-windup (02) y el de sin anti-windup.
% (el 01 quedo excluido: la rueda rozo el suelo; el 03 repite el 02)
nn = {'M8_N20_aire_02', 'M8_N20_aire_sinaw_01'};
f = figure('Visible', 'off', 'Position', [50 50 1100 300*numel(nn)]);
for i = 1:numel(nn)
    E = R.(nn{i}); tt = E.t - E.t(1);
    subplot(numel(nn), 1, i); hold on; grid on
    stairs(tt, E.r, 'k:', 'DisplayName', 'referencia');
    plot(tt, E.L.w, 'DisplayName', 'medido L'); plot(tt, E.R.w, 'DisplayName', 'medido R');
    if isfield(E, 'sim'), plot(E.sim.t, E.sim.w, 'k', 'LineWidth', 1, 'DisplayName', 'banco D6'); end
    title(sprintf('%s (piaw = %d)', strrep(nn{i}, '_', '\_'), E.piaw));
    ylabel('\omega_{rueda} [rad/s]'); legend('Location', 'eastoutside');
end
xlabel('t [s]');
exportgraphics(f, fullfile(dOut, 'fig_M8_seguimiento.png'), 'Resolution', 150);

% zoom en la inversion saturada -30 -> 30: con y sin anti-windup
f2 = figure('Visible', 'off', 'Position', [50 50 900 600]);
for s = 1:2
    subplot(2, 1, s); hold on; grid on
    for i = 1:numel(nn)
        E = R.(nn{i}); tt = E.t - E.t(1);
        plot(tt, E.(lados{s}).w, 'DisplayName', sprintf('%s (piaw %d)', strrep(nn{i}, '_', '\_'), E.piaw));
    end
    E = R.(nn{1}); stairs(E.t - E.t(1), E.r, 'k:', 'DisplayName', 'referencia');
    if isfield(E, 'sim'), plot(E.sim.t, E.sim.w, 'k', 'DisplayName', 'banco D6'); end
    xlim([4.4 5.3]); ylabel(sprintf('\\omega %s [rad/s]', lados{s})); legend('Location', 'southeast');
end
xlabel('t [s]');
exportgraphics(f2, fullfile(dOut, 'fig_M8_inversion.png'), 'Resolution', 150);
diary off

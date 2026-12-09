%% limite_encoder_alternativa.m - D6: estimador M/T frente a la diferencia de cuentas
% La diferencia de cuentas por ciclo (firmware) tiene una resolucion de
% q/(Ts N). El estimador M/T divide las cuentas del ciclo por el tiempo
% exacto entre el ultimo flanco de este ciclo y el del anterior (micros() en
% la interrupcion): la cuantizacion pasa a ser la del reloj (1 us) y queda el
% error por flancos no uniformes (D4: ~15 % del ancho de una cuenta).
% Se usa sim_pi_rapido.m (motor simplificado en MATLAB), que primero se
% contrasta con el banco D6 (simular_pi) para el estimador del firmware.
% Salidas: datos/T3/procesado/capas/limite_encoder/ (alternativa_log.txt,
% alternativa.mat, fig_alternativa_N20.png/.pdf).
% Correr desde simulacion/:  addpath('scripts/control'); limite_encoder_alternativa
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui);
dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas', 'limite_encoder');
if ~exist(dOut, 'dir'), mkdir(dOut); end
flog = fullfile(dOut, 'alternativa_log.txt'); if isfile(flog), delete(flog); end
diary(flog); diary on
fprintf('\n===== D6: estimador M/T frente a la diferencia de cuentas (%s) =====\n', char(datetime('now')));
V = 7.5; Nc = 20;
config_N = Nc; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
Rm = mot.R_a + drv.R; Kw = 1/(mot.k_e*Nc);
Tm = (mot.J + caja20.J_in + rueda.J/Nc^2)*Rm/(mot.k_t*mot.k_e);
ref = [0 0; 0.05 30; 0.6 45; 1.1 45];
gan = @(td) deal(Tm/(Kw*td), Tm/(Kw*td)/Tm);

%% 1) contraste con el banco D6 (estimador del firmware, flancos uniformes)
fprintf('\n1) sim_pi_rapido (dif) contra el banco D6, N = 20, aire\n');
fprintf('%5s %6s | %-24s | %-24s | %-24s\n', 'Ts', 'tau_d', 'desvio PWM banco/rapido', ...
    'desvio w banco/rapido', 'tau63 [ms] banco/rapido');
for cs = [5 10; 5 5; 2 10; 1 20]'
    Ts = cs(1)*1e-3; td = cs(2)*1e-3; [Kp, Ki] = gan(td);
    S = simular_pi(Nc, ref, struct('V_bat', V, 'pi_vel', struct('Kp', Kp, 'Ki', Ki, 'Ts', Ts)));
    mb = metricas_limite(S.t, S.w, S.w_hat, S.pwm, ref);
    Q = sim_pi_rapido(struct('Nc', Nc, 'Ts', Ts, 'Kp', Kp, 'Ki', Ki, 'V', V, 'ref', ref, 'est', 'dif'));
    mr = metricas_limite(Q.t, Q.w, Q.w_hat, Q.pwm, ref);
    fprintf('%3g ms %4g ms | %10.1f / %-11.1f | %10.3f / %-11.3f | %10.1f / %-11.1f\n', 1e3*Ts, 1e3*td, ...
        mb.pwm_std, mr.pwm_std, mb.w_std, mr.w_std, 1e3*mb.tau63, 1e3*mr.tau63);
end

%% 2) barrido: dif y M/T, flancos uniformes y no uniformes (15 %)
Ts_v = [5 2 1]*1e-3; tau_v = [40 30 20 15 10 7 5 4 3 2]*1e-3;
casos = {'dif', 0; 'dif', 0.15; 'mt', 0; 'mt', 0.15};
A = table();
for Ts = Ts_v
    for td = tau_v
        [Kp, Ki] = gan(td);
        for cz = 1:size(casos, 1)
            Q = sim_pi_rapido(struct('Nc', Nc, 'Ts', Ts, 'Kp', Kp, 'Ki', Ki, 'V', V, 'ref', ref, ...
                'est', casos{cz, 1}, 'nouni', casos{cz, 2}));
            m = metricas_limite(Q.t, Q.w, Q.w_hat, Q.pwm, ref);
            A = [A; table(Ts, td, casos(cz, 1), casos{cz, 2}, m.pwm_std, m.pwm_pico, m.sat_reg, ...
                m.w_std, m.w_hat_std, m.tau63, m.Mp, 'VariableNames', {'Ts', 'tau_d', 'est', 'nouni', ...
                'pwm_std', 'pwm_pico', 'sat_reg', 'w_std', 'w_hat_std', 'tau63', 'Mp'})]; %#ok<AGROW>
        end
    end
end
save(fullfile(dOut, 'alternativa.mat'), 'A', 'casos', 'V', 'ref');
fprintf('\n2) Desvio del PWM en regimen [cuentas] (N = 20, aire). Columnas: dif, dif no unif., M/T, M/T no unif.\n');
for Ts = Ts_v
    fprintf('Ts = %g ms\n', 1e3*Ts);
    for td = tau_v
        x = A(A.Ts == Ts & A.tau_d == td, :);
        fprintf('  tau_d %2g ms: PWM %6.1f %6.1f %6.1f %6.1f | w real %6.3f %6.3f %6.3f %6.3f rad/s | sat %3.0f %3.0f %3.0f %3.0f %%\n', ...
            1e3*td, x.pwm_std, x.w_std, 100*x.sat_reg);
    end
end

%% figura
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 18 8]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Diferencia de cuentas (firmware) frente a M/T, N = 20, aire (sim\_pi\_rapido)', 'FontSize', 9);
est = {'-o', '--s', ':^'}; colz = [0.85 0.2 0.1; 0.95 0.6 0.4; 0.1 0.45 0.85; 0.5 0.75 0.95];
nom = {'dif.', 'dif., flancos 15 %', 'M/T', 'M/T, flancos 15 %'};
for p = 1:2
    ax = nexttile; hold(ax, 'on'); grid(ax, 'on'); set(ax, 'XScale', 'log', 'YScale', 'log');
    for s = 1:3
        for cz = 1:4
            x = A(A.Ts == Ts_v(s) & strcmp(A.est, casos{cz, 1}) & A.nouni == casos{cz, 2}, :);
            y = x.pwm_std; if p == 2, y = x.w_std; end
            plot(ax, 1e3*x.tau_d, y, est{s}, 'Color', colz(cz, :), 'MarkerSize', 4, ...
                'DisplayName', sprintf('%s, T_s %g ms', nom{cz}, 1e3*Ts_v(s)));
        end
    end
    xlabel(ax, '\tau_d pedida [ms]'); xline(ax, 10, 'k--', 'D6'); xlim(ax, [1.8 45]);
    if p == 1, ylabel(ax, 'desvio del PWM en regimen'); yline(ax, 25.5, 'k:', '10 % de 255');
    else, ylabel(ax, 'desvio de \omega_{rueda} real [rad/s]'); legend(ax, 'Location', 'eastoutside', 'FontSize', 6); end
end
exportgraphics(f, fullfile(dOut, 'fig_alternativa_N20.png'), 'Resolution', 200);
exportgraphics(f, fullfile(dOut, 'fig_alternativa_N20.pdf'), 'ContentType', 'vector');
close(f);
diary off

%% verificar_D5_carga.m - Capa D5: carga en la rueda (verificacion, SIN validar)
% M5 (carrito con patin) esta postergado: no hay datos para validar la carga.
% Este script solo VERIFICA que el banco implementa lo que dice el modelo:
%   1) carrito: J = M r_w^2/2 por motor, sumada a la rueda y reflejada al
%      motor. Con el motor lineal T_m es proporcional a la inercia total, asi
%      que T_m(carrito)/T_m(aire) tiene que ser J_t(carrito)/J_t(aire).
%   2) puerto de par (D7): un par constante tau en la rueda baja la velocidad
%      de regimen del motor en dw = (tau/N) R/(k_t k_e) (motor lineal), con
%      el signo de un par que frena cuando tau > 0.
% Escalones de PWM 100 y 200 (V_bat 7,5 V) en banco_motor_N20/N40.
% Correr desde la raiz:  addpath('simulacion/scripts/validacion'); verificar_D5_carga
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(raiz, 'modelos'));
dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas');
diary(fullfile(dOut, 'D5_log.txt')); diary on
fprintf('\n===== D5: carga (%s) =====\n', char(datetime('now')));
t = (0:1e-3:0.6)';
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 17 12]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'D5: carga en la rueda (banco D1-D4; carrito sin validar, M5 postergado)');
for cfg = [20 40]
    config_N = cfg; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
    drv.V_bat = 7.5; R = mot.R_a + drv.R;
    J0 = mot.J + caja20.J_in + (cfg == 40)*etapa.J_in/20^2;
    fprintf('\nN = %d: M = %.1f g, r_w = %.2f mm -> carga.J_carrito = %.3g kg m2 por motor (rueda.J = %.3g)\n', ...
        cfg, 1e3*M_tot, 1e3*r_w, carga.J_carrito, rueda.J);
    fprintf('  al motor: rotor+cajas %.3g, rueda %.3g, carrito %.3g kg m2 (+%.0f %% sobre el aire)\n', ...
        J0, rueda.J/cfg^2, carga.J_carrito/cfg^2, 100*carga.J_carrito/cfg^2/(J0 + rueda.J/cfg^2));
    mdl = sprintf('banco_motor_N%d', cfg); load_system(mdl);
    nexttile; hold on; hl = gobjects(0); col = lines(2);
    for pwm = [100 200]
        u = pwm*ones(size(t)); u(1:50) = 0;
        res = zeros(1, 3);
        for c = 1:3      % 1 aire, 2 carrito, 3 aire con par en la rueda
            cg = carga; cg.J = 0; cg.tau = 0;
            if c == 2, cg.J = carga.J_carrito; end
            if c == 3, cg.tau = 2e-3*cfg/20; end     % [N m] en la rueda (~10 % del par de arranque)
            si = Simulink.SimulationInput(mdl);
            vars = struct('ent_pwm', [t u], 't_fin', t(end), 'Ts_banco', 1e-3, 'drv', drv, 'mot', mot, ...
                'caja20', caja20, 'etapa', etapa, 'rueda', rueda, 'enc', enc, 'carga', cg);
            for v = fieldnames(vars)', si = si.setVariable(v{1}, vars.(v{1})); end
            so = sim(si, 'ShowProgress', 'off', 'ShowSimulationManager', 'off');
            th = interp1(so.sim_theta_m.Time, squeeze(so.sim_theta_m.Data), t);
            [T, wss] = tm_escalon(t, th, u);
            res(c, :) = [T, wss, cg.tau]; %#ok<SAGROW>
            w = velocidad_ventana(t, th, 0.004)/cfg;
            est = {'-', '--'};
            if c < 3, hl(end+1) = plot(1e3*t, w, est{c}, 'Color', col(1 + (pwm == 200), :)); end %#ok<SAGROW>
        end
        Jt_a = J0 + rueda.J/cfg^2; Jt_c = Jt_a + carga.J_carrito/cfg^2;
        dw_teo = -(res(3, 3)/cfg)*R/(mot.k_t*mot.k_e);
        fprintf('  PWM %d: T_m aire %.1f ms, carrito %.1f ms; cociente %.3f (inercias %.3f)\n', ...
            pwm, 1e3*res(1, 1), 1e3*res(2, 1), res(2, 1)/res(1, 1), Jt_c/Jt_a);
        fprintf('          par %.1e N m en la rueda: w_ss %.1f -> %.1f rad/s del motor (dw %.1f; lineal %.1f)\n', ...
            res(3, 3), res(1, 2), res(3, 2), res(3, 2) - res(1, 2), dw_teo);
        fprintf('          velocidad lineal del carrito en regimen: %.2f m/s\n', res(2, 2)/cfg*r_w);
    end
    grid on; xlabel('t [ms]'); ylabel('\omega_r [rad/s]');
    legend(hl, {'PWM 100 aire', 'PWM 100 carrito', 'PWM 200 aire', 'PWM 200 carrito'}, 'Location', 'southeast', 'FontSize', 7);
    title(sprintf('N = %d: escalones de PWM', cfg));
    nexttile;
    b = [J0, rueda.J/cfg^2, carga.J_carrito/cfg^2]*1e9;
    hb = bar(categorical({'aire', 'carrito'}), [b(1:2) 0; b], 'stacked'); ylabel('J al motor [10^{-9} kg m^2]');
    legend(hb, {'rotor + cajas', 'rueda', 'masa del robot'}, 'Location', 'northwest', 'FontSize', 7);
    title(sprintf('N = %d: inercia vista por el motor', cfg)); grid on;
end
exportgraphics(f, fullfile(dOut, 'fig_D5_carga.png'));
close(f);
diary off

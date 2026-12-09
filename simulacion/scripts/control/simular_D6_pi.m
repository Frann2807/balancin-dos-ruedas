%% simular_D6_pi.m - D6: verificacion no lineal del PI y prediccion de M8
% Corre banco_pi_N20/N40.slx (planta D1-D5 completa: friccion con Stribeck,
% saturacion, PWM entero, encoder de 28 cuentas, anti-windup) con la
% secuencia de referencias del protocolo M8 (anexo),
% en el aire (lo que se ensaya en M8) y con el carrito (D5, sin validar).
% Metricas por escalon (metricas_escalon.m) sobre:
%   - w real de la rueda (lo que el modelo sabe)
%   - w "medible": velocidad_ventana (20 ms) sobre las cuentas / N, el mismo
%     estimador que se va a aplicar a los registros de M8
% Deja la prediccion de M8 en datos/T3/procesado/capas/D6_prediccion_M8.mat
% Correr desde la raiz:  addpath('simulacion/scripts/control'); simular_D6_pi
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(raiz, 'scripts', 'validacion'));
dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas');
diary(fullfile(dOut, 'D6_simulacion_log.txt')); diary on
fprintf('\n===== D6: PI en el banco no lineal (%s) =====\n', char(datetime('now')));
V = 7.5;                     % [V] bateria (y vBat del firmware)
Tniv = 0.5;                  % [s] duracion de cada nivel
% escalones de 15 rad/s (N20) sin saturar el PWM (prueba lineal), cruce por
% cero, y una inversion -30 -> 30 que satura (prueba del anti-windup)
prot.N20 = [0 15 30 45 30 15 0 -15 -30 30 0];   % [rad/s de rueda]
prot.N40 = prot.N20/2;                   % mismas velocidades del motor
P = struct();
for cfg = [20 40]
    niv = prot.(sprintf('N%d', cfg));
    ref = [(0:numel(niv)-1)'*Tniv, niv'; numel(niv)*Tniv, niv(end)];
    for cg = {'aire', 'carrito'}
        par = struct('V_bat', V);
        if strcmp(cg{1}, 'carrito')
            config_N = cfg; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
            par.carga = struct('J', carga.J_carrito);
        end
        S = simular_pi(cfg, ref, par);
        q = 2*pi/S.par.enc.cuentas_rev;
        S.w_med = velocidad_ventana(S.t, S.c*q)/cfg;            % "medible" en M8
        S.Mr = metricas_escalon(S.t, S.w, S.r);
        S.Mm = metricas_escalon(S.t, S.w_med, S.r);
        S.sat = mean(abs(S.pwm) >= 255);
        P.(sprintf('N%d_%s', cfg, cg{1})) = S;
        fprintf('\nN = %d, %s (V_bat %.1f V, Kp %.3g, Ki %.3g, Ts %.0f ms); PWM saturado %.0f %% del tiempo\n', ...
            cfg, cg{1}, V, S.par.pi_vel.Kp, S.par.pi_vel.Ki, 1e3*S.Ts, 100*S.sat);
        fprintf('%9s %6s %6s | %7s %7s %7s %7s | %7s %7s %7s | %s\n', 'escalon', 't0', 'satura', ...
            'Mp[%]', 'tr[ms]', 'ts5[ms]', 'ess', 'Mp_med', 'tr_med', 'ts_med', 'r/s de rueda');
        for j = 1:numel(S.Mr)
            a = S.Mr(j); b = S.Mm(j);
            i0 = find(S.t >= a.t0, 1); sat = any(abs(S.pwm(i0:min(i0 + 20, end))) >= 255);
            fprintf('%4g->%-4g %6.2f %6d | %7.1f %7.0f %7.0f %7.2f | %7.1f %7.0f %7.0f\n', a.r0, a.r1, a.t0, sat, ...
                a.Mp, 1e3*a.tr, 1e3*a.ts, a.ess, b.Mp, 1e3*b.tr, 1e3*b.ts);
        end
        % ondulacion en regimen por la cuantizacion (ultimo 50 % de cada tramo con r ~= 0)
        k = [find(diff(S.r) ~= 0) + 1; numel(S.r) + 1]; rip = []; ripp = [];
        for j = 1:numel(k) - 1
            m = round((k(j) + k(j+1))/2):k(j+1) - 1;
            if S.r(k(j)) == 0, continue; end
            rip(end+1) = std(S.w(m)); ripp(end+1) = std(S.pwm(m)); %#ok<SAGROW>
        end
        fprintf('Regimen: desvio de w real %.2f rad/s (%.1f %% de una cuenta/ciclo); desvio del PWM %.1f\n', ...
            mean(rip), 100*mean(rip)/(q/S.Ts/cfg), mean(ripp));
    end
end

%% velocidad baja: limite de la cuantizacion (una referencia de 2 cuentas por ciclo)
fprintf('\n===== Velocidad baja (aire) =====\n');
for cfg = [20 40]
    for rr = [2 4]   % cuentas por ciclo
        rw = rr*(2*pi/28)/0.005/cfg;
        S = simular_pi(cfg, [0 0; 0.1 rw; 1.5 rw], struct('V_bat', V));
        m = S.t > 0.8;
        fprintf('N = %d, r = %.2f rad/s (%d cuentas/ciclo): media %.2f, desvio w real %.2f rad/s (%.0f %%), PWM %.0f +- %.1f\n', ...
            cfg, rw, rr, mean(S.w(m)), std(S.w(m)), 100*std(S.w(m))/rw, mean(S.pwm(m)), std(S.pwm(m)));
        P.(sprintf('lenta_N%d_%d', cfg, rr)) = S;
    end
end
save(fullfile(dOut, 'D6_prediccion_M8.mat'), 'P', 'prot', 'Tniv', 'V');

%% figura
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 17 20]);
tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'D6: PI de velocidad en el banco no lineal (prediccion de M8)');
for cfg = [20 40]
    A = P.(sprintf('N%d_aire', cfg)); C = P.(sprintf('N%d_carrito', cfg));
    a1 = nexttile; h1 = stairs(A.t, A.r, 'k'); hold on;
    h2 = plot(A.t, A.w, 'b-'); h3 = plot(A.t, A.w_med, 'c--'); h4 = plot(C.t, C.w, 'r-');
    grid on; ylabel('\omega_r [rad/s]');
    legend([h1 h2 h3 h4], {'referencia', 'aire (real)', 'aire (medible, ventana 20 ms)', 'carrito (real)'}, ...
        'Location', 'southwest', 'FontSize', 7);
    title(sprintf('N = %d: K_p = %.3g V/(rad/s), K_i = %.3g V/rad, T_s = %.0f ms', cfg, ...
        A.par.pi_vel.Kp, A.par.pi_vel.Ki, 1e3*A.Ts));
    a2 = nexttile; g1 = stairs(A.t, A.pwm, 'b'); hold on; g2 = stairs(C.t, C.pwm, 'r');
    grid on; ylabel('PWM'); ylim([-270 270]); legend([g1 g2], {'aire', 'carrito'}, 'Location', 'southwest', 'FontSize', 7);
    linkaxes([a1 a2], 'x');
end
xlabel('t [s]');
exportgraphics(f, fullfile(dOut, 'fig_D6_pi_simulado.png'));
close(f);
diary off

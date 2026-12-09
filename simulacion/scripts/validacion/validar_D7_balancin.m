%% validar_D7_balancin.m - Balancin sin control contra M6 y M7 (plan v3, D7)
% Modelo: simulacion/modelos/balancin.slx (construir_balancin.m). Ficha:
% anexo. Deja en simulacion/datos/T3/procesado/capas/:
%   D7_log.txt, D7_resultado.mat, fig_D7_M6.png, fig_D7_M7.png
%
% M6 (con etapa): robot colgado del eje, ruedas en el aire, escalones de PWM
%   +-40/60/80. Se compara la velocidad del cuerpo (giroscopo; el sesgo del
%   Kalman se quita con giro_crudo.m) y el angulo del motor (encoder).
%   La frecuencia del cuerpo colgado se toma de las oscilaciones LIBRES de M6
%   (motor parado) y fija una inercia efectiva del montaje (J_p,ef): el apoyo
%   no es el del robot andando. La patada de cada escalon es prediccion.
% M7 (con y sin etapa): caidas libres desde cerca de la vertical, motor
%   frenado (PWM 0, decaimiento lento) o en rueda libre (decaimiento rapido).
%   theta: giroscopo integrado. La vertical verdadera no se conoce (el cero
%   del Kalman es el de la calibracion): se estima con el ajuste
%   theta = theta_eq + A e^(lambda t) + B e^(-lambda t) en la zona lineal.
%   La simulacion arranca en el instante en que theta - theta_eq = 10 deg,
%   con theta y theta_d medidos (antes de 10 deg, en algunas caidas el dedo
%   todavia toca el robot y la caida "se demora"). Metricas: lambda, tiempo
%   de 10 a 30 deg (criterio del plan: +-10 %) y RMSE de theta hasta 60 deg.
% Juego: 0, medido (M4) y el doble. En M7 el juego se cierra en el primer
%   grado y medio de caida; su efecto maximo se mide aparte, simulando la
%   caida completa desde el reposo con toda la holgura por delante.
%
% Correr desde la raiz del repo:
%   addpath('simulacion/scripts'); construir_balancin
%   addpath('simulacion/scripts/validacion'); validar_D7_balancin

raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
dirT3 = fullfile(raiz, 'datos', 'T3');
dirOut = fullfile(dirT3, 'procesado', 'capas');
addpath(fileparts(mfilename('fullpath')));
flog = fopen(fullfile(dirOut, 'D7_log.txt'), 'w');
pr = @(varargin) cellfun(@(f) fprintf(f, varargin{:}), {1, flog}, 'UniformOutput', false);
pr('D7 balancin sin control - %s\n', datestr(now, 'yyyy-mm-dd HH:MM'));
deg = pi/180;

%% ===================== M6: colgado, escalones de motor =====================
arch6 = 'T3_colgado_motor_conetapa_01.csv';
D = readtable(fullfile(dirT3, arch6));
t6 = D.t_s;
[w6, acc6] = giro_crudo(t6, D.ang_deg, D.w_rad_s, 0.2, 0.01, 0.003);
u6 = D.uL; m6L = (D.pL - D.pL(1))*2*pi/28;  m6R = (D.pR - D.pR(1))*2*pi/28;   % motor [rad], + con PWM +
pr('\n== M6 (%s) ==\n', arch6);
pr('Giro crudo: Kalman con rk = 0,2 (el acelerometro reconstruido queda en %.0f..%.0f deg; con rk = 5 sale de +-1000 deg)\n', ...
    min(acc6), max(acc6));
config_N = 40; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
P40 = struct('M_p', M_p, 'l_p', l_p, 'J_p', J_p, 'g', g, 'juego_L', juego_L, 'juego_R', juego_R);
d6 = drv; d6.V_bat = vbat_registro(arch6);
% ventanas libres: 0,05 s despues de cada vuelta a PWM 0 hasta el escalon siguiente
bordes = t6(find(diff(D.uL) ~= 0) + 1);
vuelta0 = bordes(2:2:end);
ventanas = [vuelta0 + 0.05, [bordes(3:2:end); t6(end)] - 0.01];
[om_med, A_med] = seno_ventanas(t6, w6, ventanas);
om_n = mean(om_med);
Jp_ef = P40.M_p*P40.g*P40.l_p/om_n^2 - P40.M_p*P40.l_p^2;
pr('Frecuencia libre del cuerpo colgado (M6, %d ventanas): %.2f rad/s (%.2f a %.2f); periodo %.3f s\n', ...
    numel(om_med), om_n, min(om_med), max(om_med), 2*pi/om_n);
pr('  modelo con J_p de T1 (pivote ideal): %.2f rad/s; T1 sobre el canto medio %.3f s\n', ...
    sqrt(P40.M_p*P40.g*P40.l_p/(P40.J_p + P40.M_p*P40.l_p^2)), 0.509);
pr('  -> J_p efectivo del montaje colgado: %.3g kg m2 (T1: %.3g, %+.0f %%)\n', Jp_ef, P40.J_p, 100*(Jp_ef/P40.J_p - 1));

base6 = struct('apoyo', 0, 'th0', pi, 'ent_pwm', [t6 D.uL D.uR], 't_fin', t6(end), ...
    'Ts_banco', 0.004, 'drv', d6, 'J_p', Jp_ef, 'rho_bal', 1);
casos6 = { 'rho +1, juego 0',            struct('juego_L', 0, 'juego_R', 0);
           'rho +1, juego medido',       struct();
           'rho +1, juego doble',        struct('juego_L', 2*P40.juego_L, 'juego_R', 2*P40.juego_R);
           'rho +1, medido, k_c x0,1',   struct('k_c', 5, 'c_c', c_c*sqrt(0.1));
           'rho +1, medido, k_c x10',    struct('k_c', 500, 'c_c', c_c*sqrt(10));
           'rho -1, juego medido',       struct('rho_bal', -1);
           'rho +1, medido, J_p de T1',  struct('J_p', P40.J_p)};
pr('\n%-28s %9s %9s %9s %9s %9s\n', 'caso', 'RMSE w %', 'patada', 'motor L%', 'motor R%', 'Delta max');
R6 = struct('caso', casos6(:,1), 'w', [], 'mL', [], 'rmse', [], 'kick', [], 'rmL', [], 'rmR', []);
for k = 1:size(casos6, 1)
    c = base6; for f = fieldnames(casos6{k,2})', c.(f{1}) = casos6{k,2}.(f{1}); end
    o = simular_balancin(40, c);
    ws = interp1(o.theta_d.t, o.theta_d.y, t6);
    msL = interp1(o.theta_m_L.t, o.theta_m_L.y, t6); msR = interp1(o.theta_m_R.t, o.theta_m_R.y, t6);
    [~, A_sim] = seno_ventanas(t6, ws, ventanas, om_med);
    R6(k).w = ws; R6(k).mL = msL;
    R6(k).rmse = 100*rms(ws - w6)/(max(w6) - min(w6));
    R6(k).kick = median(A_sim./A_med);
    R6(k).rmL = 100*rms(msL - m6L)/(max(m6L) - min(m6L));
    R6(k).rmR = 100*rms(msR - m6R)/(max(m6R) - min(m6R));
    dmax = max(abs([o.Delta_L.y; o.Delta_R.y]))/deg;
    pr('%-28s %9.1f %9.2f %9.2f %9.2f %8.1f deg\n', R6(k).caso, R6(k).rmse, R6(k).kick, R6(k).rmL, R6(k).rmR, dmax);
end
pr('  RMSE w: de la velocidad del cuerpo, en %% del rango medido (%.2f rad/s)\n', max(w6) - min(w6));
pr('  patada: amplitud simulada / medida de la oscilacion libre despues de cada escalon (mediana de %d)\n', numel(A_med));

%% ===================== M7: caidas libres =====================
pr('\n== M7: caidas libres ==\n');
R7 = struct([]); Rj = []; a0 = 10*deg;   % anclaje de la comparacion
for cfg = [40 20]
    config_N = cfg; run(fullfile(raiz, 'variables.m'));
    Pc = struct('juego_L', juego_L, 'juego_R', juego_R, 'R_ext', R_ext_bal);
    jmin = min(juego_L, juego_R);
    tag = 'conetapa'; if cfg == 20, tag = 'sinetapa'; end
    pr('\n-- N = %d (%s): juego L %.1f, R %.1f deg --\n', cfg, tag, juego_L/deg, juego_R/deg);
    % lambda del modelo: linealizacion numerica con la simulacion (desde 0,3 deg, en reposo)
    for modo = {'freno', 'libre'}
        Rx = Pc.R_ext; if strcmp(modo{1}, 'libre'), Rx = 1e3; end
        o = simular_balancin(cfg, struct('th0', 0.3*deg, 't_fin', 1.2, 'R_ext_bal', Rx, ...
            'juego_L', 0, 'juego_R', 0));
        [lam_sim, ~] = ajuste_exp(o.theta.t, o.theta.y, 0, 15*deg);
        pr('lambda del modelo sin juego, %s: %.2f 1/s\n', modo{1}, lam_sim);
    end
    % efecto del juego en una caida completa desde el reposo (solo simulacion):
    % desde 0,3 deg, juego 0 / medido / doble, con toda la holgura por delante
    pr('Caida simulada desde 0,3 deg en reposo (freno): lambda ajustado y tiempo de 1 a 30 deg\n');
    for fj = [0 1 2]
        o = simular_balancin(cfg, struct('th0', 0.3*deg, 't_fin', 1.2, ...
            'juego_L', fj*Pc.juego_L, 'juego_R', fj*Pc.juego_R, 'alpha0', fj*jmin/2));
        lam_j = ajuste_exp(o.theta.t, o.theta.y, 0, 15*deg);
        t1 = o.theta.t(find(o.theta.y >= 1*deg, 1)); t30 = o.theta.t(find(o.theta.y >= 30*deg, 1));
        pr('  juego x%d: lambda %.2f 1/s, t(1->30 deg) = %.3f s\n', fj, lam_j, t30 - t1);
        Rj(end+1, :) = [cfg fj lam_j t30 - t1]; %#ok<SAGROW>
    end
    pr('%-22s %7s %7s %8s | %-20s %7s %7s %7s %6s\n', 'registro', 'lambda', 't10-30', 'cuentas', ...
        'caso', 't10-30', 'err %', 'RMSE', 'cuent');
    for modo = {'freno', 'libre'}
        Rx = Pc.R_ext; if strcmp(modo{1}, 'libre'), Rx = 1e3; end
        for n = 1:3
            arch = sprintf('T3_caida_%s_%s_%02d.csv', tag, modo{1}, n);
            D = readtable(fullfile(dirT3, arch));
            t = D.t_s; w = D.w_rad_s;
            th = D.ang_deg(1)*deg + cumtrapz(t, w);
            s = sign(th(end) - th(1));
            [lam, th_eq, okfit] = ajuste_exp(t, s*th, s*th(1), 15*deg);
            th_eq = s*th_eq; y = s*(th - th_eq);          % angulo desde la vertical estimada, + hacia la caida
            fin = 60*deg; excl = false;
            if strcmp(arch, 'T3_caida_conetapa_libre_03.csv'), fin = 35*deg; excl = true; end   % atajada a ~40 deg
            ia = find(y >= a0, 1); i30 = find(y >= 30*deg, 1); ifin = find(y >= fin, 1);
            ta_30 = t(i30) - t(ia);
            cL = D.pL(i30) - D.pL(ia); cR = D.pR(i30) - D.pR(ia);
            wd = mean(s*w(max(1, ia-2):ia+2));
            pr('%-22s %7.2f %7.3f %4d/%-3d |', strrep(arch(10:end-4), '_', ' '), lam, ta_30, cL, cR);
            casos7 = {'juego 0', 0; 'juego medido', 1; 'juego doble', 2};
            for kc = 1:size(casos7, 1)
                fj = casos7{kc, 2};
                % a 10 deg el juego ya esta cerrado (se cierra en el primer 1,4 deg de caida
                % con el motor quieto): se arranca en contacto, del lado que empuja la caida
                c = struct('th0', y(ia), 'thd0', wd, 't_fin', 2*(t(ifin) - t(ia)) + 0.2, 'R_ext_bal', Rx, ...
                    'juego_L', fj*Pc.juego_L, 'juego_R', fj*Pc.juego_R, 'alpha0', -fj*jmin/2);
                o = simular_balancin(cfg, c);
                ys = o.theta.y; ts = o.theta.t;
                ts30 = ts(find(ys >= 30*deg, 1));
                ym = interp1(ts, ys, t(ia:ifin) - t(ia));
                rm = rms(ym - y(ia:ifin))/deg;
                cs = interp1(o.theta_m_L.t, o.theta_m_L.y, ts30)*28/(2*pi);
                if kc > 1, pr('%-47s|', ''); end
                pr(' %-20s %7.3f %+7.1f %7.2f %6.0f\n', casos7{kc,1}, ts30, 100*(ts30/ta_30 - 1), rm, cs);
                R7(end+1).cfg = cfg; R7(end).arch = arch; R7(end).modo = modo{1}; %#ok<SAGROW>
                R7(end).caso = casos7{kc,1}; R7(end).lam = lam; R7(end).t_med = ta_30; R7(end).t_sim = ts30;
                R7(end).rmse = rm; R7(end).cuentas_sim = cs; R7(end).cuentas_med = [cL cR];
                R7(end).t = t(ia:ifin) - t(ia); R7(end).y = y(ia:ifin); R7(end).ys = ym;
                R7(end).okfit = okfit; R7(end).excl = excl;
            end
        end
    end
end

%% resumen M7 por caso
pr('\n== Resumen M7 (sin la caida atajada): tiempo de 10 a 30 deg (criterio +-10 %%) y lambda ==\n');
pr('%-4s %-14s %9s %9s %9s %9s\n', 'N', 'caso', 'media %', 'max |%|', 'n dentro', 'RMSE deg');
for cfg = [40 20]
    for cs = unique({R7.caso}, 'stable')
        m = [R7.cfg] == cfg & strcmp({R7.caso}, cs{1}) & ~[R7.excl];
        e = 100*([R7(m).t_sim]./[R7(m).t_med] - 1);
        pr('%-4d %-14s %+9.1f %9.1f %6d/%-2d %9.2f\n', cfg, cs{1}, mean(e), max(abs(e)), sum(abs(e) <= 10), numel(e), mean([R7(m).rmse]));
    end
    m = [R7.cfg] == cfg & strcmp({R7.caso}, 'juego 0') & ~[R7.excl];
    L = [R7(m).lam];
    pr('     lambda medido N = %d: media %.2f, de %.2f a %.2f 1/s (n = %d)\n', cfg, mean(L), min(L), max(L), numel(L));
end

save(fullfile(dirOut, 'D7_resultado.mat'), 'R6', 'R7', 'Rj', 't6', 'w6', 'm6L', 'om_med', 'Jp_ef');
figuras(t6, w6, m6L, R6, u6, R7, dirOut);
fclose(flog);
fprintf('Listo: %s\n', fullfile(dirOut, 'D7_log.txt'));

%% ===================== funciones =====================
function [om, A] = seno_ventanas(t, w, ventanas, om_fijo)
% ajusta A sin(om t + ph) + c en cada ventana (om libre o fijo)
n = size(ventanas, 1); om = zeros(n, 1); A = om;
for k = 1:n
    m = t >= ventanas(k,1) & t <= ventanas(k,2);
    tt = t(m) - t(find(m, 1)); x = w(m);
    if nargin < 4
        best = inf;
        for o0 = 11:0.5:14
            f = @(p) p(1)*sin(p(2)*tt) + p(3)*cos(p(2)*tt) + p(4) - x;
            [p, r] = lsqnonlin(f, [0.1 o0 0.1 0], [], [], optimoptions('lsqnonlin', 'Display', 'off'));
            if r < best, best = r; om(k) = p(2); A(k) = hypot(p(1), p(3)); end
        end
    else
        om(k) = om_fijo(k);
        M = [sin(om(k)*tt) cos(om(k)*tt) ones(size(tt))];
        p = M\x; A(k) = hypot(p(1), p(2));
    end
end
end

function [lam, c, ok] = ajuste_exp(t, y, y0, hasta)
% theta = c + A e^(lam t) + B e^(-lam t), desde que se aparta 0,3 deg del
% reposo (menos 50 ms) hasta 'hasta' por encima del inicio
i1 = find(y >= y0 + 0.3*pi/180, 1); i0 = find(t >= t(i1) - 0.05, 1);
i2 = find(y >= y0 + hasta, 1);
tt = t(i0:i2) - t(i0); x = y(i0:i2);
f = @(p) p(1) + p(2)*exp(p(4)*tt) + p(3)*exp(-p(4)*tt) - x;
best = inf;
for l0 = [6 10 14]
    [p, r, ~, ef] = lsqnonlin(f, [y0 1e-3 0 l0], [-inf 0 -inf 1], [inf inf inf 40], ...
        optimoptions('lsqnonlin', 'Display', 'off'));
    if r < best, best = r; lam = p(4); c = p(1); ok = ef > 0; end
end
end

function figuras(t6, w6, m6L, R6, u6, R7, dirOut)
col = lines(4);
f = figure('Visible', 'off', 'Position', [100 100 1100 750]);
subplot(3,1,1);
plot(t6, u6, 'k'); ylabel('PWM'); grid on; title('M6: robot colgado del eje, escalones de PWM (N = 40)');
subplot(3,1,2);
plot(t6, w6, 'Color', [0.3 0.3 0.3]); hold on
plot(t6, R6(2).w, 'Color', col(1,:), 'LineWidth', 1.2);
plot(t6, R6(1).w, '--', 'Color', col(2,:));
plot(t6, R6(6).w, ':', 'Color', col(3,:), 'LineWidth', 1.2);
ylabel('\omega cuerpo [rad/s]'); grid on;
legend('medido (giro)', sprintf('juego medido (RMSE %.1f %%)', R6(2).rmse), ...
    sprintf('juego 0 (%.1f %%)', R6(1).rmse), sprintf('\\rho = -1 (%.1f %%)', R6(6).rmse), 'Location', 'northwest');
subplot(3,1,3);
plot(t6, m6L/40, 'Color', [0.3 0.3 0.3]); hold on; plot(t6, R6(2).mL/40, 'Color', col(1,:));
ylabel('motor L / N [rad]'); xlabel('t [s]'); grid on; legend('medido (encoder)', 'simulado');
exportgraphics(f, fullfile(dirOut, 'fig_D7_M6.png'), 'Resolution', 130); close(f);

f = figure('Visible', 'off', 'Position', [100 100 1100 750]);
cfgs = [40 40 20 20]; modos = {'freno', 'libre', 'freno', 'libre'};
for p = 1:4
    subplot(2,2,p); hold on
    m = find([R7.cfg] == cfgs(p) & strcmp({R7.modo}, modos{p}));
    archs = unique({R7(m).arch}, 'stable');
    for a = 1:numel(archs)
        ma = m(strcmp({R7(m).arch}, archs{a}));
        r0 = ma(strcmp({R7(ma).caso}, 'juego 0')); r1 = ma(strcmp({R7(ma).caso}, 'juego doble'));
        h1 = plot(R7(r0).t, R7(r0).y*180/pi, 'Color', [0.3 0.3 0.3]);
        h2 = plot(R7(r0).t, R7(r0).ys*180/pi, '--', 'Color', col(2,:));
        h3 = plot(R7(r1).t, R7(r1).ys*180/pi, ':', 'Color', col(1,:), 'LineWidth', 1.2);
    end
    yline(30, 'k:'); grid on; ylim([5 65]);
    title(sprintf('M7, N = %d, motor %s', cfgs(p), modos{p}));
    xlabel('t desde 10 deg [s]'); ylabel('\theta - \theta_{eq} [deg]');
    if p == 1, legend([h1 h2 h3], 'medido', 'sim. juego 0', 'sim. juego doble', 'Location', 'northwest'); end
end
exportgraphics(f, fullfile(dirOut, 'fig_D7_M7.png'), 'Resolution', 130); close(f);
end

%% comparar_D8_observador.m - D8: observador de estado completo vs Kalman del firmware
% Consulta del 27/11: el observador de estado completo es util si resuelve
% que la aceleracion lineal ensucia el acelerometro. Se compara, con el
% mismo ruido y las mismas mediciones:
%   K02   Kalman del firmware, rk = 0,2 (el que tenia el robot en M6/M7)
%   K5    Kalman del firmware, rk = 5 (default del firmware: casi solo giro)
%   CF    complementario del firmware (alpha 0,98)
%   OBS   observador de estado completo (encoder + giro + acel modelado),
%         perturbaciones: fuerza en el CM y par entre rueda y cuerpo
%   OBS-F el mismo con solo la fuerza en el CM (primer diseno, descartado)
%   OBS-a OBS sin acelerometro (encoder + giro)
% Escenarios:
%   S1 simulacion (balancin.slx): caida desde 0,5 deg en reposo, Ts = 5 ms
%   S2 simulacion: quieto en la vertical 3 s, con un sesgo residual del giro
%      de -3,2 dps (calibrado en la mano, como en el ensayo E colgado)
%   S3 caidas reales M7: las mediciones reconstruidas del registro
%      (reconstruir_imu.m) pasadas por cada estimador, contra theta del giro
% Los estimadores corren fuera de Simulink sobre las mediciones de la IMU
% simulada (sim_ax, sim_az, sim_gy, cuentas): es el mismo codigo que los
% bloques (estimador_firmware.m, observador_paso.m); se verifica que el
% bloque del observador da lo mismo.
%
% Correr desde la raiz:  addpath('simulacion/scripts/validacion'); comparar_D8_observador

aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(aqui, '..', 'sensores'), fullfile(aqui, '..', 'control'));
dirT3 = fullfile(raiz, 'datos', 'T3'); dirOut = fullfile(dirT3, 'procesado', 'capas');
flog = fopen(fullfile(dirOut, 'D8_observador_log.txt'), 'w');
pr = @(varargin) cellfun(@(f) fprintf(f, varargin{:}), {1, flog}, 'UniformOutput', false);
pr('D8 observador de estado completo - %s\n', datestr(now, 'yyyy-mm-dd HH:MM'));
deg = pi/180;
% variantes del observador: nombre, sigF [N], sigT [N m], usa acel
varO = {'OBS', 0.01, 0.01, 1; 'OBS-F', 0.3, 0, 1; 'OBS-a', 0.01, 0.01, 0};

%% Diseno
for cfg = [40 20]
    O = disenar_D8_observador(cfg, 0.005);
    pr('\nN = %d, Ts = 5 ms. Planta lineal (seccion 4): polos %s 1/s\n', cfg, mat2str(sort(real(O.polos_planta)).', 3));
    pr('  observabilidad: rango %d de 5 con acel, %d sin acel\n', rank(obsv(O.A, O.C)), rank(obsv(O.A, O.C(1:2,:))));
    for v = 1:size(varO, 1)
        O = disenar_D8_observador(cfg, 0.005, struct('sigF', varO{v,2}, 'sigT', varO{v,3}, 'usar_acel', varO{v,4}));
        pd = log(O.polos_d)/0.005;
        pr('  %-6s (sigF %g N, sigT %g N m): polos (discreto, en s) %s\n', varO{v,1}, varO{v,2}, varO{v,3}, mat2str(sort(pd).', 3));
    end
    O = disenar_D8_observador(cfg, 0.005);
    pr('  Kalman-Bucy continuo (OBS), polos %s: el mas rapido no se puede muestrear a 5 ms (pi/Ts = 628)\n', ...
        mat2str(sort(O.polos_c).', 3));
    pr('  ganancia M (OBS), filas x, x_d, theta, theta_d, b; columnas alpha, giro, acel:\n');
    pr('    %s\n', mat2str(O.M, 3));
end

%% S1 y S2: simulacion
casos = {'K02', 0, 0.2; 'K5', 0, 5; 'CF', 2, 0.2};
pr('\n== S1: caida simulada desde 0,5 deg en reposo (freno, juego 0, ruido activo, Ts = 5 ms) ==\n');
pr('Error theta - estimado [deg] cuando theta = 10 / 20 / 30 deg, y RMS de 0 a 30 deg\n');
RS = struct([]);
for cfg = [40 20]
    config_N = cfg; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
    kk = kal; kk.ang0 = 0.5*deg;
    o = simular_balancin(cfg, struct('th0', 0.5*deg, 't_fin', 0.8, 'juego_L', 0, 'juego_R', 0, ...
        'Ts_banco', 0.005, 'Ts_imu', 0.005, 'kal', kk));
    [t, th, M] = mediciones_sim(o);
    i30 = find(th >= 30*deg, 1); if isempty(i30), i30 = numel(th); end
    pr('N = %d (theta = 30 deg a los %.3f s)\n', cfg, t(i30));
    E = correr_todos(M, casos, cfg, varO, kal, 0.5*deg, r_w, kappa_bal);   % alpha = kappa q cuentas/N
    % el bloque de Simulink del observador (OBS) contra el mismo codigo fuera de Simulink
    zb = interp1(o.obs.t, o.obs.y(:,3), t, 'previous');
    zo = E.est(:, strcmp(E.nom, 'OBS'));
    pr('  bloque del observador vs mismo codigo fuera de Simulink: max |dif| = %.2g deg\n', max(abs(zb(2:i30) - zo(2:i30)))/deg);
    for j = 1:numel(E.nom)
        er = th - E.est(:, j);
        e10 = er(find(th >= 10*deg, 1)); e20 = er(find(th >= 20*deg, 1)); e30 = er(i30);
        pr('  %-10s %6.2f %6.2f %6.2f | RMS %5.2f\n', E.nom{j}, [e10 e20 e30]/deg, rms(er(1:i30))/deg);
        RS(end+1).cfg = cfg; RS(end).nom = E.nom{j}; RS(end).e = [e10 e20 e30]/deg; %#ok<SAGROW>
        RS(end).rms = rms(er(1:i30))/deg;
    end
    if cfg == 40, S1 = struct('t', t(1:i30), 'th', th(1:i30), 'est', E.est(1:i30, :), 'nom', {E.nom}); end
end

pr('\n== S2: quieto en la vertical 3 s, sesgo residual del giro -3,2 dps (ruido activo, Ts = 5 ms) ==\n');
pr('Desvio del estimado en el ultimo segundo y error medio [deg]; tiempo hasta |error| < 0,2 deg\n');
config_N = 40; run(fullfile(raiz, 'variables.m'));
im = imu; im.b_res = -3.2;
o = simular_balancin(40, struct('th0', 0, 't_fin', 3, 'Ts_banco', 0.005, 'Ts_imu', 0.005, 'imu', im));
[t, th, M] = mediciones_sim(o);
E = correr_todos(M, casos, 40, varO, kal, 0, r_w, kappa_bal);
u1 = t > 2;
for j = 1:numel(E.nom)
    er = th - E.est(:, j);
    ib = find(abs(er) > 0.2*deg, 1, 'last'); if isempty(ib), ib = 1; end
    pr('  %-10s sigma %.3f, media %+6.2f, < 0,2 deg desde %.2f s\n', E.nom{j}, std(er(u1))/deg, mean(er(u1))/deg, t(ib));
end

%% S3: caidas reales
pr('\n== S3: caidas M7 reales (mediciones reconstruidas del registro, Ts = 2 ms) ==\n');
pr('Referencia: theta del giro integrado con la vertical de D7. Error [deg] a 30 deg y RMS de 10 a 40 deg\n');
pr('(el acel reconstruido tiene ademas el ruido de cuantizacion del registro, ~0,37 deg)\n');
R3 = struct([]);
for cfg = [40 20]
    tag = 'conetapa'; if cfg == 20, tag = 'sinetapa'; end
    config_N = cfg; run(fullfile(raiz, 'variables.m'));
    for modo = {'freno', 'libre'}
        for n = 1:3
            arch = sprintf('T3_caida_%s_%s_%02d.csv', tag, modo{1}, n);
            if strcmp(arch, 'T3_caida_conetapa_libre_03.csv'), continue; end
            D = readtable(fullfile(dirT3, arch));
            t = D.t_s; w = D.w_rad_s; a = D.ang_deg*deg;
            r = reconstruir_imu(t, D.ang_deg, w, 0.2, kal.qang, kal.qbias);
            thg = a(1) + cumtrapz(t, w); s = sign(thg(end) - thg(1));
            [~, th_eq] = ajuste_exp(t, s*thg, s*thg(1), 15*deg); th_eq = s*th_eq;
            y = s*(thg - th_eq);
            ia = find(y >= 10*deg, 1); i30 = find(y >= 30*deg, 1); i40 = find(y >= 40*deg, 1);
            % mediciones en el marco de la simulacion (+ hacia la caida, vertical de D7)
            M = struct('t', t, 'ax', cos(s*(r.acc - th_eq)), 'az', -sin(s*(r.acc - th_eq)), ...
                'gy', s*r.giro/deg, 'pL', D.pL, 'pR', D.pR, 'V', 0*t);
            M.ax(1) = M.ax(2); M.az(1) = M.az(2);
            E = correr_todos(M, casos, cfg, varO, kal, s*(a(1) - th_eq), r_w, kal.dir);   % cuentas casi constantes
            E.nom{end+1} = 'registro'; E.est(:, end+1) = s*(a - th_eq);
            fila = sprintf('%-22s', strrep(arch(10:end-4), '_', ' '));
            for j = 1:numel(E.nom)
                er = y - E.est(:, j);
                fila = [fila sprintf(' %s %5.1f/%4.1f', E.nom{j}, er(i30)/deg, rms(er(ia:i40))/deg)]; %#ok<AGROW>
                R3(end+1).cfg = cfg; R3(end).arch = arch; R3(end).nom = E.nom{j}; %#ok<SAGROW>
                R3(end).e30 = er(i30)/deg; R3(end).rms = rms(er(ia:i40))/deg;
            end
            pr('%s\n', fila);
            if strcmp(arch, 'T3_caida_conetapa_freno_01.csv')
                S3 = struct('t', t(1:i40) - t(ia), 'th', y(1:i40), 'est', E.est(1:i40, :), 'nom', {E.nom});
            end
        end
    end
end
pr('Resumen S3 (11 caidas): error medio a 30 deg / RMS medio de 10 a 40 deg\n');
for nm = unique({R3.nom}, 'stable')
    m = strcmp({R3.nom}, nm{1});
    pr('  %-10s %5.1f (%.1f a %.1f) / %4.1f\n', nm{1}, mean([R3(m).e30]), min([R3(m).e30]), max([R3(m).e30]), mean([R3(m).rms]));
end

save(fullfile(dirOut, 'D8_observador.mat'), 'RS', 'R3', 'S1', 'S3');
figura(S1, S3, dirOut);
fclose(flog);
fprintf('Listo: %s\n', fullfile(dirOut, 'D8_observador_log.txt'));

%% ===================== funciones =====================
function [t, th, M] = mediciones_sim(o)
% mediciones de la IMU simulada, en los instantes de muestreo de la IMU
t = o.ax.t;
[t, iu] = unique(t, 'last');
th = interp1(o.theta.t, o.theta.y, t);
M.t = t; M.ax = o.ax.y(iu); M.az = o.az.y(iu); M.gy = o.gy.y(iu);
M.pL = interp1(o.cuentas_L.t, o.cuentas_L.y, t, 'previous', 'extrap');
M.pR = interp1(o.cuentas_R.t, o.cuentas_R.y, t, 'previous', 'extrap');
M.V = 0*t;
end

function E = correr_todos(M, casos, cfg, varO, kal, th0, r_w, signo)
% corre los estimadores del firmware y el observador sobre las mismas mediciones
dt = median(diff(M.t)); n = numel(M.t);
E.nom = {}; E.est = zeros(n, 0);
for c = 1:size(casos, 1)
    p = kal; p.filtro = casos{c, 2}; p.rk = casos{c, 3}; p.ang0 = th0; p.bias0 = 0;
    p.Ts = dt; p.N = cfg; p.R_WHEEL = r_w; p.CUENTAS_REV = 28;
    e = estimador_firmware_inicio(p, M.pL(1), M.pR(1)); est = zeros(n, 1);
    for k = 1:n
        [e, o] = estimador_firmware(e, M.ax(k), M.az(k), M.gy(k), M.pL(k), M.pR(k), p);
        est(k) = o(1);
    end
    E.nom{end+1} = casos{c, 1}; E.est(:, end+1) = est;
end
for v = 1:size(varO, 1)
        O = disenar_D8_observador(cfg, dt, struct('sigF', varO{v,2}, 'sigT', varO{v,3}, 'usar_acel', varO{v,4}));
        xp = [r_w*th0; 0; th0; 0; 0]; c0 = (M.pL(1) + M.pR(1))/2; est = zeros(n, 1);
        for k = 1:n
            al = signo*((M.pL(k) + M.pR(k))/2 - c0)*O.q_alpha;
            yk = [al; M.gy(k)*pi/180; -atan2(M.az(k), M.ax(k))];
            yk = yk(1:size(O.C, 1));
            [xp, z] = observador_paso(xp, signo*M.V(k), yk, O);
            est(k) = z(3);
        end
        E.nom{end+1} = varO{v,1}; E.est(:, end+1) = est;
end
end

function [lam, c, ok] = ajuste_exp(t, y, y0, hasta)
% (copia de validar_D7_balancin.m)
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

function figura(S1, S3, dirOut)
f = figure('Visible', 'off', 'Position', [100 100 1000 420]);
ver = {'K02', 'K5', 'CF', 'OBS', 'OBS-a'};
cols = lines(numel(ver) + 1);
datos = {S1, 'S1 simulacion, N = 40 (desde 0,5 deg)'; S3, 'S3 caida real conetapa freno 01'};
for k = 1:2
    S = datos{k, 1};
    subplot(1, 2, k); hold on; grid on;
    plot(S.t, S.th*180/pi, 'k', 'LineWidth', 1.6);
    leg = {'\theta'};
    for j = 1:numel(ver)
        q = find(strcmp(S.nom, ver{j}));
        if isempty(q), continue; end
        plot(S.t, S.est(:, q)*180/pi, 'Color', cols(j, :), 'LineWidth', 1.1); leg{end+1} = ver{j}; %#ok<AGROW>
    end
    q = find(strcmp(S.nom, 'registro'));
    if ~isempty(q), plot(S.t, S.est(:, q)*180/pi, ':', 'Color', cols(1, :), 'LineWidth', 1.6); leg{end+1} = 'registro'; end
    xlabel('t [s]'); ylabel('angulo [deg]'); title(datos{k, 2});
    if k == 2, xlim([min(S.t) max(S.t)]); end
    legend(leg, 'Location', 'northwest');
end
exportgraphics(f, fullfile(dirOut, 'fig_D8_observador.png'), 'Resolution', 150);
close(f);
end

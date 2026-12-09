%% validar_D8_sensores.m - D8: IMU y estimador del firmware contra el robot
% A. Ensayo E (T1, Test09_PenduloBLE.ino, IMU quieta y colgada):
%    A1 el "acelerometro" de Test09 era la temperatura (mpuLeer lee 14 bytes
%       y toma el registro de temperatura como a_z): prueba con el pendulo;
%    A2 ruido del giro (E y M8 en reposo);
%    A3 complementario de Test09 (filtro 2): con las entradas registradas
%       reproduce la salida; ruido y desvio por sesgo simulados vs medidos;
%    A4 Kalman del firmware quieto: ruido (prediccion y M8) y sesgo residual.
% B. M7 (caidas, balancin.ino, Kalman rk = 0,2, Ts = 2 ms):
%    B0 el codigo del Kalman (kalman_firmware.m) reproduce el registro;
%    B1 modelo del acelerometro: el angulo que entro al Kalman (reconstruido)
%       contra el predicho con theta del giro (gravedad + aceleracion del
%       punto de montaje); cuanto se aparta de theta (contaminacion);
%    B2 cadena completa balancin.slx (D7) + IMU + estimador: estimado
%       simulado contra estimado registrado.
% C. M6 (colgado, motor a escalones, Ts = 4 ms): el acelerometro
%    reconstruido incluye la compensacion xdd_est/g de los encoders (comp = 1).
%
% Correr desde la raiz del repo (unos 3 minutos):
%   addpath('simulacion/scripts'); construir_balancin
%   addpath('simulacion/scripts/validacion'); validar_D8_sensores

aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(aqui, '..', 'sensores'), fullfile(aqui, '..', 'control'));
dirT1 = fullfile(raiz, 'datos', 'T1'); dirT3 = fullfile(raiz, 'datos', 'T3');
dirM8 = fullfile(raiz, 'datos', 'M8');
dirOut = fullfile(dirT3, 'procesado', 'capas');
flog = fopen(fullfile(dirOut, 'D8_log.txt'), 'w');
pr = @(varargin) cellfun(@(f) fprintf(f, varargin{:}), {1, flog}, 'UniformOutput', false);
pr('D8 sensores y estimador - %s\n', datestr(now, 'yyyy-mm-dd HH:MM'));
deg = pi/180; gg = 9.81;
config_N = 40; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
imu40 = imu; kal0 = kal;
config_N = 20; run(fullfile(raiz, 'variables.m')); imu20 = imu;
R = struct();

%% ===================== A. Ensayo E =====================
pr('\n== A1. Test09: el canal "a_z" es la temperatura ==\n');
pr('mpuLeer de Test09_PenduloBLE.ino lee 14 bytes desde ACCEL_XOUT (0x3B): a_x, [a_y, a_z descartados],\n');
pr('"azr" = TEMP_OUT, [g_x descartado], g_y, g_z. El giro (g_y) es correcto; el angulo del acel no.\n');
pr('Prueba: pendulo colgado del eje (ensayo D), pendiente del angulo del acel contra el angulo del giro.\n');
pr('  Con un acelerometro real: tilt ~ -pi + phi (1 - h w^2/g) (punto a h del pivote, ver imu_modelo.m)\n');
pr('%-34s %8s %8s %10s %10s\n', 'registro', 'w [r/s]', 'amp deg', 'pend. med', 'esperada');
pend = [];
for cfgE = {'conetapa', 'sinetapa'}
    hh = imu40.h; if strcmp(cfgE{1}, 'sinetapa'), hh = imu20.h; end
    for n = 1:5
        f = fullfile(dirT1, sprintf('T1_pendulo_eje_%s_%02d.csv', cfgE{1}, n));
        if ~isfile(f), continue; end
        D = readtable(f);
        t = D.t_ms/1000; w = D.tasa_rad_s; aa = mod(D.acel_crudo_deg, 360);
        dt = median(diff(t));
        th = cumsum(w)*dt; th = (th - polyval(polyfit(t, th, 1), t))/deg;
        aad = aa - polyval(polyfit(t, aa, 1), t);
        p = polyfit(th, aad, 1);
        W = abs(fft(w - mean(w))); fr = (0:numel(w)-1)'/(numel(w)*dt);
        [~, im] = max(W(2:floor(end/2))); om = 2*pi*fr(im+1);
        esp = 1 - hh*om^2/gg;
        pr('%-34s %8.2f %8.2f %10.4f %10.3f\n', sprintf('pendulo_eje_%s_%02d', cfgE{1}, n), om, sqrt(2)*std(th), p(1), esp);
        pend(end+1, :) = [p(1) esp]; %#ok<SAGROW>
    end
end
pr('  pendiente medida %.4f (media, %d registros) contra %.2f a %.2f esperada: el canal no ve el movimiento.\n', ...
    mean(pend(:,1)), size(pend, 1), min(pend(:,2)), max(pend(:,2)));
Dc = readtable(fullfile(dirT1, 'T1_imu_colgado_01.csv'));
ac = mean(mod(Dc.acel_crudo_deg, 360));
azT = -tand(180 - ac);    % "a_z" en g con a_x ~ -1 g
pr('  Colgado quieto el angulo da %.1f deg: "a_z" = %.3f g = %.0f LSB -> %.1f grados C (TEMP/340 + 36,53).\n', ...
    ac, azT, azT*8192, azT*8192/340 + 36.53);
pr('  Consecuencia: el sigma del acel (0,0023 rad) y el offset de -11,7 deg de T1 vienen de la temperatura;\n');
pr('  la deriva de 1,6 deg en 3 min es termica porque el canal ES el termometro. El giro de E vale.\n');
R.A1 = pend;

pr('\n== A2. Ruido del giro ==\n');
sgE = [];
for f = {'T1_imu_mesa_01b', 'T1_imu_mesa_02', 'T1_imu_mesa_03', 'T1_imu_colgado_01', 'T1_imu_colgado_02'}
    D = readtable(fullfile(dirT1, [f{1} '.csv']));
    sgE(end+1) = std(detrend(D.tasa_rad_s)); %#ok<SAGROW>
end
sgM8 = [];
for n = 1:3
    D = readtable(fullfile(dirM8, sprintf('M8_N20_aire_%02d.csv', n)));
    m = D.uL == 0 & D.ref_rad_s == 0 & D.t_s < 0.45;
    sgM8(end+1) = std(detrend(D.w_rad_s(m))); %#ok<SAGROW>
end
pr('Ensayo E (Test09, 10 ms, 5 registros): sigma = %.5f rad/s (%.5f a %.5f) -> imu.sig_g = %.5f\n', ...
    mean(sgE), min(sgE), max(sgE), imu40.sig_g);
pr('M8 en reposo (balancin.ino, 5 ms, 0,45 s, registro en mrad/s): %.4f, %.4f, %.4f rad/s\n', sgM8);
pr('  LSB del giro: %.5f rad/s; el ruido es ~%.0f LSB por muestra.\n', imu40.lsb_g*deg, imu40.sig_g/(imu40.lsb_g*deg));
R.A2 = struct('sgE', sgE, 'sgM8', sgM8);

pr('\n== A3. Complementario de Test09 (filtro 2, alpha 0,98) ==\n');
pr('Ajuste por minimos cuadrados de A_k = a A_{k-1} + b W_k + c AA_k: a = alpha, b = alpha dt, c = 1 - alpha.\n');
pr('Despues: complementario del firmware con esas entradas (dt ajustado) y ruido simulado con los sigma medidos.\n');
pr('%-20s %7s %7s %8s %9s | %9s %9s | %9s %9s\n', 'registro', 'a', 'c', 'dt [ms]', 'RMS deg', 'sd A med', 'sd A sim', 'desv med', 'desv sim');
for f = {'T1_imu_mesa_01b', 'T1_imu_mesa_02', 'T1_imu_mesa_03', 'T1_imu_colgado_01', 'T1_imu_colgado_02', 'T1_imu_colgado_sinetapa_01'}
    D = readtable(fullfile(dirT1, [f{1} '.csv']));
    A = D.angulo_deg*deg; AA = D.acel_crudo_deg*deg; W = D.tasa_rad_s;
    if contains(f{1}, 'colgado'), A = mod(A, 2*pi); AA = mod(AA, 2*pi); end
    X = [A(1:end-1), W(2:end), AA(2:end)]; c = X\A(2:end);
    dtf = c(2)/c(1);
    % reproduccion con el codigo del firmware (complementario), alpha 0,98 y dt ajustado
    th = A(1); As = zeros(size(A)); As(1) = A(1);
    for k = 2:numel(A), th = 0.98*(th + W(k)*dtf) + 0.02*AA(k); As(k) = th; end
    rmsr = rms(As - A)/deg;
    % ruido: entradas sinteticas con los sigma medidos de AA y W
    rng(1); n = numel(A);
    aas = std(detrend(AA))*randn(n, 1); ws = std(detrend(W))*randn(n, 1);
    th = 0; Ss = zeros(n, 1);
    for k = 1:n, th = 0.98*(th + ws(k)*dtf) + 0.02*aas(k); Ss(k) = th; end
    sdm = std(detrend(A - AA*0.02/(1 - 0.98*0) ))/deg; %#ok<NASGU>
    sdA = std(A - movmean(A, 301))/deg; sdS = std(Ss - movmean(Ss, 301))/deg;
    desv_m = mean(A - AA)/deg; desv_s = 0.98*dtf*mean(W)/0.02/deg;
    pr('%-20s %7.4f %7.4f %8.2f %9.4f | %9.4f %9.4f | %9.2f %9.2f\n', f{1}(8:end), c(1), c(3), 1e3*dtf, rmsr, sdA, sdS, desv_m, desv_s);
end
pr('  (sd: desvio de la salida respecto de su media movil de 3 s; desv: media de A - AA, en el\n');
pr('   complementario vale alpha dt <W>/(1 - alpha): el sesgo del giro no se corrige, se convierte en error)\n');

pr('\n== A4. Kalman del firmware quieto (Ts = 5 ms, sig_g de E, sig_a de la hoja) ==\n');
n = round(60/0.005); rng(2);
wn = imu40.sig_g*randn(n, 1); an = imu40.sig_a*randn(n, 1);   % sig_a [g] ~ [rad] de angulo con g sobre x
for rk = [0.2 5]
    p = kal0; p.rk = rk; p.Ts = 0.005; p.N = 40; p.R_WHEEL = 0.0172; p.CUENTAS_REV = 28; p.comp = 0;
    e = estimador_firmware_inicio(p, 0, 0); th = zeros(n, 1);
    for k = 1:n
        [e, o] = estimador_firmware(e, cos(an(k)), -sin(an(k)), wn(k)/deg, 0, 0, p); th(k) = o(1);
    end
    [~, K0, K1] = kalman_regimen(0.005, p.qang, p.qbias, rk);
    pr('rk = %-4g: K0 = %.4f, K1 = %.5f; sigma del angulo %.4f deg (acel solo: %.3f deg)\n', rk, K0, K1, std(th)/deg, imu40.sig_a/deg);
    % sesgo residual de -3,2 dps (calibrado en la mano, ensayo E colgado)
    e = estimador_firmware_inicio(p, 0, 0); th = zeros(n, 1);
    for k = 1:n
        [e, o] = estimador_firmware(e, 1, 0, -3.2, 0, 0, p); th(k) = o(1);
    end
    tt = (1:n)'*0.005;
    ip = find(abs(th) >= max(abs(th)), 1); is = find(abs(th) > 0.1*deg, 1, 'last');
    pr('        sesgo residual -3,2 dps: error maximo %.2f deg a los %.2f s; < 0,1 deg desde %.1f s\n', ...
        max(abs(th))/deg, tt(ip), tt(is));
end
pr('Complementario con el mismo sesgo: error permanente alpha Ts b/(1 - alpha) = %.2f deg (no se corrige)\n', ...
    0.98*0.005*(-3.2)/0.02);
Dm = readtable(fullfile(dirM8, 'M8_N20_aire_03.csv'));
m = Dm.uL == 0 & Dm.ref_rad_s == 0 & Dm.t_s < 0.45;
pr('M8 en reposo (rk 0,2, acostado, 0,45 s): sigma del angulo registrado %.4f deg (cuantizacion del registro 0,0029)\n', ...
    std(detrend(Dm.ang_deg(m))));

%% ===================== B. M7 =====================
pr('\n== B. M7: caidas libres (rk = 0,2, Ts = 2 ms) ==\n');
pr('%-22s | %6s %6s | %7s %7s %7s | %7s %7s | %6s %6s %6s\n', 'registro', 'B0 RMS', 'K0', ...
    'B1 RMS', 'acc@30', 'pred@30', 'est@30m', 'est@30s', 'B2 RMS', 'lag m', 'lag s');
R7 = struct([]);
for cfg = [40 20]
    tag = 'conetapa'; if cfg == 20, tag = 'sinetapa'; end
    config_N = cfg; run(fullfile(raiz, 'variables.m'));
    for modo = {'freno', 'libre'}
        Rx = R_ext_bal; if strcmp(modo{1}, 'libre'), Rx = 1e3; end
        for n = 1:3
            arch = sprintf('T3_caida_%s_%s_%02d.csv', tag, modo{1}, n);
            D = readtable(fullfile(dirT3, arch));
            t = D.t_s; w = D.w_rad_s; a = D.ang_deg*deg;
            r = reconstruir_imu(t, D.ang_deg, w, 0.2, kal0.qang, kal0.qbias);
            dt = r.dt;
            % B0: el codigo del firmware sobre las entradas reconstruidas
            P = kalman_regimen(dt, kal0.qang, kal0.qbias, 0.2);
            k = struct('angle', a(1), 'bias', 0, 'P', P); ak = zeros(size(a)); ak(1) = a(1);
            for i = 2:numel(a)
                [k, ak(i)] = kalman_firmware(k, r.acc(i), r.giro(i), dt, kal0.qang, kal0.qbias, 0.2);
            end
            b0 = rms(ak - a)/deg;
            % vertical y sentido (igual que D7): theta del giro, ajuste exponencial
            th = a(1) + cumtrapz(t, w);
            s = sign(th(end) - th(1));
            [~, th_eq] = ajuste_exp(t, s*th, s*th(1), 15*deg);
            th_eq = s*th_eq; y = s*(th - th_eq);
            fin = 40*deg; if strcmp(arch, 'T3_caida_conetapa_libre_03.csv'), fin = 35*deg; end
            ia = find(y >= 10*deg, 1); i30 = find(y >= 30*deg, 1); ifin = find(y >= fin, 1);
            % B1: acelerometro predicho con theta medido; caja trabada (0 cuentas): x_dd = r_w theta_dd
            sw = s*w; thdd = sgolay_der(sw, dt);
            [~, ~, tl] = imu_modelo(y, sw, thdd, r_w*thdd, imu.h, g);
            acc_m = s*(r.acc - th_eq);              % reconstruido, marco de la simulacion
            idx = ia:ifin;
            b1 = rms(acc_m(idx) - tl(idx))/deg;
            % B2: cadena completa desde 10 deg (como D7), Kalman con el estado registrado
            wd = mean(sw(max(1, ia-2):ia+2));
            kk = kal0; kk.ang0 = s*(a(ia) - th_eq); kk.bias0 = 0;
            c = struct('th0', y(ia), 'thd0', wd, 't_fin', t(ifin) - t(ia) + 0.02, 'R_ext_bal', Rx, ...
                'juego_L', 0, 'juego_R', 0, 'Ts_banco', dt, 'Ts_imu', dt, 'kal', kk);
            o = simular_balancin(cfg, c);
            te = o.est_theta.t; ye = o.est_theta.y;
            em = s*(a(idx) - th_eq);                % estimado registrado, marco de la simulacion
            es = interp1(te, ye, t(idx) - t(ia), 'previous', 'extrap');
            b2 = rms(es - em)/deg;
            ts30 = o.theta.t(find(o.theta.y >= 30*deg, 1));
            est30s = interp1(te, ye, ts30, 'previous');
            pr('%-22s | %6.3f %6.4f | %7.2f %7.1f %7.1f | %7.1f %7.1f | %6.2f %6.1f %6.1f\n', ...
                strrep(arch(10:end-4), '_', ' '), b0, r.K0, b1, acc_m(i30)/deg, tl(i30)/deg, ...
                em(i30 - ia + 1)/deg, est30s/deg, b2, 30 - em(i30 - ia + 1)/deg, 30 - est30s/deg);
            R7(end+1).cfg = cfg; R7(end).arch = arch; R7(end).b0 = b0; R7(end).b1 = b1; %#ok<SAGROW>
            R7(end).acc30 = acc_m(i30)/deg; R7(end).pred30 = tl(i30)/deg;
            R7(end).est30m = em(i30 - ia + 1)/deg; R7(end).est30s = est30s/deg; R7(end).b2 = b2;
            R7(end).t = t(idx) - t(ia); R7(end).y = y(idx); R7(end).acc = acc_m(idx); R7(end).pred = tl(idx);
            R7(end).em = em; R7(end).es = es; R7(end).sq = r.sq;
            R7(end).ts = o.theta.t; R7(end).ys = o.theta.y; R7(end).tes = te; R7(end).yes = ye;
            R7(end).excl = strcmp(arch, 'T3_caida_conetapa_libre_03.csv');
        end
    end
end
m = ~[R7.excl];
pr('Columnas: B0 = RMS (deg) entre el Kalman en MATLAB y el registro, con las entradas reconstruidas;\n');
pr('  B1 = RMS (deg) del angulo del acel reconstruido contra el predicho, de 10 a 40 deg; acc@30 y pred@30:\n');
pr('  angulo del acel (reconstruido y predicho) cuando theta = 30 deg; est@30: lo que estimaba el Kalman\n');
pr('  (registro m, simulacion s) con theta = 30 deg; B2 = RMS estimado simulado - registrado; lag = 30 - est.\n');
pr('Resumen (11 caidas, sin la atajada):\n');
pr('  B0: %.4f deg como maximo (cuantizacion del registro: 0,0029 deg)\n', max([R7(m).b0]));
pr('  B1: RMS medio %.2f deg (%.2f a %.2f); desvio de la reconstruccion por cuantizacion %.2f deg\n', ...
    mean([R7(m).b1]), min([R7(m).b1]), max([R7(m).b1]), R7(1).sq/deg);
pr('  Con theta = 30 deg el acelerometro marca %.1f deg (medido, %.1f a %.1f) y el modelo %.1f: la aceleracion del\n', ...
    mean([R7(m).acc30]), min([R7(m).acc30]), max([R7(m).acc30]), mean([R7(m).pred30]));
pr('    punto de montaje cancela casi toda la gravedad (caida que rueda: a ~ (r_w + h) theta_dd ~ g theta).\n');
pr('  Atraso del Kalman a 30 deg: medido %.1f deg (%.1f a %.1f), simulado %.1f (%.1f a %.1f)\n', ...
    mean(30 - [R7(m).est30m]), min(30 - [R7(m).est30m]), max(30 - [R7(m).est30m]), ...
    mean(30 - [R7(m).est30s]), min(30 - [R7(m).est30s]), max(30 - [R7(m).est30s]));
pr('  B2: RMS medio %.2f deg (%.2f a %.2f)\n', mean([R7(m).b2]), min([R7(m).b2]), max([R7(m).b2]));

%% ===================== C. M6 =====================
pr('\n== C. M6: colgado, escalones de motor (rk = 0,2, Ts = 4 ms, comp = 1) ==\n');
config_N = 40; run(fullfile(raiz, 'variables.m'));
D = readtable(fullfile(dirT3, 'T3_colgado_motor_conetapa_01.csv'));
t = D.t_s; r = reconstruir_imu(t, D.ang_deg, D.w_rad_s, 0.2, kal0.qang, kal0.qbias); dt = r.dt;
wc = r.giro - mean(r.giro(t < t(1) + 0.5));
thg = cumtrapz(t, wc);                          % pitch relativo al inicio (giro crudo)
thdd = sgolay_der(wc, dt);
% compensacion del firmware: xdd_est de los encoders (dirL = dirR = 1)
p = kal0; p.Ts = dt; p.N = 40; p.R_WHEEL = r_w; p.CUENTAS_REV = 28;
e = estimador_firmware_inicio(p, D.pL(1), D.pR(1)); xe = zeros(size(t));
for i = 1:numel(t)
    [e, o] = estimador_firmware(e, 1, 0, 0, D.pL(i), D.pR(i), p); xe(i) = e.xddEst;
end
% colgado: theta = pi + c + thg (c: angulo inicial desconocido); eje fijo: x_dd = 0
best = [inf 0];
for cc = (-30:0.05:30)*deg
    [~, ~, tl] = imu_modelo(pi + cc + thg, wc, thdd, 0*thg, imu.h, g);
    for comp = [0 1]
        pred = tl + comp*xe/g;
        dd = angle(exp(1i*(r.acc(2:end) - pred(2:end))));
        dd = dd - mean(dd);
        v = rms(dd);
        if v < best(1), best = [v cc comp]; end
    end
end
for comp = [0 1]
    [~, ~, tl] = imu_modelo(pi + best(2) + thg, wc, thdd, 0*thg, imu.h, g);
    pred = tl + comp*xe/g; dd = angle(exp(1i*(r.acc(2:end) - pred(2:end)))); dd = dd - mean(dd);
    pr('comp = %d: RMS del acel reconstruido contra el predicho %.2f deg (cuantizacion %.2f)\n', comp, rms(dd)/deg, r.sq/deg);
    R.M6(comp+1) = rms(dd)/deg;
end
pr('  xdd_est del firmware con las ruedas en el aire: hasta %.1f m/s2 (%.0f deg de error en el angulo del acel)\n', ...
    max(abs(xe)), max(abs(xe))/g/deg);

save(fullfile(dirOut, 'D8_resultado.mat'), 'R', 'R7');
figura_M7(R7, dirOut);
fclose(flog);
fprintf('Listo: %s\n', fullfile(dirOut, 'D8_log.txt'));

%% ===================== funciones =====================
function d = sgolay_der(x, dt)
% derivada con Savitzky-Golay (orden 3, 21 muestras)
[~, G] = sgolay(3, 21);
d = conv(x, factorial(1)/(-dt)^1 * G(:, 2), 'same');
end

function [lam, c, ok] = ajuste_exp(t, y, y0, hasta)
% (copia de validar_D7_balancin.m) theta = c + A e^(lam t) + B e^(-lam t)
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

function figura_M7(R7, dirOut)
f = figure('Visible', 'off', 'Position', [100 100 1000 420]);
sel = {'T3_caida_conetapa_freno_01.csv', 'T3_caida_sinetapa_libre_03.csv'};
for k = 1:2
    q = R7(strcmp({R7.arch}, sel{k}));
    subplot(1, 2, k); hold on; grid on;
    plot(q.t, q.y*180/pi, 'k', 'LineWidth', 1.5);
    plot(q.t, q.em*180/pi, 'b', 'LineWidth', 1.2);
    plot(q.tes, q.yes*180/pi, 'b--', 'LineWidth', 1.2);
    plot(q.t, q.acc*180/pi, 'Color', [0.85 0.4 0]);
    plot(q.t, q.pred*180/pi, '--', 'Color', [0.85 0.4 0]);
    xlim([0 q.t(end)]);
    xlabel('t desde 10 deg [s]'); ylabel('angulo [deg]');
    title(strrep(sel{k}(10:end-4), '_', ' '));
    if k == 1
        legend({'\theta (giro integrado)', 'Kalman registrado', 'Kalman simulado', ...
            'acel. reconstruido', 'acel. predicho'}, 'Location', 'northwest');
    end
end
exportgraphics(f, fullfile(dirOut, 'fig_D8_M7.png'), 'Resolution', 150);
close(f);
end

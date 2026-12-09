function p3_oscilaciones()
% P3_OSCILACIONES  Valores de oscilacion en x y en theta, robot contra simulacion
% (pedido del profesor en C2). Casos: perfil final (LQR B + fv 25 + observador:
% perfil1_fv25_01, _02), LQR B + fv 35 (perfil1_fv35_02, perfil1_01), LQR sin
% filtro (lqr_obs_01, ganancias de D9) y PD (perfil2_01). Simulacion: validar_F4
% (mismo theta y theta_d al armar, V_bat, ganancias, fv), planta rigida con juego.
% Como se mide (robot y simulacion igual):
%   - senales: theta y x ESTIMADOS por el observador (lo que registra el robot),
%     PWM L; ventana = ultimos 15 s de los 20 s armados (t = 5..20 s), 200 Hz;
%   - banda rapida (vibracion): pasabanda 4-30 Hz (Butterworth de orden 4, fase
%     cero); frecuencia = pico del espectro de theta (Welch, 2,56 s, Hann) en
%     4-30 Hz; semiamplitud = raiz(2) x RMS de la senal filtrada;
%   - banda lenta (ciclo limite): pasabajos 2 Hz (Butterworth 4, fase cero);
%     periodo = 1/pico del espectro de x (FFT de la ventana, con ceros) en
%     0,1-2 Hz; semiamplitud = (max - min)/2 de la senal filtrada;
%   - total: desvio estandar de theta, x min/max, desvio estandar del PWM.
% Salida: datos/D9/procesado/P3/oscilaciones.csv y .txt, P3_oscilaciones_espectro.png/pdf.
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts', 'validacion'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');
fs = 200;
casos = {'F4_perfil4_01', 'Cascada (perfil final)'; 'F4_perfil4_02', 'Cascada (perfil final)'; 'F4_cascada_carga43_01', 'Cascada + carga 43 g (sim sin carga)'; ...
         'F4_perfil1_fv25_01', 'LQR B + fv 25'; 'F4_perfil1_fv25_02', 'LQR B + fv 25'; ...
         'F4_perfil1_fv35_02', 'LQR B + fv 35'; 'F4_perfil1_01', 'LQR B + fv 35'; ...
         'F4_lqr_obs_01', 'LQR D9 sin filtro'; 'F4_perfil2_01', 'PD + posicion'};
% simulacion elastica (k_c 0,2, zeta 0,25) del primer caso, para el espectro;
% antes que la rigida, asi el _validacion.txt que queda es el de la planta actual
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
Ve = validar_F4(fullfile(raiz, 'datos', 'F4', [casos{1,1} '.csv']), struct('fig', false, ...
    'cambios', struct('k_c', 0.2, 'c_c', 2*0.25*sqrt(0.2*mot.J*N^2))));
the = senales_sim(Ve, fs);
cols = {'caso', 'registro', 'fuente', 'f_rapida_Hz', 'th_rapida_grados', 'x_rapida_mm', 'T_lento_s', 'th_lenta_grados', 'x_lenta_mm', ...
        'th_desvio_grados', 'x_min_mm', 'x_max_mm', 'pwm_desvio'};
F = {};
for i = 1:size(casos, 1)
    V = validar_F4(fullfile(raiz, 'datos', 'F4', [casos{i,1} '.csv']), struct('fig', false));
    [thR, xR, pR] = senales_robot(V, fs);
    [thS, xS, pS] = senales_sim(V, fs);
    F(end+1, :) = [casos(i,2), {casos{i,1}(4:end)}, {'robot'}, num2cell(medir(thR, xR, pR, fs))]; %#ok<AGROW>
    F(end+1, :) = [casos(i,2), {casos{i,1}(4:end)}, {'sim'}, num2cell(medir(thS, xS, pS, fs))]; %#ok<AGROW>
    if i == 1, thR1 = thR; thS1 = thS; end
end
T = cell2table(F, 'VariableNames', cols);
writetable(T, fullfile(dirP, 'oscilaciones.csv'));
% tabla legible
fid = fopen(fullfile(dirP, 'oscilaciones.txt'), 'w');
fprintf(fid, '| Caso | Registro | Fuente | Rápida: f [Hz] | θ [°] | x [mm] | Lenta: T [s] | θ [°] | x [mm] | Desvío θ [°] | x mín / máx [mm] | Desvío PWM |\n');
fprintf(fid, '|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for k = 1:height(T)
    r = T(k, :);
    fprintf(fid, '| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s / %s | %s |\n', r.caso{1}, strrep(r.registro{1}, '_', '\_'), r.fuente{1}, ...
        c2(r.f_rapida_Hz), c2(r.th_rapida_grados), c2(r.x_rapida_mm), c2(r.T_lento_s), c2(r.th_lenta_grados), c2(r.x_lenta_mm), ...
        c2(r.th_desvio_grados), c2(r.x_min_mm), c2(r.x_max_mm), c2(r.pwm_desvio));
end
fclose(fid);
type(fullfile(dirP, 'oscilaciones.txt'));
% figura: espectro de theta, perfil final, robot contra simulacion rigida y elastica
f = figure('Visible', 'off', 'Position', [0 0 560 280]);
[P1, fr] = pwelch(detrend(thR1), hann(512), 256, 2048, fs);
P2 = pwelch(detrend(thS1), hann(512), 256, 2048, fs);  P3 = pwelch(detrend(the), hann(512), 256, 2048, fs);
yl = [1e-7 1e0];
patch([0 2 2 0], yl([1 1 2 2]), [0.9 0.9 0.9], 'EdgeColor', 'none', 'HandleVisibility', 'off'); hold on;
patch([4 30 30 4], yl([1 1 2 2]), [0.95 0.93 0.85], 'EdgeColor', 'none', 'HandleVisibility', 'off');
semilogy(fr, P1, 'k', 'DisplayName', 'robot (perfil4\_01, cascada)');
semilogy(fr, P2, 'Color', [0 0.447 0.741], 'LineWidth', 1.1, 'DisplayName', 'sim rígida con juego');
semilogy(fr, P3, 'Color', [0.85 0.325 0.098], 'LineWidth', 1.1, 'DisplayName', 'sim elástica k_c 0,2');
set(gca, 'YScale', 'log', 'FontSize', 8); ylim(yl); xlim([0 45]); grid on;
text(1, 3e-1, 'lenta', 'HorizontalAlignment', 'center', 'FontSize', 7); text(17, 3e-1, 'rápida (4-30 Hz)', 'HorizontalAlignment', 'center', 'FontSize', 7);
xlabel('f [Hz]'); ylabel('DEP de \theta [grados^2/Hz]'); legend('Location', 'northeast', 'FontSize', 7);
title('Cascada (perfil final), observador: espectro de \theta estimado (t = 5-20 s)', 'FontSize', 8);
exportgraphics(f, fullfile(dirP, 'P3_oscilaciones_espectro.png'), 'Resolution', 200);
exportgraphics(f, fullfile(dirP, 'P3_oscilaciones_espectro.pdf'), 'ContentType', 'vector');
close(f);
end

function [th, x, pw] = senales_robot(V, fs)
t = V.tR;  thv = V.thR*180/pi;  if V.H.est == 0, thv = V.thK*180/pi; end
tg = (5:1/fs:min(20, t(end)))';
th = interp1(t, thv, tg);  x = 1e3*interp1(t, V.xR, tg);  pw = interp1(t, double(V.uR), tg, 'previous');
end

function [th, x, pw] = senales_sim(V, fs)
o = V.o;  t = o.ctrl.t;  tg = (5:1/fs:min(20, t(end)))';
th = interp1(t, o.ctrl.y(:,4)*180/pi, tg);  x = 1e3*interp1(t, o.ctrl.y(:,2), tg);
pw = interp1(o.pwm.t, o.pwm.y(:,1), tg, 'previous', 'extrap');
end

function m = medir(th, x, pw, fs)
[bh, ah] = butter(4, [4 30]/(fs/2), 'bandpass');  [bl, al] = butter(4, 2/(fs/2), 'low');
thr = filtfilt(bh, ah, th - mean(th));  xr = filtfilt(bh, ah, x - mean(x));
thl = filtfilt(bl, al, th);  xl = filtfilt(bl, al, x);
[P, fr] = pwelch(detrend(th), hann(512), 256, 2048, fs);
b = fr >= 4 & fr <= 30;  fb = fr(b);  [~, k] = max(P(b));  f_r = fb(k);
n = 2^nextpow2(20*numel(x));  X = abs(fft(x - mean(x), n));  fx = (0:n-1)'*fs/n;
b = fx >= 0.1 & fx <= 2;  fb = fx(b);  [~, k] = max(X(b));  T_l = 1/fb(k);
m = [f_r, sqrt(2)*rms(thr), sqrt(2)*rms(xr), T_l, (max(thl) - min(thl))/2, (max(xl) - min(xl))/2, ...
     std(th), min(x), max(x), std(pw)];
end

function s = c2(v)
if ~isfinite(v), s = '-'; return; end
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

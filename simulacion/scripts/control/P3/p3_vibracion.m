function p3_vibracion()
% P3_VIBRACION  Frecuencia de la vibracion en el robot y si el modelo la reproduce.
% Robot: espectro (Welch, ultimos 15 s de 20) del giro (theta_d, giroscopo) y
% del PWM en F4_perfil1_fv25_01, _02 y F4_perfil1_fv35_02 (LQR B, observador).
% Modelo: balancin.slx con las mismas ganancias, fv y V_bat de cada registro:
%   - transmision rigida con juego (la planta actual: k_c = 50 N m/rad, numerico);
%   - hipotesis de elasticidad de la transmision (D9_control.md, 15.3):
%     k_c = 0,2 N m/rad, zeta = 0,25 (c_c = 2 zeta sqrt(k_c J_m N^2)). k_c y
%     c_c ya son parametros del bloque "Contacto unilateral" de la biblioteca:
%     no hace falta un bloque nuevo, solo cambiar el valor.
% theta_d simulado: el verdadero de la planta (el giroscopo mide eso mas ruido).
% Salida: datos/D9/procesado/P3/P3_5_vibracion.png/pdf y lineas en P3_log_vibracion.txt.
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');  if ~exist(dirP, 'dir'), mkdir(dirP); end
S = load(fullfile(raiz, 'datos', 'F3', 'diseno_F3.mat'));  D = S.DD.N20;
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
fs = 200;  deg = pi/180;
fid = fopen(fullfile(dirP, 'P3_log_vibracion.txt'), 'w');
lg = @(varargin) fprintf_dos(fid, varargin{:});
lg('P3.5 vibracion %s. Pico = maximo del espectro entre 4 y 60 Hz; RMS > 4 Hz del giro y del PWM (ultimos 15 s)\n', datestr(now));
regs = {'F4_perfil1_fv25_01', 'F4_perfil1_fv25_02', 'F4_perfil1_fv35_02'};
f = figure('Visible', 'off', 'Position', [0 0 760 300]);
cR = [0 0 0; 0.4 0.4 0.4; 0.6 0.6 0.6];
for i = 1:numel(regs)
    T = readtable(fullfile(raiz, 'datos', 'F4', [regs{i} '.csv']));
    H = jsondecode(fileread(fullfile(raiz, 'datos', 'F4', [regs{i} '_param.json'])));
    ia = find(T.armado == 1 & T.pausa == 0, 1);  r = ia:height(T);  t = T.t_s(r) - T.t_s(ia);
    g = (T.gy_raw(r)/H.glsb - H.gbias_dps)*deg;  pw = double(T.uL(r));
    k = t > t(end) - 15;
    [Pg, fr] = pwelch(detrend(g(k)), hann(512), 256, 1024, fs);  Pp = pwelch(detrend(pw(k)), hann(512), 256, 1024, fs);
    lg('   robot %-20s (fv %2.0f): giro pico %s Hz, RMS>4 Hz %s grados/s | PWM pico %s Hz, RMS>4 Hz %s\n', regs{i}(4:end), H.fv, ...
        c2(pico(fr, Pg)), c2(rms_banda(fr, Pg)/deg), c2(pico(fr, Pp)), c2(rms_banda(fr, Pp)));
    subplot(1, 2, 1); hold on; semilogy(fr, Pg, 'Color', cR(i,:), 'DisplayName', ['robot ' strrep(regs{i}(11:end), '_', ' ')]);
    subplot(1, 2, 2); hold on; semilogy(fr, Pp, 'Color', cR(i,:));
    if i == 1, H1 = H; end
end
% simulacion con la configuracion de perfil1_fv25_01
K = [H1.k1 H1.k2 H1.k3 H1.k4]*H1.vporn;  dv = drv; dv.V_bat = H1.vbat;
cc = struct('V_bat', H1.vbat, 'af', exp(-2*pi*H1.fv*D.Ts), 'ang_max', 30*deg);
mods = {50, 2*sqrt(50*mot.J*N^2), 'sim rigida con juego (k_c 50)', [0 0.447 0.741]; ...
        0.2, 2*0.25*sqrt(0.2*mot.J*N^2), 'sim elastica k_c 0,2, \zeta 0,25', [0.85 0.325 0.098]};
for m = 1:size(mods, 1)
    o = simular_D9(D, 'lqr', 'obs', struct('th0', 5*deg, 't_fin', 20, 'drv', dv, 'K', K, 'ctrl_cambios', cc, ...
        'k_c', mods{m,1}, 'c_c', mods{m,2}));
    tg = (0:1/fs:20)';
    g = interp1(o.theta_d.t, o.theta_d.y, tg, 'linear', 'extrap');  pw = interp1(o.pwm.t, o.pwm.y(:,1), tg, 'previous', 'extrap');
    k = tg > 5;  cae = any(o.ctrl.y(:,7) > 0);
    [Pg, fr] = pwelch(detrend(g(k)), hann(512), 256, 1024, fs);  Pp = pwelch(detrend(pw(k)), hann(512), 256, 1024, fs);
    lg('   %-34s: cae %d | giro pico %s Hz, RMS>4 Hz %s grados/s | PWM pico %s Hz, RMS>4 Hz %s\n', strrep(mods{m,3}, '\zeta', 'zeta'), cae, ...
        c2(pico(fr, Pg)), c2(rms_banda(fr, Pg)/deg), c2(pico(fr, Pp)), c2(rms_banda(fr, Pp)));
    subplot(1, 2, 1); semilogy(fr, Pg, 'Color', mods{m,4}, 'LineWidth', 1.1, 'DisplayName', mods{m,3});
    subplot(1, 2, 2); semilogy(fr, Pp, 'Color', mods{m,4}, 'LineWidth', 1.1);
end
subplot(1, 2, 1); set(gca, 'YScale', 'log'); xlim([0 60]); grid on; xlabel('f [Hz]'); ylabel('DEP de \theta_d [(rad/s)^2/Hz]'); legend('FontSize', 6, 'Location', 'southwest');
subplot(1, 2, 2); set(gca, 'YScale', 'log'); xlim([0 60]); grid on; xlabel('f [Hz]'); ylabel('DEP del PWM [1/Hz]');
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
exportgraphics(f, fullfile(dirP, 'P3_5_vibracion.png'), 'Resolution', 200);
exportgraphics(f, fullfile(dirP, 'P3_5_vibracion.pdf'), 'ContentType', 'vector');
close(f); fclose(fid);
end

function fp = pico(fr, P)
b = fr >= 4 & fr <= 60;  fb = fr(b);  [~, i] = max(P(b));  fp = fb(i);
end

function r = rms_banda(fr, P)
b = fr > 4;  r = sqrt(trapz(fr(b), P(b)));
end

function s = c2(v)
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

function fprintf_dos(fid, varargin)
fprintf(varargin{:});  fprintf(fid, varargin{:});
end

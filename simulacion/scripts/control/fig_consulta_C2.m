function fig_consulta_C2()
% FIG_CONSULTA_C2  Graficas para la consulta del 4/12 (C2), con los registros
% de la noche del 3/12 (firmware 969c505 + perfiles 2 y 3) y la simulacion
% de cada uno (validar_F4: mismo angulo y velocidad al armar, V_bat,
% ganancias, fv y estimador del registro). Salida en datos/D9/procesado/
% (png y pdf) y las metricas en fig_C2_metricas.txt.
%  A1) Observador contra Kalman del firmware (rk 0,2), con PD y con LQR B + fv 35:
%      perfil2_01 (PD + obs), perfil3_01 (PD + Kalman), perfil1_01 (LQR + obs),
%      perfil1_kalman_01 (LQR + Kalman). Real (continuo) y simulado (trazos).
%  A2) LQR (perfil1_01) contra PD (perfil2_01), los dos con observador.
%  A3) Ensayo de empujones con el dedo (perfil1_empujon_01): solo el registro.
% theta: el estimado por el estimador que usa el control (observador o
% Kalman), en el robot y en la simulacion. Metricas (regimen = ultimos 8 s):
% semiamplitud = (max - min)/2; desvio del PWM = desvio estandar del PWM L.
% Se citan con 2 cifras significativas (incertidumbre numerica del ciclo
% limite, D9_control.md seccion 5).
% IMPORTANTE: el filtro fv solo esta en control_D9_paso.m; la biblioteca en
% bloques no lo tiene (ver anexo). Estas figuras se
% generaron con el modelo armado con el control como MATLAB Function.
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirOut = fullfile(raiz, 'datos', 'D9', 'procesado');
dirF4 = fullfile(raiz, 'datos', 'F4');
fid = fopen(fullfile(dirOut, 'fig_C2_metricas.txt'), 'w');
fprintf(fid, 'fig_consulta_C2 %s (registros del 3/12 y su simulacion; 2 cifras significativas)\n', datestr(now));
fprintf(fid, '%-22s %-5s | %-18s | %-9s | %-7s | %-7s\n', 'registro', 'fuente', 'resultado', 'theta [g]', 'x [mm]', 'PWM std');

reg = {'F4_perfil2_01', 'PD + observador'; 'F4_perfil3_01', 'PD + Kalman (rk 0,2)'; ...
       'F4_perfil1_01', 'LQR B + fv 35 + observador'; 'F4_perfil1_kalman_01', 'LQR B + fv 35 + Kalman (rk 0,2)'};
for i = 1:size(reg, 1)
    V = validar_F4(fullfile(dirF4, [reg{i,1} '.csv']), struct('fig', false));
    [Rr, Ss] = senales(V);
    Q(i) = struct('Rr', Rr, 'Ss', Ss, 'nom', reg{i,2}, 'arch', reg{i,1}); %#ok<AGROW>
    for f = {'Rr', 'Ss'}
        z = Q(i).(f{1}); m = metr(z);
        fprintf(fid, '%-22s %-5s | %-18s | %-9s | %-7s | %-7s\n', reg{i,1}(4:end), ...
            strrep(strrep(f{1}, 'Rr', 'real'), 'Ss', 'sim'), m.res, m.th, m.x, m.pw);
    end
end

%% A1: observador contra Kalman (PD y LQR), real y simulado
cR = [0.15 0.6 0.2; 0.8 0.1 0.1];      % observador verde, Kalman rojo
f = figure('Visible', 'off', 'Position', [0 0 1200 650]);
par = {[1 2], 'PD + posicion (perfiles 2 y 3)'; [3 4], 'LQR B + fv 35 (perfil 1, con est 1 y est 0)'};
for j = 1:2
    for q = 1:2
        z = Q(par{j,1}(q));  c = cR(q,:);  cs = 0.5*c + 0.5;
        if q == 1, nm = 'observador'; else, nm = 'Kalman fw'; end
        subplot(2, 2, j); hold on;
        plot(z.Rr.t, z.Rr.th, '-', 'Color', c, 'DisplayName', sprintf('%s, real: %s', nm, metr(z.Rr).res));
        plot(z.Ss.t, z.Ss.th, '--', 'Color', cs, 'DisplayName', sprintf('%s, sim: %s', nm, metr(z.Ss).res));
        subplot(2, 2, 2 + j); hold on;
        plot(z.Rr.t, z.Rr.pw, '-', 'Color', c); plot(z.Ss.t, z.Ss.pw, '--', 'Color', cs);
    end
    subplot(2, 2, j); title(par{j,2}); ylabel('\theta estimado [grados]'); grid on; ylim([-35 35]); xlim([0 20]);
    legend('Location', 'southwest', 'FontSize', 8);
    subplot(2, 2, 2 + j); ylabel('PWM'); xlabel('t [s]'); grid on; ylim([-260 260]); xlim([0 20]);
end
sgtitle({'Observador (encoder + giro) contra Kalman del firmware: robot (continuo) y simulacion (trazos)', ...
    'PD: con el Kalman se cae en el robot y en la simulacion; LQR: con el Kalman balancea, con un ciclo mucho mayor'}, 'FontSize', 11);
guardar(f, dirOut, 'fig_C2_observador_vs_kalman');

%% A2: LQR contra PD, los dos con observador
col = {[0 0.447 0.741], [0.85 0.325 0.098]};
f = figure('Visible', 'off', 'Position', [0 0 1100 800]);
k2 = [3 1];
for j = 1:2
    z = Q(k2(j));  c = col{j};  cs = 0.55*c + 0.45;
    subplot(4, 2, j); hold on; plot(z.Rr.t, z.Rr.th, 'Color', c, 'DisplayName', 'real'); plot(z.Ss.t, z.Ss.th, '--', 'Color', cs, 'DisplayName', 'sim');
    title(sprintf('%s (%s)', z.nom, strrep(z.arch, '_', '\_'))); ylabel('\theta [grados]'); grid on; ylim([-8 8]); legend('Location', 'northeast');
    subplot(4, 2, 2 + j); hold on; plot(z.Rr.t, 1e3*z.Rr.x, 'Color', c); plot(z.Ss.t, 1e3*z.Ss.x, '--', 'Color', cs); ylabel('x [mm]'); grid on; ylim([-120 120]);
    subplot(4, 2, 4 + j); hold on; plot(z.Rr.t, z.Rr.pw, 'Color', c); plot(z.Ss.t, z.Ss.pw, '--', 'Color', cs); ylabel('PWM'); xlabel('t [s]'); grid on; ylim([-160 160]);
    mR = metr(z.Rr); mS = metr(z.Ss);
    tab = sprintf(['%-19s%-9s%s\ntheta (semiamp.)   %-8s %s\nx (semiamp.)       %-8s %s\ndesvio del PWM     %-8s %s'], ...
        z.nom, 'real', 'sim', [mR.th '°'], [mS.th '°'], [mR.x ' mm'], [mS.x ' mm'], mR.pw, mS.pw);
    ax = subplot(4, 2, 6 + j); axis(ax, 'off');
    text(ax, 0, 0.9, tab, 'FontName', 'Consolas', 'FontSize', 10, 'VerticalAlignment', 'top', 'Interpreter', 'none');
end
sgtitle({'LQR B + fv 35 contra PD + posicion, los dos con observador: robot (continuo) y simulacion (trazos)', ...
    'registros del 3/12; regimen = ultimos 8 s; 2 cifras significativas'}, 'FontSize', 11);
guardar(f, dirOut, 'fig_C2_lqr_vs_pd');

%% A3: empujones (solo el registro)
arch = fullfile(dirF4, 'F4_perfil1_empujon_01.csv');
T = readtable(arch);  ia = find(T.armado == 1 & T.pausa == 0, 1);
t = T.t_s(ia:end) - T.t_s(ia);  th = T.th_rad(ia:end)*180/pi;  x = T.x_m(ia:end);  pw = T.uL(ia:end);  fr = T.freno(ia:end);
kf = find(fr == 1, 1);  if isempty(kf), kf = numel(t); end
[pk, lk] = findpeaks(abs(th(1:kf)), 'MinPeakHeight', 8, 'MinPeakDistance', 200);   % empujones: picos > 8 grados, separados > 1 s
f = figure('Visible', 'off', 'Position', [0 0 1000 700]);
subplot(3,1,1); plot(t, th, 'Color', [0 0.447 0.741]); hold on; plot(t(lk), th(lk), 'kv', 'MarkerFaceColor', 'y');
for k = 1:numel(lk), text(t(lk(k)), th(lk(k)) + sign(th(lk(k)))*3, sprintf('%.0f°', th(lk(k))), 'HorizontalAlignment', 'center', 'FontSize', 8); end
if kf < numel(t), xline(t(kf), 'r--', sprintf('freno (|\\theta| > 30°) en t = %.1f s', t(kf))); end
ylabel('\theta (observador) [grados]'); grid on; ylim([-40 40]);
title(sprintf('Robot, LQR B + fv 35 + observador: empujones con el dedo (%s); %d recuperados y despues uno que lo pasa de 30°', 'F4\_perfil1\_empujon\_01', numel(lk)));
xlim([0 t(end)]);
subplot(3,1,2); plot(t, 1e3*x, 'Color', [0 0.447 0.741]); ylabel('x [mm]'); grid on; xlim([0 t(end)]);
subplot(3,1,3); plot(t, pw, 'Color', [0 0.447 0.741]); ylabel('PWM'); xlabel('t [s]'); grid on; ylim([-270 270]); xlim([0 t(end)]); yline([-255 255], 'k:');
guardar(f, dirOut, 'fig_C2_empujones');
fprintf(fid, '\nEmpujones (perfil1_empujon_01): picos de |theta| > 8 grados: %s grados en t = %s s; freno en t = %.1f s\n', ...
    mat2str(round(th(lk)', 0)), mat2str(round(t(lk)', 1)), t(kf));
fclose(fid);
type(fullfile(dirOut, 'fig_C2_metricas.txt'));
end

function [Rr, Ss] = senales(V)
% real: hasta que se desarma o frena; theta del estimador que usa el control
H = V.H;  n = numel(V.tR);
if H.est == 0, thR = V.thK; else, thR = V.thR; end
Rr = struct('t', V.tR, 'th', thR*180/pi, 'x', V.xR, 'pw', double(V.uR), 'cae', V.cae_real);
o = V.o;  tS = o.ctrl.t;  cy = o.ctrl.y;
Ss = struct('t', tS, 'th', cy(:,4)*180/pi, 'x', cy(:,2), ...
    'pw', interp1(o.pwm.t, o.pwm.y(:,1), tS, 'previous', 'extrap'), 'cae', logical(V.cae_sim));
Rr = cortar(Rr, find(abs(Rr.th) > H.angmax, 1));
Ss = cortar(Ss, find(cy(:,7) > 0, 1));
if n == 0, return; end
end

function z = cortar(z, k)
z.tcae = NaN;
if isempty(k), return; end
z.tcae = z.t(k);  r = 1:k;
z.t = z.t(r); z.th = z.th(r); z.x = z.x(r); z.pw = z.pw(r); z.cae = true;
end

function m = metr(z)
if z.cae
    m = struct('res', strrep(sprintf('SE CAE (%.1f s)', z.tcae), '.', ','), 'th', '-', 'x', '-', 'pw', '-'); return;
end
r = z.t >= z.t(end) - 8;
m.res = 'balancea';
m.th = c2((max(z.th(r)) - min(z.th(r)))/2);
m.x = c2(1e3*(max(z.x(r)) - min(z.x(r)))/2);
m.pw = c2(std(z.pw(r)));
end

function s = c2(v)
% 2 cifras significativas, coma decimal
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

function guardar(f, d, nombre)
exportgraphics(f, fullfile(d, [nombre '.png']), 'Resolution', 150);
exportgraphics(f, fullfile(d, [nombre '.pdf']), 'ContentType', 'vector');
close(f);
end

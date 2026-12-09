function p17_sesgo(b_real)
% P17_SESGO  LQR + PI (cascada) contra PD + PI (modo 3) con un sesgo residual
% realista del giroscopo (b_real [grados/s], por defecto -0,2) y, solo para el PD,
% sesgo 0 contra el peor caso (-3,2 grados/s). 5 grados quieto, 20 s, V_bat 8,2 V,
% observador, angmax 30. Necesita el modo 3 en bloques (copia parcheada).
% Salida: datos/D9/procesado/P17/P17_sesgo.txt y P17_sesgo.png/pdf.
if nargin < 1, b_real = -0.2; end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), fullfile(raiz, 'scripts', 'control', 'P17'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirO = fullfile(raiz, 'datos', 'D9', 'procesado', 'P17');
R = disenar_pd_acel(18, 50, false);  D = R.D;
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
dv = drv; dv.V_bat = 8.2;
casos = {'cas', D.cas.Ko, b_real, 'LQR + PI'; 'pda', [0 0 R.Kth R.Kw], b_real, 'PD + PI'; ...
         'pda', [0 0 R.Kth R.Kw], 0, 'PD + PI, sesgo 0'; 'pda', [0 0 R.Kth R.Kw], -3.2, 'PD + PI, sesgo -3,2'};
fid = fopen(fullfile(dirO, 'P17_sesgo.txt'), 'w');
fprintf(fid, 'P17 sesgo %s: 5 grados quieto, 20 s, V_bat 8,2 V; metricas en t = 5-20 s (o hasta la caida)\n', datestr(now));
Z = cell(4, 1);
for i = 1:4
    im = imu; im.b_res = casos{i,3};
    c = struct('th0', 5*pi/180, 't_fin', 20, 'drv', dv, 'K', casos{i,2}, 'imu', im, ...
        'ctrl_cambios', struct('V_bat', 8.2, 'ang_max', 30*pi/180));
    o = simular_D9(D, casos{i,1}, 'obs', c);
    t = o.theta.t;  th = o.theta.y*180/pi;  x = o.par.r_w*(interp1(o.alpha.t, o.alpha.y, t, 'previous', 'extrap') + o.theta.y);
    pw = interp1(o.pwm.t, o.pwm.y(:,1), t, 'previous', 'extrap');
    kf = find(o.ctrl.y(:,7) > 0, 1);  res = 'balancea';
    if ~isempty(kf), tc = o.ctrl.t(kf); r = t <= tc; t = t(r); th = th(r); x = x(r); pw = pw(r); res = sprintf('se cae a %.1f s', tc); end
    k = t >= 5;
    v = NaN; if any(k), v = (x(end) - x(find(k, 1)))/(t(end) - t(find(k, 1))); end
    s = sprintf('%-20s sesgo %5.1f dps: %-16s | theta sd %.2f grados | x(fin) %.0f mm, velocidad media %.0f mm/s | PWM sd %.0f', ...
        casos{i,4}, casos{i,3}, res, std(th(k)), 1e3*x(end), 1e3*v, std(pw(k)));
    fprintf('%s\n', s);  fprintf(fid, '%s\n', s);
    Z{i} = struct('t', t, 'th', th, 'x', x, 'pw', pw);
end
fclose(fid);
t0 = Z{3}.t; x0 = Z{3}.x; t2 = Z{2}.t; x2 = Z{2}.x; t32 = Z{4}.t; x32 = Z{4}.x;
save(fullfile(dirO, 'P17_sesgo_series.mat'), 't0', 'x0', 't2', 'x2', 't32', 'x32');   % para p17_robot
% figura compacta: LQR contra PD con el sesgo realista (theta, x, PWM) y, abajo, x del PD con sesgo 0 / -3,2
f = figure('Visible', 'off', 'Position', [0 0 760 560]);
cl = {[0.466 0.674 0.188], [0.85 0.325 0.098]};
for i = 1:2
    subplot(4, 1, 1); hold on; plot(Z{i}.t, Z{i}.th, 'Color', cl{i}, 'DisplayName', casos{i,4});
    subplot(4, 1, 2); hold on; plot(Z{i}.t, 1e3*Z{i}.x, 'Color', cl{i});
    subplot(4, 1, 3); hold on; plot(Z{i}.t, Z{i}.pw, 'Color', cl{i});
end
subplot(4,1,1); ylabel('\theta [°]'); grid on; legend('FontSize', 7, 'Location', 'northeast');
title(sprintf('Simulación no lineal, desde 5° quieto, sesgo residual del giróscopo %s °/s', strrep(num2str(b_real), '.', ',')), 'FontSize', 8);
subplot(4,1,2); ylabel('x [mm]'); grid on;
subplot(4,1,3); ylabel('PWM'); grid on; ylim([-150 150]);
subplot(4,1,4); hold on;
plot(Z{3}.t, Z{3}.x, 'Color', [0.4 0.4 0.4], 'DisplayName', 'PD + PI, sesgo 0');
plot(Z{2}.t, Z{2}.x, 'Color', cl{2}, 'DisplayName', sprintf('PD + PI, sesgo %s', strrep(num2str(b_real), '.', ',')));
plot(Z{4}.t, Z{4}.x, 'r', 'DisplayName', 'PD + PI, sesgo -3,2 (se cae)');
ylabel('x [m]'); xlabel('t [s]'); grid on; legend('FontSize', 7, 'Location', 'northwest');
set(findall(f, 'Type', 'axes'), 'FontSize', 8, 'XLim', [0 20]);
exportgraphics(f, fullfile(dirO, 'P17_sesgo.png'), 'Resolution', 200);
exportgraphics(f, fullfile(dirO, 'P17_sesgo.pdf'), 'ContentType', 'vector'); close(f);
end

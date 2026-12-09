function p3_arranque_cascada()
% P3_ARRANQUE_CASCADA  Cascada (control final): arranque desde distintos angulos
% (figura 5.2 del informe) y amplitudes maximas ante perturbaciones (5.3).
%  A) Robot (F4_cascada_arranque10_02, 15_01, 20_01) contra planta no lineal
%     (validar_F4: mismo theta y theta_d al armar, V_bat, Ko, PI) contra planta
%     lineal (D.cas.Acl de D9: estado medido, PI lineal, sin saturacion; mismo
%     theta0 y theta_d0). theta y x: estimados (robot y no lineal), del estado
%     (lineal). Metricas en los primeros 6 s: x max, PWM max (lineal: 255 v/V_bat,
%     puede pasar de 255) y tiempo con |PWM| >= 255.
%  B) Simulacion: theta0 = 5..25 grados (no lineal y lineal), limite de theta0,
%     empujon creciente (50 ms en el CM) y limite de theta_d0; angmax 30 como el robot.
% Salida: datos/D9/procesado/P3/P3_5_2_arranque_cascada.png/pdf, P3_log_arranque_cascada.txt.
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');  dF4 = fullfile(raiz, 'datos', 'F4');
S = load(fullfile(raiz, 'datos', 'F3', 'diseno_F3.mat'));  D = S.DD.N20;
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));  D.signo = ctrl.signo;
fid = fopen(fullfile(dirP, 'P3_log_arranque_cascada.txt'), 'w');
lg = @(varargin) fprintf_dos(fid, varargin{:});
lg('P3 arranque y amplitudes, cascada %s. 2 cifras significativas.\n', datestr(now));

%% A) robot contra no lineal contra lineal
regs = {'F4_cascada_arranque10_02', 'F4_cascada_arranque15_01', 'F4_cascada_arranque20_01'};
lg('\nA) Arranque (primeros 6 s): theta0 al armar | x max [mm] robot / no lineal / lineal | PWM max | tiempo saturado [s]\n');
f = figure('Visible', 'off', 'Position', [0 0 760 470]);
for j = 1:numel(regs)
    V = validar_F4(fullfile(dF4, [regs{j} '.csv']), struct('fig', false));
    T = readtable(fullfile(dF4, [regs{j} '.csv']));  ia = find(T.armado == 1 & T.pausa == 0, 1);
    th0 = T.th_rad(ia);  thd0 = T.thd_rad_s(ia);  Vb = V.H.vbat;
    t6 = 6;
    % robot
    k = V.tR <= t6;  tR = V.tR(k);  thR = V.thR(k)*180/pi;  xR = V.xR(k);  pR = double(V.uR(k));
    % no lineal
    o = V.o;  kn = o.ctrl.t <= t6;  tN = o.ctrl.t(kn);  thN = o.ctrl.y(kn,4)*180/pi;  xN = o.ctrl.y(kn,2);
    kp = o.pwm.t <= t6;  tP = o.pwm.t(kp);  pN = o.pwm.y(kp,1);
    satN = sum(diff(tP).*(abs(pN(1:end-1)) >= 255));
    % lineal (cascada de D9, estado medido)
    L = lin_cas(D, th0, thd0, 0, t6, Vb, r_w);
    lg('   %-24s %s grados (thd0 %s rad/s) | x %s / %s / %s | PWM %s / %s / %s | sat %s / %s / %s\n', regs{j}(4:end), ...
        c2(th0*180/pi), c2(thd0), c2(1e3*max(abs(xR))), c2(1e3*max(abs(xN))), c2(1e3*max(abs(L.x))), ...
        c2(max(abs(pR))), c2(max(abs(pN))), c2(max(abs(L.pw))), c2(0.005*sum(abs(pR) >= 255)), c2(satN), c2(L.Ts*sum(abs(L.pw) >= 255)));
    subplot(3, 3, j); hold on; plot(tR, thR, 'k'); plot(tN, thN, 'Color', [0.466 0.674 0.188]); plot(L.t, L.th, '--', 'Color', [0.5 0.5 0.5]);
    title(sprintf('\\theta_0 = %s°', c2(th0*180/pi)), 'FontSize', 8); grid on; xlim([0 3]); if j == 1, ylabel('\theta [°]'); legend({'robot', 'no lineal', 'lineal'}, 'FontSize', 6); end
    subplot(3, 3, 3 + j); hold on; plot(tR, 1e3*xR, 'k'); plot(tN, 1e3*xN, 'Color', [0.466 0.674 0.188]); plot(L.t, 1e3*L.x, '--', 'Color', [0.5 0.5 0.5]);
    grid on; xlim([0 6]); if j == 1, ylabel('x [mm]'); end
    subplot(3, 3, 6 + j); hold on; plot(tR, pR, 'k'); plot(tP, pN, 'Color', [0.466 0.674 0.188]); plot(L.t, L.pw, '--', 'Color', [0.5 0.5 0.5]);
    yline([-255 255], 'k:'); grid on; xlim([0 1.5]); ylim([-320 320]); xlabel('t [s]'); if j == 1, ylabel('PWM'); end
end
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
guardar(f, dirP, 'P3_5_2_arranque_cascada');

%% B) simulacion: barrido de theta0, limites y empujon
Vb = 8.19;  dv = drv; dv.V_bat = Vb;  deg = pi/180;
nl = @(th0, thd0, imp, tf) sim_nl(D, th0, thd0, imp, tf, dv, Vb);
lg('\nB1) Barrido de theta0 (quieto, 6 s), cascada: no lineal (angmax 30) | lineal\n');
for th0 = 5:5:25
    N1 = nl(th0*deg, 0, 0, 6);  L = lin_cas(D, th0*deg, 0, 0, 6, Vb, r_w);
    lg('   %2d grados: %-9s x max %s mm, PWM max %s, sat %s s | lineal: x max %s mm, PWM eq. %s\n', th0, N1.res, ...
        c2(1e3*N1.xmax), c2(N1.pwmax), c2(N1.sat), c2(1e3*max(abs(L.x))), c2(max(abs(L.pw))));
end
lim = biseccion(@(v) nl(v*deg, 0, 0, 4).cae, 25, 29.9, 4);
lg('   limite de theta0 (angmax 30): entre %s y %s grados\n', c2(lim(1)), c2(lim(2)));
lg('\nB2) Empujon creciente (50 ms en t = 1 s, desde la vertical, 5 s), cascada, no lineal | lineal por mN s\n');
L1 = lin_cas(D, 0, 0, 1e-3, 5, Vb, r_w);
lg('   lineal, por mN s: theta max %s grados, x max %s mm, PWM eq. %s (llega a 255 con %s mN s)\n', ...
    c2(max(abs(L1.th))), c2(1e3*max(abs(L1.x))), c2(max(abs(L1.pw))), c2(255/max(abs(L1.pw))));
for imp = [10 20 30 40 50 60 70 80 100]
    N1 = nl(0, 0, imp*1e-3, 5);
    lg('   %3d mN s: %-9s theta max %s grados, x max %s mm, PWM max %s, sat %s s\n', imp, N1.res, c2(N1.thmax), c2(1e3*N1.xmax), c2(N1.pwmax), c2(N1.sat));
    if N1.cae, break, end
end
thd = biseccion(@(v) nl(0, v, 0, 4).cae, 1, 15, 4);
lg('   limite de theta_d0 (desde la vertical): entre %s y %s rad/s\n', c2(thd(1)), c2(thd(2)));
fclose(fid);
end

function L = lin_cas(D, th0, thd0, imp, tfin, Vb, rw)
% cascada lineal de D9: xi = [x; x_d; theta; theta_d; alpha anterior; integral], v = Kv xi
Ts = D.Ts;  n = round(tfin/Ts);  A = D.cas.Acl;  Kv = D.cas.Kv;
s0 = [rw*th0; 0; th0; thd0];  xi = [s0; D.Calpha*s0; 0];
L.t = (0:n-1)'*Ts;  L.th = zeros(n,1); L.x = L.th; L.pw = L.th;  L.Ts = Ts;
for k = 1:n
    if imp ~= 0 && k == round(1/Ts), xi(1:4) = xi(1:4) + D.Bd_c*imp; end
    L.th(k) = xi(3)*180/pi;  L.x(k) = xi(1);  L.pw(k) = D.signo*255*(Kv*xi)/Vb;   % PWM con el signo del driver, como el robot
    xi = A*xi;
end
end

function N = sim_nl(D, th0, thd0, imp, tf, dv, Vb)
c = struct('th0', th0, 'thd0', thd0, 't_fin', tf, 'drv', dv, 'ctrl_cambios', struct('V_bat', Vb, 'ang_max', 30*pi/180));
if imp ~= 0, c.ent_emp = [0 0; 1 imp/0.05; 1.05 0]; end
o = simular_D9(D, 'cas', 'obs', c);
t = o.theta.t;  th = o.theta.y*180/pi;  x = o.par.r_w*(interp1(o.alpha.t, o.alpha.y, t, 'previous', 'extrap') + o.theta.y);
kf = find(o.ctrl.y(:,7) > 0, 1);  N.cae = ~isempty(kf);
tp = o.pwm.t;  pw = o.pwm.y(:,1);
if N.cae
    tc = o.ctrl.t(kf);  r = t <= tc;  t = t(r); th = th(r); x = x(r);  rp = tp <= tc;  tp = tp(rp);  pw = pw(rp);
    N.res = sprintf('CAE %ss', strrep(sprintf('%.2f', tc), '.', ','));
else
    N.res = 'balancea';
end
N.thmax = max(abs(th));  N.xmax = max(abs(x));  N.pwmax = max(abs(pw));
N.sat = sum(diff(tp).*(abs(pw(1:end-1)) >= 255));
end

function lim = biseccion(cae, a, b, n)
if ~cae(b), lim = [b Inf]; return; end
if cae(a), lim = [-Inf a]; return; end
for i = 1:n, m = (a + b)/2; if cae(m), b = m; else, a = m; end, end
lim = [a b];
end

function s = c2(v)
if ~isfinite(v), s = sprintf('%g', v); return; end
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

function guardar(f, d, nombre)
exportgraphics(f, fullfile(d, [nombre '.png']), 'Resolution', 200);
exportgraphics(f, fullfile(d, [nombre '.pdf']), 'ContentType', 'vector');
close(f);
end

function fprintf_dos(fid, varargin)
fprintf(varargin{:});  fprintf(fid, varargin{:});
end

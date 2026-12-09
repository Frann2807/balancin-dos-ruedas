function p3_simulaciones(solo1)
% p3_simulaciones(true): solo la parte 1 (figura P3_1), con su log en P3_log_1.txt
% P3_SIMULACIONES  Simulaciones pedidas en la consulta C2 (plan v4, P3), N = 20:
%  1) lineal contra no lineal, misma condicion inicial (theta0 = 10 grados);
%  2) arranque desde theta0 = 5..25 grados y el limite;
%  3) amplitudes maximas ante un empujon creciente (y theta_d0) hasta la falla.
% Controladores: LQR B (k del perfil 1) con fv 25, y el PD de D9 (perfil 2, sin
% filtro); los dos con el observador (encoder + giro), como en el robot.
% Planta lineal: modelo de estados discreto de D9 (D.Ad, D.Bd; empujon con
% D.Bd_c), con el MISMO observador, filtro y ley que el firmware, sin
% saturacion, sin friccion, sin juego, sin cuantizacion ni ruido. "PWM
% equivalente" = 255 v / V_bat (puede pasar de 255: indica saturacion).
% Planta no lineal: balancin.slx completo (simular_D9). theta y x: los
% verdaderos de la planta. Freno (se cae) con |theta estimado| > angmax: 30
% grados como en el robot; el limite "fisico" se busca con angmax 80.
% Salida: datos/D9/procesado/P3/ (figuras chicas, png y pdf; P3_log.txt; P3.mat).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');  if ~exist(dirP, 'dir'), mkdir(dirP); end
S = load(fullfile(raiz, 'datos', 'F3', 'diseno_F3.mat'));  D = S.DD.N20;
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
vpn = D.firmware.V_por_N;  Vb = 8.2;  deg = pi/180;
C = struct('nom', {'LQR B + fv 25', 'PD + posicion'}, 'K', {[-11.413 -10.423 -15.655 -1.104]*vpn, D.K_pd}, ...
    'af', {exp(-2*pi*25*D.Ts), 0}, 'col', {[0 0.447 0.741], [0.85 0.325 0.098]});
if nargin < 1, solo1 = false; end
if solo1, fid = fopen(fullfile(dirP, 'P3_log_1.txt'), 'w'); else, fid = fopen(fullfile(dirP, 'P3_log.txt'), 'w'); end
lg = @(varargin) fprintf_dos(fid, varargin{:});
lg('P3 %s. N = 20, V_bat %.2f V, observador; LQR B (k perfil 1) + fv 25; PD de D9 sin filtro. 2 cifras significativas.\n', datestr(now), Vb);

%% 1) Lineal contra no lineal, theta0 = 10 grados
lg('\n1) Lineal contra no lineal, theta0 = 10 grados, 6 s\n');
f = figure('Visible', 'off', 'Position', [0 0 760 520]);
for j = 1:2
    L = sim_lin(D, C(j), 10*deg, 0, 0, 6, Vb, r_w);
    N = sim_nl(D, C(j), 10*deg, 0, 0, 6, Vb, 30);
    R1(j) = struct('L', L, 'N', N); %#ok<AGROW>
    tt = N.t;  thL = interp1(L.t, L.th, tt);  xL = interp1(L.t, L.x, tt);
    e1 = tt <= 1;  e2 = tt > 3;
    lg('   %-14s | theta max lin %s / nl %s grados | x max lin %s / nl %s mm | PWM max lin %s (equiv.) / nl %s | dif. RMS de theta: primer segundo %s, ultimos 3 s %s grados; nl: theta +-%s en regimen (lin: %s)\n', ...
        C(j).nom, c2(max(abs(L.th))), c2(max(abs(N.th))), c2(1e3*max(abs(L.x))), c2(1e3*max(abs(N.x))), c2(max(abs(L.pw))), c2(max(abs(N.pw))), ...
        c2(rms(thL(e1) - N.th(e1))), c2(rms(thL(e2) - N.th(e2))), c2((max(N.th(e2)) - min(N.th(e2)))/2), c2((max(thL(e2)) - min(thL(e2)))/2));
    subplot(3, 2, j); hold on; plot(N.t, N.th, 'Color', C(j).col); plot(L.t, L.th, 'k--'); title(C(j).nom, 'FontSize', 9); grid on;
    if j == 1, ylabel('\theta [°]'); legend({'no lineal', 'lineal'}, 'FontSize', 7); end
    subplot(3, 2, 2 + j); hold on; plot(N.t, 1e3*N.x, 'Color', C(j).col); plot(L.t, 1e3*L.x, 'k--'); grid on; if j == 1, ylabel('x [mm]'); end
    subplot(3, 2, 4 + j); hold on; plot(N.t, N.pw, 'Color', C(j).col); plot(L.t, L.pw, 'k--'); yline([-255 255], 'k:'); grid on; ylim([-300 300]);
    if j == 1, ylabel('PWM'); end; xlabel('t [s]');
end
achicar(f); guardar(f, dirP, 'P3_1_lineal_vs_no_lineal');
if solo1, fclose(fid); return; end

%% 2) Arranque desde theta0 = 5..25 grados, y el limite
th0s = 5:5:25;
lg('\n2) Arranque desde theta0 (quieto), 6 s; no lineal con angmax 30 (como el robot)\n');
lg('   %-14s %5s | %-26s | %-34s\n', 'control', 'th0', 'lineal: x max / PWM eq. max', 'no lineal: resultado, x max, PWM max, satura');
f = figure('Visible', 'off', 'Position', [0 0 760 420]);
cm = parula(numel(th0s) + 1);
for j = 1:2
    for i = 1:numel(th0s)
        L = sim_lin(D, C(j), th0s(i)*deg, 0, 0, 6, Vb, r_w);
        N = sim_nl(D, C(j), th0s(i)*deg, 0, 0, 6, Vb, 30);
        R2(j, i) = struct('th0', th0s(i), 'L', resumen(L), 'N', resumen(N)); %#ok<AGROW>
        lg('   %-14s %5d | x %5s mm, PWM %5s     | %-9s x %5s mm, PWM %4s, sat %s %%\n', C(j).nom, th0s(i), ...
            c2(1e3*max(abs(L.x))), c2(max(abs(L.pw))), N.res, c2(1e3*max(abs(N.x))), c2(max(abs(N.pw))), c2(100*N.sat));
        subplot(2, 2, j); hold on; plot(N.t, N.th, 'Color', cm(i,:)); plot(L.t, L.th, ':', 'Color', cm(i,:));
        subplot(2, 2, 2 + j); hold on; plot(N.t, 1e3*N.x, 'Color', cm(i,:)); plot(L.t, 1e3*L.x, ':', 'Color', cm(i,:));
    end
    subplot(2, 2, j); title(sprintf('%s: \\theta_0 = 5-25°', C(j).nom), 'FontSize', 9); grid on; xlim([0 3]); if j == 1, ylabel('\theta [°]'); end
    subplot(2, 2, 2 + j); grid on; xlim([0 6]); xlabel('t [s]'); if j == 1, ylabel('x [mm]'); end
end
achicar(f); guardar(f, dirP, 'P3_2_arranque_angulos');
lg('   (lineal: continuo = no lineal, punteado = lineal; el lineal siempre estabiliza: no tiene saturacion)\n');
for j = 1:2
    for am = [30 80]
        lim = biseccion(@(v) sim_nl(D, C(j), v*deg, 0, 0, 4, Vb, am).cae, 25, 79, 5);
        lg('   limite de theta0 (no lineal, angmax %d): %s entre %s y %s grados\n', am, C(j).nom, c2(lim(1)), c2(lim(2)));
        R2lim(j, 1 + (am == 80)) = struct('am', am, 'lim', lim); %#ok<AGROW>
    end
end

%% 3) Empujon creciente (pulso de 50 ms en el CM, desde la vertical) y theta_d0
lg('\n3) Empujon creciente (50 ms en t = 1 s, desde la vertical, 5 s), no lineal con angmax 30; lineal: escala con el impulso\n');
imps = [10 20 30 40 50 60 70 80 100 120];   % [mN s]
f = figure('Visible', 'off', 'Position', [0 0 760 300]);
for j = 1:2
    L1 = sim_lin(D, C(j), 0, 0, 1e-3, 5, Vb, r_w);    % 1 mN s
    lg('   %-14s lineal, por mN s: theta max %s grados, x max %s mm, PWM eq. %s (llega a 255 con %s mN s)\n', C(j).nom, ...
        c2(max(abs(L1.th))), c2(1e3*max(abs(L1.x))), c2(max(abs(L1.pw))), c2(255/max(abs(L1.pw))));
    M = nan(numel(imps), 5);
    for i = 1:numel(imps)
        N = sim_nl(D, C(j), 0, 0, imps(i)*1e-3, 5, Vb, 30);
        M(i, :) = [imps(i), max(abs(N.th)), 1e3*max(abs(N.x)), max(abs(N.pw)), N.cae];
        lg('   %-14s %4d mN s: %-9s theta max %5s grados, x max %5s mm, PWM max %4s, sat %s %%\n', C(j).nom, imps(i), N.res, ...
            c2(M(i,2)), c2(M(i,3)), c2(M(i,4)), c2(100*N.sat));
        if N.cae, break, end
    end
    R3(j).M = M; R3(j).L1 = resumen(L1); %#ok<AGROW>
    ok = M(:,5) == 0 & ~isnan(M(:,1));
    subplot(1, 3, 1); hold on; plot(M(ok,1), M(ok,2), 'o-', 'Color', C(j).col); plot(imps, max(abs(L1.th))*imps, '--', 'Color', C(j).col);
    subplot(1, 3, 2); hold on; plot(M(ok,1), M(ok,3), 'o-', 'Color', C(j).col); plot(imps, 1e3*max(abs(L1.x))*imps, '--', 'Color', C(j).col);
    subplot(1, 3, 3); hold on; plot(M(ok,1), M(ok,4), 'o-', 'Color', C(j).col, 'DisplayName', [C(j).nom ' (no lineal)']);
    plot(imps, max(abs(L1.pw))*imps, '--', 'Color', C(j).col, 'DisplayName', 'lineal');
    k = find(M(:,5) == 1, 1);
    if ~isempty(k), subplot(1, 3, 1); plot(M(k,1), 30, 'x', 'Color', C(j).col, 'MarkerSize', 9, 'LineWidth', 1.5, 'HandleVisibility', 'off'); end
    thd = biseccion(@(v) sim_nl(D, C(j), 0, v, 0, 4, Vb, 30).cae, 1, 15, 5);
    lg('   %-14s limite de theta_d0 (desde la vertical, angmax 30): entre %s y %s rad/s\n', C(j).nom, c2(thd(1)), c2(thd(2)));
    R3(j).thd = thd; %#ok<AGROW>
end
subplot(1, 3, 1); ylabel('\theta max [°]'); xlabel('impulso [mN s]'); grid on; ylim([0 35]); yline(30, 'k:');
subplot(1, 3, 2); ylabel('x max [mm]'); xlabel('impulso [mN s]'); grid on;
subplot(1, 3, 3); ylabel('PWM max'); xlabel('impulso [mN s]'); grid on; ylim([0 400]); yline(255, 'k:', 'HandleVisibility', 'off'); legend('Location', 'southeast', 'FontSize', 6);
achicar(f); guardar(f, dirP, 'P3_3_empujon_creciente');
save(fullfile(dirP, 'P3.mat'), 'R1', 'R2', 'R2lim', 'R3');
fclose(fid);
end

function L = sim_lin(D, C, th0, thd0, imp, tfin, Vb, rw)
% planta lineal discreta + observador + filtro + ley, como el firmware, sin saturar
O = D.obs0;  Ts = D.Ts;  n = round(tfin/Ts);
s = [rw*th0; 0; th0; thd0];  xp = [rw*th0; 0; th0; 0; 0];  up = 0;  vf = 0;
kimp = round(1/Ts);
L.t = (0:n-1)'*Ts;  L.th = zeros(n,1); L.x = L.th; L.pw = L.th;
for k = 1:n
    if imp ~= 0 && k == kimp, s = s + D.Bd_c*imp; end
    y = [s(1)/rw - s(3); s(4)];                       % alpha (rueda respecto del cuerpo) y giro
    xa = xp + O.M*(y - O.C*xp - O.D*up);
    v = -C.K*xa(1:4);  vf = C.af*vf + (1 - C.af)*v;  v = vf;
    L.th(k) = s(3)*180/pi;  L.x(k) = s(1);  L.pw(k) = -255*v/Vb;   % signo del driver (ctrl.signo = -1 con N = 20), como el robot
    s = D.Ad*s + D.Bd*v;
    xp = O.Ad*xa + O.Bd*v;  up = v;
end
L.cae = false;  L.sat = mean(abs(L.pw) >= 255);  L.res = 'balancea';
end

function N = sim_nl(D, C, th0, thd0, imp, tfin, Vb, am)
dv = drv_de(); dv.V_bat = Vb;
cc = struct('V_bat', Vb, 'af', C.af, 'ang_max', am*pi/180);
c = struct('th0', th0, 'thd0', thd0, 't_fin', tfin, 'drv', dv, 'K', C.K, 'ctrl_cambios', cc);
if imp ~= 0, c.ent_emp = [0 0; 1 imp/0.05; 1.05 0]; end
o = simular_D9(D, 'lqr', 'obs', c);
N.t = o.theta.t;  N.th = o.theta.y*180/pi;
N.x = o.par.r_w*(interp1(o.alpha.t, o.alpha.y, N.t, 'previous', 'extrap') + o.theta.y);
N.pw = interp1(o.pwm.t, o.pwm.y(:,1), N.t, 'previous', 'extrap');
kf = find(o.ctrl.y(:,7) > 0, 1);
N.cae = ~isempty(kf);
if N.cae
    r = N.t <= o.ctrl.t(kf);  N.t = N.t(r); N.th = N.th(r); N.x = N.x(r); N.pw = N.pw(r);
    N.res = sprintf('CAE %ss', strrep(sprintf('%.2f', o.ctrl.t(kf)), '.', ','));
else
    N.res = 'balancea';
end
N.sat = mean(abs(N.pw) >= 255);
end

function r = resumen(z)
r = struct('cae', z.cae, 'thmax', max(abs(z.th)), 'xmax', max(abs(z.x)), 'pwmax', max(abs(z.pw)), 'sat', z.sat);
end

function lim = biseccion(cae, a, b, n)
% a: no se cae, b: se cae (si b no se cae, devuelve [b Inf])
if ~cae(b), lim = [b Inf]; return; end
if cae(a), lim = [-Inf a]; return; end
for i = 1:n, m = (a + b)/2; if cae(m), b = m; else, a = m; end, end
lim = [a b];
end

function dv = drv_de()
persistent d
if isempty(d)
    raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
    config_N = 20; variables_silencio = true; %#ok<NASGU>
    run(fullfile(raiz, 'variables.m'));  d = drv;
end
dv = d;
end

function s = c2(v)
if ~isfinite(v), s = sprintf('%g', v); return; end
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

function achicar(f)
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
end

function guardar(f, d, nombre)
exportgraphics(f, fullfile(d, [nombre '.png']), 'Resolution', 200);
exportgraphics(f, fullfile(d, [nombre '.pdf']), 'ContentType', 'vector');
close(f);
end

function fprintf_dos(fid, varargin)
fprintf(varargin{:});  fprintf(fid, varargin{:});
end

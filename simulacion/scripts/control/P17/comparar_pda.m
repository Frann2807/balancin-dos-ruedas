function comparar_pda(wc, mf)
% COMPARAR_PDA  PD de angulo en aceleracion (modo 3) contra la cascada LQR (modo 2),
% en las mismas circunstancias: planta N = 20, observador, PI de D6, saturacion,
% V_bat 8,2 V, angmax 30. Lineal (estado medido, sin saturar) y no lineal.
% La no lineal necesita la biblioteca con el modo 3 en bloques: correr en la copia
% parcheada (parche_modo3.m) o cuando el modo 3 este en lib_balancin.
% Salida: datos/D9/procesado/P17/ (log y figura).
if nargin < 1, wc = 18; mf = 50; end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), fullfile(raiz, 'scripts', 'control', 'P17'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirO = fullfile(raiz, 'datos', 'D9', 'procesado', 'P17');  if ~exist(dirO, 'dir'), mkdir(dirO); end
R = disenar_pd_acel(wc, mf, false);  D = R.D;
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
Vb = 8.2;  deg = pi/180;
R.lqr_m = margen(lazo_cas(D, D.cas.Ko));
fid = fopen(fullfile(dirO, 'P17_comparacion.txt'), 'w');
lg = @(varargin) fprintf_dos(fid, varargin{:});
lg('P17 %s: PD de angulo en aceleracion (wc %g rad/s, MF %g grados: Kth %.4g rad/s^2 por rad, Kw %.4g rad/s^2 por rad/s) contra cascada LQR (Ko de D9)\n', ...
    datestr(now), wc, mf, R.Kth, R.Kw);
lg('Margenes en la tension de la planta: PD %s-%s, %s grados, %s ms | LQR %s-%s, %s grados, %s ms\n', c2(R.m_v(1)), c2(R.m_v(2)), c2(R.m_v(3)), c2(1e3*R.m_v(4)), ...
    c2(R.lqr_m(1)), c2(R.lqr_m(2)), c2(R.lqr_m(3)), c2(1e3*R.lqr_m(4)));
C = {'pda', [0 0 R.Kth R.Kw], 'PD acel'; 'cas', D.cas.Ko, 'LQR cascada'};
% --- lineal: 5 grados y arranques
lg('\nLineal (estado medido, sin saturar): theta0 | PWM eq. max | x max | x y xd a los 8 s\n');
for th0 = [5 11 16 21]
    for j = 1:2
        L = lineal(D, C{j,1}, C{j,2}, th0*deg, Vb);
        lg('   %-11s %2d grados | PWM %s | x max %s mm | x(8 s) %s mm, xd(8 s) %s mm/s\n', C{j,3}, th0, c2(L.pw), c2(1e3*L.xmax), c2(1e3*L.x8), c2(1e3*L.xd8));
    end
end
% --- no lineal
dv0 = drv; dv0.V_bat = Vb;
lg('\nNo lineal, regimen (5 grados quieto, 20 s; metricas en t = 5-20 s)\n');
f = figure('Visible', 'off', 'Position', [0 0 760 420]);  col = {[0.85 0.325 0.098], [0.466 0.674 0.188]};
for j = 1:2
    N = nl(D, C(j,:), 5*deg, 0, 0, 20, dv0, Vb, struct());
    k = N.t >= 5;
    lg('   %-11s %s | theta sd %s grados | x de %s a %s mm, x(20 s) %s mm, velocidad media en 5-20 s %s mm/s | PWM sd %s\n', C{j,3}, N.res, ...
        c2(std(N.th(k))), c2(1e3*min(N.x(k))), c2(1e3*max(N.x(k))), c2(1e3*N.x(end)), c2(1e3*(N.x(end) - N.x(find(k, 1)))/15), c2(std(N.pw(k))));
    subplot(3, 1, 1); hold on; plot(N.t, N.th, 'Color', col{j}, 'DisplayName', C{j,3});
    subplot(3, 1, 2); hold on; plot(N.t, 1e3*N.x, 'Color', col{j});
    subplot(3, 1, 3); hold on; plot(N.t, N.pw, 'Color', col{j});
end
subplot(3,1,1); ylabel('\theta [°]'); grid on; legend('FontSize', 7); title('Planta no lineal, desde 5° quieto: PD de ángulo (aceleración) contra LQR, los dos sobre el PI', 'FontSize', 8);
subplot(3,1,2); ylabel('x [mm]'); grid on;
subplot(3,1,3); ylabel('PWM'); xlabel('t [s]'); grid on; ylim([-260 260]);
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
exportgraphics(f, fullfile(dirO, 'P17_pd_vs_lqr_regimen.png'), 'Resolution', 200);
exportgraphics(f, fullfile(dirO, 'P17_pd_vs_lqr_regimen.pdf'), 'ContentType', 'vector'); close(f);
lg('\nNo lineal, arranques (6 s) y empujon chico (50 ms en t = 2 s, desde la vertical, 8 s)\n');
for j = 1:2
    for th0 = [11 16 21 25]
        N = nl(D, C(j,:), th0*deg, 0, 0, 6, dv0, Vb, struct());
        lg('   %-11s arranque %2d grados: %-9s x max %s mm, PWM max %s, saturado %s s, x(6 s) %s mm\n', C{j,3}, th0, N.res, c2(1e3*max(abs(N.x))), c2(max(abs(N.pw))), c2(N.sat), c2(1e3*N.x(end)));
    end
    for imp = [5 10 20]
        N = nl(D, C(j,:), 0, 0, imp*1e-3, 8, dv0, Vb, struct());
        lg('   %-11s empujon %2d mN s: %-9s theta max %s grados, x max %s mm, x(8 s) %s mm\n', C{j,3}, imp, N.res, c2(max(abs(N.th))), c2(1e3*max(abs(N.x))), c2(1e3*N.x(end)));
    end
end
lg('\nNo lineal, robustez E5 (5 grados quieto, 10 s; metricas en t = 5-10 s; el firmware cree V_bat 8,2 V)\n');
cas = {'J_p -20 %', struct('J_p', 0.8*J_p); 'J_p +20 %', struct('J_p', 1.2*J_p); 'V_bat 6,5 V', struct('vb', 6.5); 'V_bat 8,4 V', struct('vb', 8.4); ...
       'sesgo giro -3,2 dps', struct('gb', -3.2)};
for j = 1:2
    for i = 1:size(cas, 1)
        e = cas{i,2};  dv = dv0;  ex = struct();
        if isfield(e, 'vb'), dv.V_bat = e.vb; end
        if isfield(e, 'J_p'), ex.J_p = e.J_p; end
        if isfield(e, 'gb'), im = imu; im.b_res = e.gb; ex.imu = im; end
        N = nl(D, C(j,:), 5*deg, 0, 0, 10, dv, Vb, ex);
        k = N.t >= 5;
        lg('   %-11s %-20s %-9s theta sd %s grados, x(10 s) %s mm, velocidad media 5-10 s %s mm/s\n', C{j,3}, cas{i,1}, N.res, c2(std(N.th(k))), c2(1e3*N.x(end)), c2(1e3*(N.x(end) - N.x(find(k,1)))/5));
    end
end
fclose(fid);
end

function L = lineal(D, tipo, K, th0, Vb)
s0 = [D.r_w*th0; 0; th0; 0];  n = round(8/D.Ts);
if strcmp(tipo, 'cas')
    Ce = [-K - D.Calpha/D.Ts, 1/D.Ts, 0];  Kv = D.Kp*Ce + [0 0 0 0 0 1];
    A = [D.Ad + D.Bd*Kv(1:4), D.Bd*Kv(5), D.Bd*Kv(6); D.Calpha, 0, 0; D.Ki*D.Ts*Ce];  A(6,6) = A(6,6) + 1;
    X = [s0; D.Calpha*s0; 0];
else
    Ts = D.Ts; Ca = D.Calpha;
    Ce = [-Ca/Ts, 1/Ts, 0];  Kv0 = D.Kp*Ce + [0 0 0 0 0 1];
    A0 = [D.Ad + D.Bd*Kv0(1:4), D.Bd*Kv0(5), D.Bd*Kv0(6); Ca, 0, 0; D.Ki*Ts*Ce];  A0(6,6) = A0(6,6) + 1;
    Br = [D.Bd*D.Kp; 0; D.Ki*Ts];  A1 = [A0, Br; zeros(1,6), 1];  B = [Br*Ts; Ts];
    KK = [K 0 0 0];  A = A1 - B*KK;  Kv = [Kv0, D.Kp] - D.Kp*Ts*KK;
    X = [s0; Ca*s0; 0; 0];
end
Xs = zeros(numel(X), n);  Xs(:,1) = X;
for i = 1:n-1, Xs(:,i+1) = A*Xs(:,i); end
L.pw = max(abs(255*(Kv*Xs)/Vb));  L.xmax = max(abs(Xs(1,:)));  L.x8 = Xs(1,end);  L.xd8 = Xs(2,end);
end

function N = nl(D, Cj, th0, thd0, imp, tf, dv, Vb, ex)
c = struct('th0', th0, 'thd0', thd0, 't_fin', tf, 'drv', dv, 'K', Cj{2}, 'ctrl_cambios', struct('V_bat', Vb, 'ang_max', 30*pi/180));
if imp ~= 0, c.ent_emp = [0 0; 2 imp/0.05; 2.05 0]; end
for f = fieldnames(ex)', c.(f{1}) = ex.(f{1}); end
o = simular_D9(D, Cj{1}, 'obs', c);
t = o.theta.t;  th = o.theta.y*180/pi;  x = o.par.r_w*(interp1(o.alpha.t, o.alpha.y, t, 'previous', 'extrap') + o.theta.y);
kf = find(o.ctrl.y(:,7) > 0, 1);  N.cae = ~isempty(kf);
tp = o.pwm.t;  pw = o.pwm.y(:,1);
if N.cae
    tc = o.ctrl.t(kf);  r = t <= tc;  t = t(r); th = th(r); x = x(r);  rp = tp <= tc;  tp = tp(rp); pw = pw(rp);
    N.res = sprintf('CAE %ss', strrep(sprintf('%.2f', tc), '.', ','));
else
    N.res = 'balancea';
end
N.t = t; N.th = th; N.x = x;
N.pw = interp1(tp, pw, t, 'previous', 'extrap');
N.sat = sum(diff(tp).*(abs(pw(1:end-1)) >= 255));
end

function L = lazo_cas(D, Ko)
A = [D.Ad, zeros(4,2); D.Calpha, 0, 0; zeros(1,6)];
Ce = [-Ko - D.Calpha/D.Ts, 1/D.Ts, 0];
A(6,:) = A(6,:) + D.Ki*D.Ts*Ce; A(6,6) = A(6,6) + 1;
L = ss(A, [D.Bd; 0; 0], -(D.Kp*Ce + [0 0 0 0 0 1]), 0, D.Ts);
end

function m = margen(L)
a = allmargin(L);
g = a.GainMargin;  gb = max([0, g(g < 1)]);  ga = min([Inf, g(g > 1)]);
pm = min([Inf, a.PhaseMargin(:)']);  dm = min([Inf, a.DelayMargin(:)'])*L.Ts;
m = [gb, ga, pm, dm];
end

function s = c2(v)
if ~isfinite(v), s = sprintf('%g', v); return; end
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

function fprintf_dos(fid, varargin)
fprintf(varargin{:});  fprintf(fid, varargin{:});
end

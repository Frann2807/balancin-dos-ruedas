function D = disenar_D9(cfg, cambios)
% DISENAR_D9  Control del balancin sobre el modelo lineal de variables.m
% (seccion 4: motor reducido, transmision rigida, sin friccion), discreto al
% Ts del lazo del firmware (5 ms). Tres controladores (anexo):
%
%  1) LQR directo de estado completo: v = -K s,  s = [x; x_d; theta; theta_d],
%     v = tension media de los motores [V] (en el sentido de alpha).
%     Diseno discreto (dlqr sobre el modelo ZOH). Pesos de Bryson:
%     Q = diag(1/s_max^2), R = 1/v_max^2 (seccion 8 de variables.m).
%  2) PD de angulo + PD de posicion (clasico, cascada de dos lazos, la
%     derivada sobre la medicion: giro y velocidad):
%        v = -Kth (theta - theta_r) - Kw theta_d,  theta_r = -(Kx x + Kv x_d)
%     Cada lazo se disena en frecuencia sobre la planta lineal discreta:
%     cruce wc y margen de fase pedidos -> dos ganancias por lazo (sistema
%     lineal 2x2: L(e^{j wc Ts}) = 1 /_(-180 + MF)). Es una realimentacion de
%     estado con 4 ganancias, igual que el LQR: K_pd = [Kth Kx, Kth Kv, Kth, Kw].
%  3) Cascada sobre el PI de velocidad de D6/M8: el lazo del balancin da la
%     referencia de velocidad de rueda r = -Ko s [rad/s] al PI (Kp, Ki de
%     variables.m), que mide la velocidad por diferencia de cuentas. Ko se
%     elige con el mismo criterio LQR (Q, R sobre la tension), pero sobre el
%     modelo con el lazo interno CERRADO (PI discreto + estimador de
%     diferencia, que llega medio periodo tarde): minimiza J = traza(P X0)
%     con P de Lyapunov del lazo cerrado aumentado (fminsearch, 4 ganancias).
%     Punto de partida: el LQR con el lazo interno ideal (alpha_d = r).
%
% Ademas: observadores de D8 (con y sin acelerometro) y margenes con el lazo
% abierto en la entrada de la planta (tension), y respuesta lineal a 5 grados
% y a un empujon (impulso de fuerza en el CM).
%
% cambios: struct opcional que pisa cualquier campo de D9 (seccion 8 de
% variables.m: s_max, v_max, pd, ...) o variables del modelo (J_p, ...).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'scripts', 'sensores'));
config_N = cfg; variables_silencio = true; %#ok<NASGU>
run(fullfile(raiz, 'variables.m'));
if nargin < 2, cambios = struct(); end
op = D9;
for f = fieldnames(cambios)'
    if isfield(op, f{1}), op.(f{1}) = cambios.(f{1}); end
end
% cambios de la planta (robustez): se recalcula el modelo lineal
if isfield(cambios, 'J_p') || isfield(cambios, 'l_p') || isfield(cambios, 'V_bat_drv')
    if isfield(cambios, 'J_p'), J_p = cambios.J_p; end
    if isfield(cambios, 'l_p'), l_p = cambios.l_p; end
    m_d  = J_p + M_p*l_p^2 + J_alpha; m_b = M_p*l_p;
    M0 = [m_a, m_b - m_c; m_b - m_c, m_d];
    G  = [0, -B_e/r_w^2, 0, B_e/r_w; 0, B_e/r_w, M_p*g*l_p, -B_e];
    H  = M0\G;  A_c = [0 1 0 0; H(1,:); 0 0 0 1; H(2,:)];
    bu = M0\(Ge*K_tau); bd = M0\[1; l_p];
    B_c = [0; bu(1); 0; bu(2)]; Bd_c = [0; bd(1); 0; bd(2)];
end
Ts = op.Ts;
sd = c2d(ss(A_c, [B_c Bd_c], eye(4), 0), Ts, 'zoh');
Ad = sd.A; Bd = sd.B(:,1); Bw = sd.B(:,2);
D.cfg = cfg; D.N = N; D.Ts = Ts; D.op = op;
D.A_c = A_c; D.B_c = B_c; D.Bd_c = Bd_c; D.Ad = Ad; D.Bd = Bd;
D.polos_planta = eig(A_c); D.p_inest = max(real(eig(A_c)));
D.V_bat = drv.V_bat; D.r_w = r_w; D.K_tau = K_tau;
Calpha = [1/r_w 0 -1 0];
D.Calpha = Calpha;

%% 1) LQR directo
Q = diag(1./op.s_max.^2);  R = 1/op.v_max^2;
[K, ~, ev] = dlqr(Ad, Bd, Q, R);
D.Q = Q; D.R = R; D.K_lqr = K; D.polos_lqr = log(ev)/Ts;
D.K_lqr_cont = lqr(A_c, B_c, Q, R);          % referencia: el mismo diseno en continuo

%% 2) PD de angulo + PD de posicion (frecuencia)
z = exp(1j*op.pd.wc_in*Ts);
Gs = (z*eye(4) - Ad)\Bd;                     % u -> estado en z = e^{j wc Ts}
% lazo interno (realimentacion negativa): L = Kth*G_th + Kw*G_thd
Ldes = exp(1j*(-pi + op.pd.mf_in*pi/180));
kk = [real(Gs(3)) real(Gs(4)); imag(Gs(3)) imag(Gs(4))] \ [real(Ldes); imag(Ldes)];
Kth = kk(1); Kw = kk(2);
Ain = Ad - Bd*[0 0 Kth Kw];                  % lazo interno cerrado, entrada theta_r
Bin = Bd*Kth;
z = exp(1j*op.pd.wc_out*Ts);
Hs = (z*eye(4) - Ain)\Bin;                   % theta_r -> estado
Ldes = exp(1j*(-pi + op.pd.mf_out*pi/180));
kk = [real(Hs(1)) real(Hs(2)); imag(Hs(1)) imag(Hs(2))] \ [real(Ldes); imag(Ldes)];
Kx = kk(1); Kv = kk(2);
D.pd = struct('Kth', Kth, 'Kw', Kw, 'Kx', Kx, 'Kv', Kv, 'polos_in', log(eig(Ain))/Ts);
D.K_pd = [Kth*Kx, Kth*Kv, Kth, Kw];
D.polos_pd = log(eig(Ad - Bd*D.K_pd))/Ts;
D.pd.m_in = margenes(ss(Ad, Bd, [0 0 Kth Kw], 0, Ts));
D.pd.m_out = margenes(ss(Ain, Bin, [Kx Kv 0 0], 0, Ts));

%% 3) Cascada sobre el PI (lazo interno cerrado)
Kp = pi_vel.Kp; Ki = pi_vel.Ki;
D.Kp = Kp; D.Ki = Ki;
% partida: lazo interno ideal (alpha_d = r): planta con un PI continuo
% muy rapido (tau 1 ms) que impone la velocidad de rueda; diseno LQR con la
% misma Q y R sobre la referencia equivalente
Kbig = 1/(1e-3*abs(B_c(2)/r_w - B_c(4)));
Aid = A_c - B_c*Kbig*[0 1/r_w 0 -1]; Bid = B_c*Kbig;
sid = c2d(ss(Aid, Bid, eye(4), 0), Ts, 'zoh');
Rr = 1/op.r_max^2;
Ko0 = dlqr(sid.A, sid.B, Q, Rr);
[Acas0, Kv0] = cascada_cl(Ad, Bd, Calpha, Ts, Kp, Ki, Ko0);
X0 = diag(op.x0_cost.^2);
T0 = [eye(4); Calpha; zeros(1,4)];           % arranca quieto: alpha_{k-1} = alpha_k, I = 0
D.cas.Ko_ideal = Ko0;
D.cas.estable_ideal = max(abs(eig(Acas0))) < 1;
D.cas.J_ideal = costo(Acas0, Kv0, Q, R, T0*X0*T0');
fobj = @(k) costo_seguro(Ad, Bd, Calpha, Ts, Kp, Ki, k, Q, R, T0*X0*T0');
opt = optimset('MaxFunEvals', 8000, 'MaxIter', 8000, 'TolX', 1e-6, 'TolFun', 1e-9, 'Display', 'off');
Ko = fminsearch(fobj, Ko0, opt);
Ko = fminsearch(fobj, Ko, opt);              % reinicio (fminsearch se estanca)
[Acas, Kvc] = cascada_cl(Ad, Bd, Calpha, Ts, Kp, Ki, Ko);
D.cas.Ko = Ko; D.cas.J = costo(Acas, Kvc, Q, R, T0*X0*T0');
D.cas.polos = log(eig(Acas))/Ts;
D.cas.Acl = Acas; D.cas.Kv = Kvc;
% el directo con el mismo costo (para comparar)
Al = Ad - Bd*K;
D.J_lqr = trace(dlyap(Al', Q + K'*R*K)*X0);
D.J_pd  = trace(dlyap((Ad - Bd*D.K_pd)', Q + D.K_pd'*R*D.K_pd)*X0);

%% Observadores (D8) y margenes en la entrada de la planta
O1 = disenar_D8_observador(cfg, Ts, struct('usar_acel', 1));
O0 = disenar_D8_observador(cfg, Ts, struct('usar_acel', 0));
D.obs1 = O1; D.obs0 = O0;
D.m_lqr = margenes(ss(Ad, Bd, K, 0, Ts));
D.m_pd  = margenes(ss(Ad, Bd, D.K_pd, 0, Ts));
D.m_cas = margenes(lazo_cascada(Ad, Bd, Calpha, Ts, Kp, Ki, Ko));
D.m_cas_ideal = margenes(lazo_cascada(Ad, Bd, Calpha, Ts, Kp, Ki, Ko0));
D.m_lqr_obs0 = margenes(lazo_observador(Ad, Bd, O0, K, 'directo', D));
D.m_lqr_obs1 = margenes(lazo_observador(Ad, Bd, O1, K, 'directo', D));
D.m_pd_obs0  = margenes(lazo_observador(Ad, Bd, O0, D.K_pd, 'directo', D));
D.m_cas_obs0 = margenes(lazo_observador(Ad, Bd, O0, Ko, 'cascada', D));
% con el estimador del firmware hoy (Kalman de 2 estados con el acel, rk del
% robot = 0,2, compensacion xdd_est/g, x = r_w alpha), linealizado
fw = struct('h', imu.h, 'g', g, 'comp', kal.comp, 'Ts', Ts, 'r_w', r_w, 'Ca', Calpha, ...
    'A24', A_c(2,:) + imu.h*A_c(4,:), 'B24', B_c(2) + imu.h*B_c(4), 'x_fw', 1, 'Kp', Kp, 'Ki', Ki);
for rk = [kal.rk 5]
    [~, fw.K0, fw.K1] = kalman_regimen(Ts, kal.qang, kal.qbias, rk);
    sfx = sprintf('_fw%g', rk); sfx = strrep(sfx, '.', '');
    D.(['m_lqr' sfx]) = margenes(lazo_firmware(Ad, Bd, K, 'directo', fw));
    D.(['m_pd' sfx])  = margenes(lazo_firmware(Ad, Bd, D.K_pd, 'directo', fw));
    D.(['m_cas' sfx]) = margenes(lazo_firmware(Ad, Bd, Ko, 'cascada', fw));
end

%% Respuesta lineal (estado medido, sin saturacion)
n = round(op.t_lin/Ts);
s0 = [r_w*op.th0; 0; op.th0; 0];
D.lin.th0 = respuesta_directo(Ad, Bd, K, s0, n, Ts);
D.lin.th0_pd = respuesta_directo(Ad, Bd, D.K_pd, s0, n, Ts);
D.lin.th0_cas = respuesta_cascada(Acas, Kvc, Calpha, s0, n, Ts);
% impulso de 1 N s en el CM: salto de velocidades Bd_c (M0 \ [1; l_p])
r1 = respuesta_directo(Ad, Bd, K, Bd_c, n, Ts);
D.lin.vpico_por_Ns = max(abs(r1.v));
D.lin.P_sat_lqr = D.V_bat/D.lin.vpico_por_Ns;    % impulso que satura el PWM (lineal)
r1 = respuesta_directo(Ad, Bd, D.K_pd, Bd_c, n, Ts);
D.lin.P_sat_pd = D.V_bat/max(abs(r1.v));
r1 = respuesta_cascada(Acas, Kvc, Calpha, Bd_c, n, Ts);
D.lin.P_sat_cas = D.V_bat/max(abs(r1.v));
D.lin.thd_por_Ns = Bd_c(4);                  % theta_d inicial por N s
D.lin.th_sat = D.V_bat/abs(K(3) + K(1)*r_w); % angulo inicial que satura (directo, quieto)
% ruido de cuantizacion del encoder en la tension (directo con la diferencia de cuentas)
D.q_xd = r_w*O0.q_alpha/Ts;                  % [m/s] una cuenta por ciclo en x_d
D.ruido_v_lqr = abs(K(2))*D.q_xd;            % [V] salto de tension por una cuenta
D.ruido_v_pd  = abs(D.K_pd(2))*D.q_xd;
D.ruido_v_cas = Kp*O0.q_alpha/Ts;            % PI: Kp por una cuenta de rueda
D.firmware = gan_firmware(K, D, N, r_w);
end

%% ===================== auxiliares =====================
function [Acl, Kv] = cascada_cl(Ad, Bd, Ca, Ts, Kp, Ki, Ko)
% estado xi = [s; a; I], a = alpha_{k-1}, I = integral del PI [V]
% e = r - (alpha - a)/Ts,  r = -Ko s,  v = Kp e + I
Ce = [-Ko - Ca/Ts, 1/Ts, 0];               % e = Ce xi
Kv = Kp*Ce + [0 0 0 0 0 1];                % v = Kv xi
Acl = [Ad + Bd*Kv(1:4), Bd*Kv(5), Bd*Kv(6);
       Ca, 0, 0;
       Ki*Ts*Ce];
Acl(6,6) = Acl(6,6) + 1;
end

function J = costo(Acl, Kv, Q, R, X0)
n = size(Acl, 1);
Qx = zeros(n); Qx(1:4,1:4) = Q;
P = dlyap(Acl', Qx + Kv'*R*Kv);
J = trace(P*X0);
end

function J = costo_seguro(Ad, Bd, Ca, Ts, Kp, Ki, Ko, Q, R, X0)
[Acl, Kv] = cascada_cl(Ad, Bd, Ca, Ts, Kp, Ki, Ko);
if max(abs(eig(Acl))) >= 0.9995, J = 1e12; return; end
J = costo(Acl, Kv, Q, R, X0);
end

function L = lazo_cascada(Ad, Bd, Ca, Ts, Kp, Ki, Ko)
% lazo abierto en la entrada de la planta: w (tension aplicada) -> v del PI;
% L = -TF(w -> v) (convencion de realimentacion negativa)
A = [Ad, zeros(4,2); Ca, 0, 0; zeros(1,6)];
Ce = [-Ko - Ca/Ts, 1/Ts, 0];
A(6,:) = A(6,:) + Ki*Ts*Ce; A(6,6) = A(6,6) + 1;
B = [Bd; 0; 0];
C = Kp*Ce + [0 0 0 0 0 1];
L = ss(A, B, -C, 0, Ts);
end

function L = lazo_observador(Ad, Bd, O, K, tipo, D)
% lazo abierto en la entrada de la planta con el observador de D8 en forma de
% estimacion actual (sin acelerometro, o con el acel usando u_{k-1}).
% Planta: s+ = Ad s + Bd w; up+ = w (tension aplicada en el ciclo anterior)
% Medicion: y = C [s; b] + D up (b = 0)
% Controlador: xa = xp + M (y - C xp - D ucp); u = -K xa(1:4); xp+ = Ad5 xa + Bd5 u; ucp+ = u
% Cascada: u = v del PI con r = -Ko xa(1:4) y alpha medido.
C = O.C; Dm = O.D; M = O.M; A5 = O.Ad; B5 = O.Bd;
ny = size(C, 1);
Cs = C(:, 1:4);
% estados: s(4), up(1), xp(5), ucp(1), [a, I] si cascada
if strcmp(tipo, 'directo')
    % xa = (I - M C) xp + M Cs s + M Dm (up - ucp)
    Fa_s = M*Cs; Fa_xp = eye(5) - M*C; Fa_up = M*Dm; Fa_ucp = -M*Dm;
    Ku = -[K 0];                              % u = Ku xa
    U = Ku*[Fa_s, Fa_up, Fa_xp, Fa_ucp];     % u en funcion de [s up xp ucp]
    nx = 4 + 1 + 5 + 1;
    A = zeros(nx);
    A(1:4, 1:4) = Ad;                         % s+ = Ad s + Bd w
    A(6:10, :) = A5*[Fa_s, Fa_up, Fa_xp, Fa_ucp] + B5*U;
    A(11, :) = U;
    B = zeros(nx, 1); B(1:4) = Bd; B(5) = 1;
    L = ss(A, B, -U, 0, D.Ts);
else
    Kp = D.Kp; Ki = D.Ki; Ts = D.Ts; Ca = D.Calpha;
    Fa_s = M*Cs; Fa_xp = eye(5) - M*C; Fa_up = M*Dm; Fa_ucp = -M*Dm;
    nx = 4 + 1 + 5 + 1 + 2;                   % + a, I
    Xa = [Fa_s, Fa_up, Fa_xp, Fa_ucp, zeros(5,2)];
    % e = -Ko xa(1:4) - (Ca s - a)/Ts  (alpha medido; la cuantizacion es ruido)
    Ce = -[K 0]*Xa; Ce(1:4) = Ce(1:4) - Ca/Ts; Ce(12) = Ce(12) + 1/Ts;
    U = Kp*Ce; U(13) = U(13) + 1;
    A = zeros(nx);
    A(1:4, 1:4) = Ad;
    A(6:10, :) = A5*Xa + B5*U;
    A(11, :) = U;
    A(12, 1:4) = Ca;
    A(13, :) = Ki*Ts*Ce; A(13, 13) = A(13, 13) + 1;
    B = zeros(nx, 1); B(1:4) = Bd; B(5) = 1;
    L = ss(A, B, -U, 0, Ts);
end
end

function L = lazo_firmware(Ad, Bd, K, tipo, f)
% Lazo abierto en la entrada de la planta con el estimador del firmware de
% hoy, linealizado (sin cuantizacion ni ruido; el DLPF de la IMU se desprecia).
% Por ciclo k (estimador_firmware.m):
%   theta_acc = theta - (x_dd + h theta_dd)/g, con x_dd y theta_dd de la tension
%               del ciclo anterior (la IMU se lee antes de calcular u_k)
%   tilt  = theta_acc + comp*xddEst_{k-1}/g
%   Kalman: ang- = ang + Ts (giro - b); y = tilt - ang-; ang = ang- + K0 y; b = b + K1 y
%   velX = r_w (alpha_k - alpha_{k-1})/Ts; xdd = (velX - velX_{k-1})/Ts;
%   xddEst = xddEst + 0,3 (xdd - xddEst); posX = posX + velX Ts
%   s_hat = [posX; velX; ang; giro - b]  (x_fw = 1: x = r_w alpha, como el firmware)
% Estado z = [s(4); u_{k-1}; ang; b; alpha_{k-1}; alpha_{k-2}; xddEst; posX; I]
nz = 12; E = eye(nz); Ts = f.Ts;
Ca = [f.Ca, zeros(1, 8)];
gy = E(4,:);
thacc = E(3,:) - ([f.A24, zeros(1, 8)] + f.B24*E(5,:))/f.g;
tilt = thacc + f.comp*E(10,:)/f.g;
angm = E(6,:) + Ts*(gy - E(7,:));
y = tilt - angm;
ang = angm + f.K0*y;  b = E(7,:) + f.K1*y;
velX = f.r_w*(Ca - E(8,:))/Ts;  velXp = f.r_w*(E(8,:) - E(9,:))/Ts;
xe = E(10,:) + 0.3*((velX - velXp)/Ts - E(10,:));
px = E(11,:) + Ts*velX;
if f.x_fw, sh = [px; velX; ang; gy - b];
else, sh = [f.r_w*(Ca + ang); velX + f.r_w*(gy - b); ang; gy - b];
end
if strcmp(tipo, 'directo')
    U = -K*sh;  In = zeros(1, nz);
else
    e = -K*sh - (Ca - E(8,:))/Ts;
    U = f.Kp*e + E(12,:);  In = E(12,:) + f.Ki*Ts*e;
end
A = zeros(nz);
A(1:4, 1:4) = Ad;
A(6,:) = ang; A(7,:) = b; A(8,:) = Ca; A(9,:) = E(8,:); A(10,:) = xe; A(11,:) = px; A(12,:) = In;
B = zeros(nz, 1); B(1:4) = Bd; B(5) = 1;
L = ss(A, B, -U, 0, Ts);
end

function m = margenes(L)
% Margenes de un lazo L (realimentacion negativa) con la planta inestable:
% margen de ganancia hacia abajo y hacia arriba (factores por los que se
% puede multiplicar la ganancia sin perder estabilidad), de fase y de retardo.
Ts = L.Ts;
g = logspace(-2, 2, 801);
est = false(size(g));
[A, B, C, Dd] = ssdata(L);
for k = 1:numel(g)
    Acl = A - B*g(k)*C/(1 + g(k)*Dd);
    est(k) = max(abs(eig(Acl))) < 1 + 1e-9;   % (un polo en z = 1 exacto es la posicion x
                                              % cuando no se mide: no se ve ni se controla)
end
i1 = find(abs(g - 1) == min(abs(g - 1)), 1);
m.estable = est(i1);
if ~est(i1)
    m.gm_bajo = NaN; m.gm_alto = NaN;
else
    j = i1; while j > 1 && est(j-1), j = j - 1; end
    k = i1; while k < numel(g) && est(k+1), k = k + 1; end
    m.gm_bajo = g(j); m.gm_alto = g(k);
    if j == 1, m.gm_bajo = 0; end
    if k == numel(g), m.gm_alto = Inf; end
end
am = allmargin(L);
pm = am.PhaseMargin; wc = am.PMFrequency;
if isempty(pm), m.mf = NaN; m.wc = NaN;
else, [~, i] = min(abs(pm)); m.mf = pm(i); m.wc = wc(i);
end
dm = am.DelayMargin;
if isempty(dm), m.dm = NaN; else, m.dm = min(dm)*Ts; end   % discreto: en periodos -> s
m.gm_bajo_dB = 20*log10(m.gm_bajo); m.gm_alto_dB = 20*log10(m.gm_alto);
end

function r = respuesta_directo(Ad, Bd, K, s0, n, Ts)
s = zeros(4, n); v = zeros(1, n); s(:,1) = s0;
for k = 1:n-1
    v(k) = -K*s(:,k); s(:,k+1) = Ad*s(:,k) + Bd*v(k);
end
v(n) = -K*s(:,n);
r = metricas_lin(s, v, Ts);
end

function r = respuesta_cascada(Acl, Kv, Ca, s0, n, Ts)
xi = zeros(6, n); xi(:,1) = [s0; Ca*s0; 0];
for k = 1:n-1, xi(:,k+1) = Acl*xi(:,k); end
r = metricas_lin(xi(1:4,:), Kv*xi, Ts);
end

function r = metricas_lin(s, v, Ts)
t = (0:size(s,2)-1)*Ts;
th = s(3,:)*180/pi;
r.t = t; r.s = s; r.v = v;
r.v_pico = max(abs(v));
r.x_pico = max(abs(s(1,:)));
i = find(abs(th) > 1, 1, 'last');            % establecimiento: |theta| < 1 grado
if isempty(i), r.ts_th1 = 0; else, r.ts_th1 = t(min(i+1, end)); end
ax = abs(s(1,:)); ib = find(ax > 0.05*max(ax) + 1e-4, 1, 'last');
if isempty(ib), r.ts_x = 0; else, r.ts_x = t(min(ib+1, end)); end
r.th_sobrepaso = -min(sign(th(1))*th)*(th(1) ~= 0);
end

function f = gan_firmware(K, D, N, r_w)
% Ganancias en la forma del firmware (modo 0: uF = -(k1 x + k2 x_d + k3 th + k4 th_d)
% en N, y v = (uF/2) R_TOTAL R_WHEEL/(N K_T) por motor). Con las constantes del
% firmware (R_TOTAL = 11,65, K_T = 0,00288; R_WHEEL de config):
R_TOTAL = 11.65; K_T = 0.00288;
f.V_por_N = R_TOTAL*r_w/(2*N*K_T);           % [V] por N de uF
f.k = K/f.V_por_N;                           % [N por unidad de estado]
end

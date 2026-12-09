function R = disenar_pd_acel(wc, mf, verbose)
% DISENAR_PD_ACEL  PD puro de angulo sobre el lazo de velocidad de rueda (N = 20):
%   a_k = -(Kth th_k + Kw thd_k)          [rad/s^2 de rueda, sentido alpha]
%   r_k = r_{k-1} + Ts a_k                [rad/s de rueda] (consigna al PI de D6 de cada motor)
% Sin termino de posicion: x deriva (parte del resultado). Diseno en frecuencia:
% L(e^{j wc Ts}) = 1 /_(-180 + mf), L = [Kth Kw] G_a(th, thd), sobre la planta de
% D9 con el PI cerrado y el integrador de r. Estado xi = [x xd th thd alpha_{k-1} I r].
% Devuelve ganancias, polos, margenes del lazo de angulo (en la entrada a) y en la
% entrada de la planta (tension), y la respuesta lineal a 5 grados.
if nargin < 3, verbose = true; end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts', 'control'));
persistent D
if isempty(D), D = disenar_D9(20); end
[A, B, Kv7] = planta_acel(D);
G = (exp(1j*wc*D.Ts)*eye(7) - A)\B;
Ld = exp(1j*(-pi + mf*pi/180));
k = [real(G(3)) real(G(4)); imag(G(3)) imag(G(4))] \ [real(Ld); imag(Ld)];
K = [0 0 k(1) k(2) 0 0 0];
Acl = A - B*K;
ev = eig(Acl);  neutros = abs(ev - 1) < 1e-6;
R = struct('wc', wc, 'mf', mf, 'Kth', k(1), 'Kw', k(2), 'D', D);
R.rho = max(abs(ev(~neutros)));  R.n_neutros = sum(neutros);
R.polos = log(ev(~neutros))/D.Ts;
R.m_ang = margen(ss(A, B, K, 0, D.Ts));                 % lazo abierto en a (consigna de aceleracion)
R.m_v = margen(lazo_v(D, K));                           % lazo abierto en la tension de la planta
% respuesta lineal a 5 grados quieto (estado medido)
th0 = 5*pi/180;  s0 = [D.r_w*th0; 0; th0; 0];  X = [s0; D.Calpha*s0; 0; 0];
n = round(8/D.Ts);  Xs = zeros(7, n);  Xs(:,1) = X;
for i = 1:n-1, Xs(:,i+1) = Acl*Xs(:,i); end
v = (Kv7 - D.Kp*D.Ts*K)*Xs;  t = (0:n-1)*D.Ts;   % v_k incluye Kp Ts a_k del mismo ciclo
R.lin = struct('t', t, 'X', Xs, 'v', v, 'v_pico', max(abs(v)), 'r_pico', max(abs(Xs(7,:))), ...
    'x_fin', Xs(1,end), 'xd_fin', Xs(2,end), 'ts_th', t(min(find(abs(Xs(3,:)) > 0.5*pi/180, 1, 'last') + 1, n)));
if verbose
    fprintf('PD acel wc %g MF %g: Kth %.4g, Kw %.4g | rho %.4f (%d autovalores en 1) | lazo de angulo: gan %.2f-%.2f, fase %.0f, retardo %.1f ms | en la tension: gan %.2f-%.2f, fase %.0f, retardo %.1f ms | 5 grados: v pico %.2f V, r pico %.0f rad/s, theta < 0,5 grados en %.2f s, x a 8 s %.0f mm, xd final %.0f mm/s\n', ...
        wc, mf, k(1), k(2), R.rho, R.n_neutros, R.m_ang, R.m_ang(3), 1e3*R.m_ang(4), R.m_v(1), R.m_v(2), R.m_v(3), 1e3*R.m_v(4), ...
        R.lin.v_pico, R.lin.r_pico, R.lin.ts_th, 1e3*R.lin.x_fin, 1e3*R.lin.xd_fin);
end
end

function [A, B, Kv7] = planta_acel(D)
Ts = D.Ts; Ca = D.Calpha;
Ce = [-Ca/Ts, 1/Ts, 0];  Kv0 = D.Kp*Ce + [0 0 0 0 0 1];
A0 = [D.Ad + D.Bd*Kv0(1:4), D.Bd*Kv0(5), D.Bd*Kv0(6); Ca, 0, 0; D.Ki*Ts*Ce];  A0(6,6) = A0(6,6) + 1;
Br = [D.Bd*D.Kp; 0; D.Ki*Ts];
% orden del PI en el firmware: v_k = Kp (r_k - w_k) + I_k con r_k ya actualizado:
% r_k = r_{k-1} + Ts a_k entra en el mismo ciclo -> A = [A0 + Br e7'] y B = Br Ts sobre r
A = [A0, Br; zeros(1,6), 1];
B = [Br*D.Ts; D.Ts];
Kv7 = [Kv0, D.Kp];
end

function L = lazo_v(D, K)
% lazo abierto cortado en la tension aplicada w (convencion de realimentacion negativa).
% z = [s; alpha_{k-1}; I; r]:  a = -K z;  r+ = r + Ts a;  e = r+ - (alpha - alpha_{k-1})/Ts;
% v = Kp e + I;  I+ = I + Ki Ts e;  s+ = Ad s + Bd w;  alpha_{k-1}+ = Ca s
Ts = D.Ts; Ca = D.Calpha;
erow = [-Ca/Ts, 1/Ts, 0, 1] - Ts*K;
A = zeros(7);
A(1:4,1:4) = D.Ad;  A(5,1:4) = Ca;
A(6,:) = D.Ki*Ts*erow;  A(6,6) = A(6,6) + 1;
A(7,:) = -Ts*K;  A(7,7) = A(7,7) + 1;
C = D.Kp*erow + [0 0 0 0 0 1 0];
L = ss(A, [D.Bd; 0; 0; 0], -C, 0, Ts);
end

function m = margen(L)
a = allmargin(L);
g = a.GainMargin;  gb = max([0, g(g < 1)]);  ga = min([Inf, g(g > 1)]);
pm = min([Inf, a.PhaseMargin(:)']);  dm = min([Inf, a.DelayMargin(:)'])*L.Ts;
m = [gb, ga, pm, dm];
end

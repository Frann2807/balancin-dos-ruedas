function R = disenar_pd_cascada(wc_in, mf_in, wc_out, mf_out, verbose)
% DISENAR_PD_CASCADA  PD de angulo + PD de posicion sobre el lazo de velocidad
% de rueda (PI de D6 de cada motor, tau_d = 10 ms), N = 20. Misma arquitectura
% que la cascada LQR (modo 2 del firmware): r = -Ko s [rad/s de rueda], s = [x xd th thd].
%
% Planta de diseno: Ad, Bd de D9 (tension -> estado, discreta, Ts = 5 ms) con el
% PI cerrado: estado xi = [s; alpha_{k-1}; I], entrada r:
%   e = r - (alpha_k - alpha_{k-1})/Ts,  v = Kp e + I,  I+ = I + Ki Ts e.
% 1) PD de angulo (frecuencia): r = -Kth (th - th_r) - Kw thd. Kth y Kw tales que
%    L_in(e^{j wc_in Ts}) = 1 /_(-180 + mf_in), L_in = [Kth Kw] G_r(th, thd).
% 2) PD de posicion sobre el lazo de angulo cerrado: th_r = -(Kx x + Kv xd), con
%    L_out(e^{j wc_out Ts}) = 1 /_(-180 + mf_out), L_out = [Kx Kv] H(x, xd).
% 3) Ko = [Kth Kx, Kth Kv, Kth, Kw] (la forma de la cascada del firmware).
% Uso: R = disenar_pd_cascada(25, 60, 2, 30)
if nargin < 5, verbose = true; end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts', 'control'));
persistent D
if isempty(D), D = disenar_D9(20); end
Ad = D.Ad; Bd = D.Bd; Ts = D.Ts; Ca = D.Calpha; Kp = D.Kp; Ki = D.Ki;
% planta con el PI cerrado, entrada r
[A0, ~] = cascada_cl_(Ad, Bd, Ca, Ts, Kp, Ki, zeros(1,4));
Br = [Bd*Kp; 0; Ki*Ts];
% 1) PD de angulo
G = (exp(1j*wc_in*Ts)*eye(6) - A0)\Br;
Ld = exp(1j*(-pi + mf_in*pi/180));
k = [real(G(3)) real(G(4)); imag(G(3)) imag(G(4))] \ [real(Ld); imag(Ld)];
Kth = k(1); Kw = k(2);
Ain = A0 - Br*[0 0 Kth Kw 0 0];  Bin = Br*Kth;          % entrada th_r
% 2) PD de posicion
H = (exp(1j*wc_out*Ts)*eye(6) - Ain)\Bin;
Ld = exp(1j*(-pi + mf_out*pi/180));
k = [real(H(1)) real(H(2)); imag(H(1)) imag(H(2))] \ [real(Ld); imag(Ld)];
Kx = k(1); Kv = k(2);
Ko = [Kth*Kx, Kth*Kv, Kth, Kw];
R = struct('Ko', Ko, 'Kth', Kth, 'Kw', Kw, 'Kx', Kx, 'Kv', Kv, 'wc_in', wc_in, 'mf_in', mf_in, 'wc_out', wc_out, 'mf_out', mf_out);
R.m_in = margen_lazo(ss(A0, Br, [0 0 Kth Kw 0 0], 0, Ts));
R.m_out = margen_lazo(ss(Ain, Bin, [Kx Kv 0 0 0 0], 0, Ts));
R.pd = evaluar(D, Ko);
R.lqr = evaluar(D, D.cas.Ko);           % cascada LQR (Ko de D9 recalculada con la planta actual)
R.D = D;
if verbose
    fprintf('PD cascada wc_in %g MF %g, wc_out %g MF %g: Ko = %s (Kth %.3g, Kw %.3g, Kx %.3g, Kv %.3g)\n', ...
        wc_in, mf_in, wc_out, mf_out, mat2str(Ko, 4), Kth, Kw, Kx, Kv);
    imp(R.pd, 'PD cascada'); imp(R.lqr, 'LQR cascada');
end
end

function E = evaluar(D, Ko)
[Acl, Kv] = cascada_cl_(D.Ad, D.Bd, D.Calpha, D.Ts, D.Kp, D.Ki, Ko);
E.estable = max(abs(eig(Acl))) < 1;
E.polos = log(eig(Acl))/D.Ts;
E.m = margen_lazo(lazo_cascada_(D.Ad, D.Bd, D.Calpha, D.Ts, D.Kp, D.Ki, Ko));
% respuesta lineal a 5 grados quieto (estado medido, sin saturar), 8 s
th0 = 5*pi/180;  s0 = [D.r_w*th0; 0; th0; 0];  xi = [s0; D.Calpha*s0; 0];
n = round(8/D.Ts);  X = zeros(6, n);  X(:,1) = xi;
for k = 1:n-1, X(:,k+1) = Acl*X(:,k); end
v = Kv*X;  t = (0:n-1)*D.Ts;
E.v_pico = max(abs(v));  E.x_pico = max(abs(X(1,:)));
E.th_sub = -min(X(3,:))*180/pi;                       % subpico de theta (pasa al otro lado)
ax = abs(X(1,:)); ib = find(ax > 0.05*E.x_pico, 1, 'last'); E.ts_x = t(min(ib+1, n));
it = find(abs(X(3,:)) > 0.5*pi/180, 1, 'last'); E.ts_th = t(min(it+1, n));
E.r_pico = max(abs(-Ko*X(1:4,:)));
end

function imp(E, nm)
fprintf('   %-12s estable %d | margenes: ganancia %.2f a %.2f, fase %.0f, retardo %.1f ms | 5 grados: v pico %.2f V, r pico %.0f rad/s, x pico %.1f mm, x al 5 %% %.2f s, theta < 0,5 grados %.2f s, subpico %.2f grados | polos lentos %s\n', ...
    nm, E.estable, E.m(1), E.m(2), E.m(3), 1e3*E.m(4), E.v_pico, E.r_pico, 1e3*E.x_pico, E.ts_x, E.ts_th, E.th_sub, mat2str(round(sort_lentos(E.polos), 2)));
end

function p = sort_lentos(p)
[~, i] = sort(abs(p)); p = p(i(1:min(3, end))).';
end

function m = margen_lazo(L)
% [ganancia admisible abajo, arriba, margen de fase (grados), margen de retardo (s)]
a = allmargin(L);
g = a.GainMargin;  gb = max([0, g(g < 1)]);  ga = min([Inf, g(g > 1)]);
pm = min([Inf, a.PhaseMargin(:)']);  dm = min([Inf, a.DelayMargin(:)'])*L.Ts;
if isempty(pm) || ~isfinite(pm), pm = NaN; end
m = [gb, ga, pm, dm];
end

function [Acl, Kv] = cascada_cl_(Ad, Bd, Ca, Ts, Kp, Ki, Ko)
Ce = [-Ko - Ca/Ts, 1/Ts, 0];
Kv = Kp*Ce + [0 0 0 0 0 1];
Acl = [Ad + Bd*Kv(1:4), Bd*Kv(5), Bd*Kv(6); Ca, 0, 0; Ki*Ts*Ce];
Acl(6,6) = Acl(6,6) + 1;
end

function L = lazo_cascada_(Ad, Bd, Ca, Ts, Kp, Ki, Ko)
A = [Ad, zeros(4,2); Ca, 0, 0; zeros(1,6)];
Ce = [-Ko - Ca/Ts, 1/Ts, 0];
A(6,:) = A(6,:) + Ki*Ts*Ce; A(6,6) = A(6,6) + 1;
L = ss(A, [Bd; 0; 0], -(Kp*Ce + [0 0 0 0 0 1]), 0, Ts);
end

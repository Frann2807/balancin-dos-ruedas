function O = disenar_D8_observador(cfg, Ts_obs, cambios)
% DISENAR_D8_OBSERVADOR  Observador de estado completo del balancin (D8).
% Respuesta de la consulta del 27/11: util si resuelve que la aceleracion
% lineal ensucia el acelerometro. Idea: el Kalman de 1 estado del firmware
% toma theta_acc = -atan2(a_z, a_x) como si fuera theta. Pero el acelerometro
% mide la fuerza especifica en el punto de montaje (h sobre el eje):
%   theta_acc ~ theta - (x_dd + h theta_dd)/g          (linealizado)
% y x_dd, theta_dd son filas del modelo: x_dd = A2 x + B2 u, theta_dd = A4 x + B4 u.
% Un observador basado en el modelo usa esa medicion como lo que es:
%   y_acc = C_acc x + D_acc u,  C_acc = e_theta - (A2 + h A4)/g, D_acc = -(B2 + h B4)/g
%
% Modelo: lineal de la seccion 4 de variables.m (motor reducido, transmision
% rigida, sin friccion de Coulomb), estado aumentado con el sesgo del giro:
%   z = [x; x_d; theta; theta_d; b],   b_d = w_b (camino aleatorio)
% Mediciones (cada Ts, como el firmware):
%   alpha_enc = x/r_w - theta      (encoder, rueda respecto del cuerpo; cuantizado)
%   giro      = theta_d + b
%   theta_acc = C_acc z + D_acc u
% Ruido de proceso: fuerza F_d en el CM (empujones), par tau_d entre rueda y
% cuerpo (lo que el modelo lineal no tiene: friccion de Coulomb y estatica de
% la cadena, que en las caidas traba el motor; juego) y deriva del sesgo.
% Valores elegidos (D8): sigF = 0,01 N, sigT = 0,01 N m. Con solo F_d
% (sigT = 0) el observador no puede explicar el motor trabado y falla en M7.
%
% Diseno continuo, implementacion discreta (RA4.C, consulta del 27/11):
%   - continuo: Kalman-Bucy de regimen (lqe) -> polos de A - L C;
%   - discreto: el mismo problema discretizado al Ts del firmware (Van Loan +
%     dlqe), en forma de estimacion actual (observador_paso.m).
% Entrada u: tension media de los motores [V] (en una caida sin control, 0).
%
% cambios: struct opcional con sigF [N], sigT [N m] (par entre rueda y cuerpo:
% friccion de la caja, motor trabado), sigb [rad/s/sqrt(s)], sig_a [rad],
% usar_acel (0 = solo encoder + giro).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
config_N = cfg; variables_silencio = true; %#ok<NASGU>
run(fullfile(raiz, 'variables.m'));
Ts = Ts_obs;   % (variables.m define su propio Ts)
op = struct('sigF', 0.01, 'sigT', 0.01, 'sigb', 1e-3, 'sig_a', imu.sig_a, 'usar_acel', 1);
if nargin > 2
    for f = fieldnames(cambios)', op.(f{1}) = cambios.(f{1}); end
end
h = imu.h;
A = blkdiag(A_c, 0);
B = [B_c; 0];
bT = B_c/K_tau;                               % direccion de un par entre rueda y cuerpo [N m]
G = [[Bd_c; 0], [bT; 0], [0; 0; 0; 0; 1]];
Cacc = [0 0 1 0 0] - ([A_c(2,:) 0] + h*[A_c(4,:) 0])/g;
Dacc = -(B_c(2) + h*B_c(4))/g;
C = [1/r_w 0 -1 0 0; 0 0 0 1 1; Cacc];
D = [0; 0; Dacc];
q_alpha = 2*pi/(enc.cuentas_rev*N);           % [rad] una cuenta del encoder, en la rueda
Rd = diag([q_alpha^2/12, imu.sig_g^2, op.sig_a^2]);   % varianza por muestra
if ~op.usar_acel
    C = C(1:2,:); D = D(1:2); Rd = Rd(1:2,1:2);
end
Qn = diag([op.sigF^2, op.sigT^2, op.sigb^2]);           % intensidades continuas
Rn = Rd*Ts;                                  % muestra de varianza Rd cada Ts -> intensidad Rd Ts
% continuo (referencia): Kalman-Bucy con medicion continua. Con el giro casi
% sin ruido pone un polo a ~-3e5 rad/s, muy por encima de pi/Ts: esa ganancia
% no se puede muestrear a 5 ms. Por eso la implementacion se calcula sobre el
% modelo discretizado (abajo) y no discretizando Lc.
[Lc, ~, polos_c] = lqe(A, G, C, Qn, Rn);
% discreto (implementacion): el mismo problema, discretizado al Ts del
% firmware. Ruido de proceso equivalente por Van Loan:
%   Q_d = integral_0^Ts e^(A s) G Qn G' e^(A' s) ds
% y ganancia de Kalman de regimen en forma de estimacion actual (dlqe: M).
sd = c2d(ss(A, B, C, D), Ts, 'zoh');
nx = size(A, 1);
F = expm([-A, G*Qn*G'; zeros(nx), A']*Ts);
Qd = F(nx+1:end, nx+1:end)'*F(1:nx, nx+1:end);
Qd = (Qd + Qd')/2;
[M, ~, ~, ~] = dlqe(sd.A, eye(nx), C, Qd, Rd);
Ld = sd.A*M;                                 % forma predictor: x(n+1|n) = Ad x + Bd u + Ld (y - C x - D u)
O.Ad = sd.A; O.Bd = sd.B; O.C = C; O.D = D; O.M = M; O.Ld = Ld;
O.Lc = Lc; O.polos_c = polos_c; O.Qd = Qd; O.polos_d = eig(sd.A - Ld*C);
O.A = A; O.B = B; O.G = G; O.Qn = Qn; O.Rn = Rn; O.Rd = Rd; O.Ts = Ts; O.op = op;
O.polos_planta = eig(A_c);
O.q_alpha = q_alpha; O.N = N; O.r_w = r_w; O.h = h;
end

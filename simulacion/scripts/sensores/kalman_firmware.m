function [k, angle] = kalman_firmware(k, newAngle, newRate, dt, qang, qbias, rk)
%#codegen
% KALMAN_FIRMWARE  Kalman_GetAngle de firmware/balancin/balancin.ino, linea
% por linea (2 estados: angulo y sesgo del giro). k: struct con angle, bias,
% P (2x2). Los indices de C (P[0][1]) pasan a MATLAB como P(1,2).
% El firmware calcula en float (32 bits); aca en double: la diferencia es de
% orden 1e-7 rad, muy por debajo del ruido.
rate = newRate - k.bias;
k.angle = k.angle + dt * rate;

k.P(1,1) = k.P(1,1) + dt * (dt * k.P(2,2) - k.P(1,2) - k.P(2,1) + qang);
k.P(1,2) = k.P(1,2) - dt * k.P(2,2);
k.P(2,1) = k.P(2,1) - dt * k.P(2,2);
k.P(2,2) = k.P(2,2) + qbias * dt;

S = k.P(1,1) + rk;
if S < 0.0001, S = 0.0001; end
K0 = k.P(1,1) / S;
K1 = k.P(2,1) / S;

y = newAngle - k.angle;
k.angle = k.angle + K0 * y;
k.bias = k.bias + K1 * y;

P00 = k.P(1,1);
P01 = k.P(1,2);
k.P(1,1) = k.P(1,1) - K0 * P00;
k.P(1,2) = k.P(1,2) - K0 * P01;
k.P(2,1) = k.P(2,1) - K1 * P00;
k.P(2,2) = k.P(2,2) - K1 * P01;

angle = k.angle;
end

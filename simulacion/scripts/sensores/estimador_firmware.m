function [e, out] = estimador_firmware(e, ax_g, az_g, gy_dps, pL, pR, p)
%#codegen
% ESTIMADOR_FIRMWARE  Un ciclo de TaskControl de balancin.ino (seccion
% "MPU + Kalman" y "Encoders -> velocidades" y "Aceleracion estimada de la
% base"), linea por linea, con el mismo orden: el angulo usa el xddEst del
% ciclo anterior y despues se actualiza con los encoders.
%   e: estado (k: Kalman, thetaP, angGiro, lastPL, lastPR, velXAnt, xddEst)
%   ax_g, az_g [g], gy_dps [dps]: lo que deja mpuLeer (ya sin el sesgo calibrado)
%   pL, pR: cuentas de los encoders
%   p: kal de variables.m + Ts, N, R_WHEEL, CUENTAS_REV
% out = [thetaP, thetaPDot, angAccelD, biasKalman, xddEst] (rad, rad/s, rad, rad/s, m/s2)
DEG2RAD = 0.017453292519943295;
dt = p.Ts;
if dt < 0.001, dt = 0.001; end

% --- MPU + Kalman ---
tiltAccel = -atan2(az_g, ax_g);
if p.comp, tiltAccel = tiltAccel + e.xddEst / 9.81; end
rate = p.invGiro * gy_dps * DEG2RAD;    % rad/s

e.angGiro = e.angGiro + rate * dt;
e.angGiro = e.angGiro * (1.0 - dt / 10.0);   % leak a cero con tau = 10 s
angAccelD = p.invAng * tiltAccel;

if p.filtro == 0          % Kalman
    [e.k, a] = kalman_firmware(e.k, tiltAccel, rate, dt, p.qang, p.qbias, p.rk);
    angK = a - p.offTilt;
    e.thetaP = p.invAng * angK;
    thetaPDot = rate - e.k.bias;
elseif p.filtro == 1      % solo giro + leak
    e.thetaP = e.angGiro;
    thetaPDot = rate;
else                      % complementario
    e.thetaP = p.alphaF * (e.thetaP + rate * dt) + (1.0 - p.alphaF) * p.invAng * tiltAccel;
    thetaPDot = rate;
end
e.thetaP = e.thetaP + p.trim * DEG2RAD;

% --- Encoders -> velocidades ---
velL = p.dir * (pL - e.lastPL) / dt / p.CUENTAS_REV * 2.0 * pi;   % rad/s motor
velR = p.dir * (pR - e.lastPR) / dt / p.CUENTAS_REV * 2.0 * pi;
e.lastPL = pL;
e.lastPR = pR;
omegaL = velL / p.N;      % rueda (respecto del cuerpo)
omegaR = velR / p.N;
velX = (omegaL + omegaR) / 2.0 * p.R_WHEEL;

% --- Aceleracion estimada de la base (compensacion del acel) ---
xdd = (velX - e.velXAnt) / dt;
e.velXAnt = velX;
e.xddEst = e.xddEst + 0.3 * (xdd - e.xddEst);

out = [e.thetaP; thetaPDot; angAccelD; e.k.bias; e.xddEst];
end

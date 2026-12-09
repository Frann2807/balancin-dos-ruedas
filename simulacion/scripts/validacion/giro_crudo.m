function [w_crudo, ang_acel] = giro_crudo(t, ang_deg, w, rk, qang, qbias)
% GIRO_CRUDO  Recupera la tasa del giroscopo (sin el sesgo del Kalman) de un
% registro en RAM de balancin.ino.
% El registro guarda thetaP (angulo del Kalman) y thetaPDot = giro - bias_k,
% con el bias que estima el Kalman en ese instante. Si el acelerometro da
% basura (colgado: atan2 cruza +-180 deg) el Kalman mueve el bias y la tasa
% registrada deriva. Con la recursion del firmware (Kalman_GetAngle):
%   ang_k  = ang_{k-1} + dt (giro_k - bias_{k-1}) + K0 y_k
%   bias_k = bias_{k-1} + K1 y_k
%   w_k    = giro_k - bias_k
% => d_ang = dt w_k + (dt K1 + K0) y_k  ->  y_k, y con eso cada salto del bias.
% K0 y K1: ganancias de regimen (P converge en segundos y el filtro corre
% siempre). Devuelve el giro crudo menos su valor medio en el primer reposo
% (sesgo constante del sensor) y el angulo del acelerometro reconstruido
% (sirve para verificar rk: tiene que quedar dentro de +-180 deg).
dt = median(diff(t));
P = eye(2);
for it = 1:200000
    P00 = P(1,1) + dt*(dt*P(2,2) - 2*P(1,2) + qang); P01 = P(1,2) - dt*P(2,2);
    P11 = P(2,2) + qbias*dt;
    S = P00 + rk; K0 = P00/S; K1 = P01/S;
    Pn = [P00 - K0*P00, P01 - K0*P01; P01 - K1*P00, P11 - K1*P01];
    if max(abs(Pn(:) - P(:))) < 1e-15, break; end
    P = Pn;
end
a = ang_deg(:)*pi/180; w = w(:);
y = (diff(a) - dt*w(2:end)) / (dt*K1 + K0);
bias = [0; cumsum(K1*y)];
w_crudo = w + bias;
reposo = t(:) < t(1) + 0.5;
w_crudo = w_crudo - mean(w_crudo(reposo));
ang_acel = [NaN; (a(2:end) - K0*y + y)*180/pi];
end

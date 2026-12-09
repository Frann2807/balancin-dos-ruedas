function r = reconstruir_imu(t, ang_deg, w, rk, qang, qbias)
% RECONSTRUIR_IMU  Entradas del Kalman del firmware a partir de un registro en
% RAM de balancin.ino, que guarda solo la salida: thetaP (ang_deg, en
% centesimas de grado) y thetaPDot = giro - bias_k (w, en mrad/s).
% Con la recursion de Kalman_GetAngle en regimen (ganancias K0, K1):
%   ang_k  = ang_{k-1} + dt (giro_k - bias_{k-1}) + K0 y_k
%   bias_k = bias_{k-1} + K1 y_k,   w_k = giro_k - bias_k
%   => ang_k - ang_{k-1} = dt w_k + (dt K1 + K0) y_k
% y_k (innovacion) sale de cada paso; de ahi el angulo que entro desde el
% acelerometro (tiltAccel - offTilt: el marco del registro) y el giro crudo
% (salvo el sesgo al empezar el registro, que no se conoce).
% Generaliza giro_crudo.m (D7), que hace lo mismo.
% r: dt, K0, K1, acc (rad, marco del registro), giro (rad/s), bias (rad/s,
% relativo al inicio), sq (desvio de acc por la cuantizacion del registro).
dt = median(diff(t));
[~, K0, K1] = kalman_regimen(dt, qang, qbias, rk);
a = ang_deg(:)*pi/180; w = w(:);
y = (diff(a) - dt*w(2:end)) / (dt*K1 + K0);
r.dt = dt; r.K0 = K0; r.K1 = K1;
r.bias = [0; cumsum(K1*y)];
r.giro = w + r.bias;
r.acc = [NaN; a(2:end) - K0*y + y];
% el registro trunca a 0,01 deg: error uniforme de ancho q en cada angulo,
% la diferencia tiene varianza q^2/6 y se amplifica por 1/(dt K1 + K0)
q = 0.01*pi/180;
r.sq = q/sqrt(6)/(dt*K1 + K0);
end

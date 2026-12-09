function w = velocidad_ventana(t, th, ventana)
% VELOCIDAD_VENTANA  w(t) = [th(t + v/2) - th(t - v/2)] / v, por interpolacion.
% Misma derivada para medido y simulado (por defecto v = 20 ms).
if nargin < 3, ventana = 0.02; end
h = ventana/2;
[tu, iu] = unique(t);
a = interp1(tu, th(iu), t + h); b = interp1(tu, th(iu), t - h);
w = (a - b)/ventana;
w(t + h > t(end) | t - h < t(1)) = NaN;
end

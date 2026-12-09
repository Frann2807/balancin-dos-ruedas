function m = metricas_limite(t, w, w_hat, pwm, ref)
% METRICAS_LIMITE  Metricas del barrido del limite del PI (limite_encoder_pi.m).
% ref = [0 0; t1 r1; t2 r2; tfin r2]: regimen en r1 y en r2 (la segunda mitad
% de cada tramo, 0,25 s), y escalon r1 -> r2 en t2.
%   pwm_std, pwm_pico: desvio y maximo |PWM - media| en regimen [cuentas de PWM]
%   sat_reg: fraccion del regimen con el PWM saturado
%   w_std, w_hat_std: desvio de la velocidad real y de la estimada [rad/s de rueda]
%   tau63, tr: primer cruce del 63 % y subida 10-90 % de la velocidad REAL en el
%   escalon (interpolado entre muestras); Mp sobrepico [%]; sat_esc: fraccion
%   de los primeros 50 ms del escalon con el PWM saturado
r1 = ref(2, 2); r2 = ref(3, 2); t2 = ref(3, 1); tf = ref(end, 1);
a = t >= t2 - 0.25 & t < t2; b = t >= tf - 0.25 & t < tf;
m.pwm_std = mean([std(pwm(a)), std(pwm(b))]);
m.pwm_pico = max([max(abs(pwm(a) - mean(pwm(a)))), max(abs(pwm(b) - mean(pwm(b))))]);
m.sat_reg = mean(abs(pwm(a | b)) >= 254.5);
m.w_std = mean([std(w(a)), std(w(b))]);
m.w_hat_std = mean([std(w_hat(a)), std(w_hat(b))]);
k = t >= t2 & t < t2 + 0.25;
tt = t(k) - t2; y = (w(k) - r1)/(r2 - r1);
m.tau63 = cruce(tt, y, 0.632);
m.tr = cruce(tt, y, 0.9) - cruce(tt, y, 0.1);
m.Mp = max(0, 100*(max(y) - 1));
m.sat_esc = mean(abs(pwm(t >= t2 & t < t2 + 0.05)) >= 254.5);
end

function tc = cruce(t, y, nivel)
i = find(y >= nivel, 1);
if isempty(i), tc = NaN; return; end
if i == 1, tc = t(1); return; end
tc = t(i-1) + (nivel - y(i-1))*(t(i) - t(i-1))/(y(i) - y(i-1));
end

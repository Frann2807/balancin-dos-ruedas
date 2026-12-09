function m = metricas_D9(o, t_reg)
% METRICAS_D9  Metricas de una simulacion del balancin con control (D9).
%  cae        1 si |theta| supera 45 grados (o el control frena)
%  th_max     [grados] maximo |theta|
%  ts_th1     [s] ultimo instante con |theta| > 1 grado (establecimiento del angulo)
%  x_max      [mm] maximo |x| (x = r_w (alpha + theta), posicion del eje)
%  pwm_max, sat   maximo |PWM| y fraccion del tiempo con algun PWM en +-255
%  Regimen (ultimos t_reg segundos; por defecto la mitad, hasta 4 s):
%  th_amp, x_amp  semiamplitud pico a pico de theta [grados] y x [mm]
%  th_med, x_med  valores medios; per_th, per_x [s] periodo dominante (FFT)
%  pwm_rms, pwm_std   PWM medio cuadratico y desvio (ruido/ciclo en el actuador)
if nargin < 2, t_reg = min(4, o.V.t_fin/2); end
dt = 1e-3;
t = (0:dt:o.V.t_fin)';
th = interp1(o.theta.t, o.theta.y, t, 'previous', 'extrap')*180/pi;
al = interp1(o.alpha.t, o.alpha.y, t, 'previous', 'extrap');
x = o.V.r_w*(al + th*pi/180)*1e3;
pw = interp1(o.pwm.t, o.pwm.y, t, 'previous', 'extrap');
m.cae = max(abs(th)) > 45;
if isfield(o, 'ctrl') && isfield(o.ctrl, 'y')
    cy = o.ctrl.y; if size(cy, 2) >= 7 && any(cy(:,7) > 0), m.cae = true; end
end
m.th_max = max(abs(th));
i = find(abs(th) > 1, 1, 'last');
if isempty(i), m.ts_th1 = 0; elseif i == numel(t), m.ts_th1 = Inf; else, m.ts_th1 = t(i+1); end
m.x_max = max(abs(x));
m.pwm_max = max(abs(pw(:)));
m.sat = mean(any(abs(pw) >= 254.5, 2));
r = t >= o.V.t_fin - t_reg;
m.th_amp = (max(th(r)) - min(th(r)))/2;  m.th_med = mean(th(r));
m.x_amp = (max(x(r)) - min(x(r)))/2;     m.x_med = mean(x(r));
m.th_rms = sqrt(mean((th(r) - m.th_med).^2));
m.pwm_rms = sqrt(mean(mean(pw(r,:).^2)));
m.pwm_std = mean(std(pw(r,:)));
m.per_th = periodo(th(r), dt);
m.per_x = periodo(x(r), dt);
if m.cae
    flds = {'ts_th1', 'th_amp', 'x_amp', 'th_rms', 'per_th', 'per_x'};
    for k = 1:numel(flds), m.(flds{k}) = NaN; end
end
end

function T = periodo(y, dt)
% periodo dominante por FFT (sin la media); NaN si la senal es casi constante
y = y - mean(y);
if max(abs(y)) < 1e-6, T = NaN; return; end
n = numel(y);
w = 0.5*(1 - cos(2*pi*(0:n-1)'/(n-1)));   % ventana de Hann
Y = abs(fft(y .* w));
f = (0:n-1)'/(n*dt);
k = 2:floor(n/2);
[~, i] = max(Y(k));
T = 1/f(k(i));
end

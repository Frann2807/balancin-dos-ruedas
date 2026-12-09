function w = velocidad_firmware(c, Ts, cuentas_rev)
% VELOCIDAD_FIRMWARE  Estimacion de velocidad del firmware (balancin.ino,
% TaskControl): diferencia de cuentas entre dos ciclos del lazo, dividida
% por el periodo NOMINAL Ts (no por el tiempo medido):
%   vel = (p_k - p_{k-1}) / Ts / CUENTAS_REV * 2*pi      [rad/s del motor]
% Sin ventana ni filtro. Resolucion: 2*pi/(cuentas_rev*Ts) (224 rad/s con
% Ts = 1 ms; 112 con 2 ms; 45 con 5 ms). c: cuentas (vector columna).
if nargin < 3, cuentas_rev = 28; end
c = c(:);
w = [NaN; diff(c)] * 2*pi/cuentas_rev/Ts;
end

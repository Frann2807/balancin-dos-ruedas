function [T, wss, rms] = tm_escalon(t, th, u)
% TM_ESCALON  Constante de tiempo mecanica del primer tramo encendido de un
% escalon (mismo metodo que scripts_python/t3_escalon.py): se ajusta la
% POSICION th = th0 + w_ss [s - T (1 - e^{-s/T})], s = t - t0 - t_on.
% Se aplica igual a medido y simulado.
on = find(u ~= 0);
i0 = on(1); i1 = i0 - 1 + find(u(i0:end) ~= u(i0), 1) - 1;
if isempty(i1), i1 = numel(u); end
sg = sign(u(i0));
tt = t(i0:i1) - t(i0); y = sg*th(i0:i1);
m = numel(tt); j = max(1, m - 50);
p0 = [y(1), (y(end) - y(j))/(tt(end) - tt(j)), 0.035, 0];
f = @(p) modelo(p, tt) - y;
op = optimoptions('lsqnonlin', 'Display', 'off');
p = lsqnonlin(f, p0, [-Inf 0 1e-3 -0.01], [Inf 1e4 1 0.02], op);
T = p(3); wss = sg*p(2); rms = sqrt(mean(f(p).^2));
end

function y = modelo(p, tt)
s = max(tt - p(4), 0);
y = p(1) + p(2)*(s - p(3)*(1 - exp(-s/p(3))));
end

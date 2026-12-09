function m = rapido_f4(t, Y, nombres, t_reg, f0)
% Componente rapida (4-40 Hz) de varias senales: frecuencia del pico de la
% primera senal (o f0 dado), semiamplitud en f0 +-2 Hz y fase relativa a la primera.
dt = 1e-3; r = t >= t(end) - t_reg;
tt = (t(find(r,1)):dt:t(end))';
n = numel(tt); w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/(n-1));
f = (0:n-1)'/(n*dt);
Z = zeros(numel(f), numel(Y));
for i = 1:numel(Y)
    yy = interp1(t, Y{i}, tt, 'previous', 'extrap'); yy = yy - mean(yy);
    Z(:,i) = fft(yy.*w);
end
v = f > 4 & f < 40;
if nargin < 5 || isempty(f0)
    A = abs(Z(:,1)); A(~v) = 0; [~, i0] = max(A); f0 = f(i0);
else
    [~, i0] = min(abs(f - f0));
end
b = abs(f - f0) < 2 | abs(f - (1/dt - f0)) < 2;
m.f0 = f0;
for i = 1:numel(Y)
    Zb = Z(:,i); Zb(~b) = 0; yb = real(ifft(Zb))/mean(w);
    m.(nombres{i}) = [sqrt(2)*std(yb), rad2deg(angle(Z(i0,i)/Z(i0,1))), ...
        sum(abs(Z(b & f < 1/(2*dt), i)).^2)/sum(abs(Z(f > 0.2 & f < 1/(2*dt), i)).^2)];
end
end

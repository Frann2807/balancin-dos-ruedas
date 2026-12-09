% fig_perfil_irx: ejemplo del perfil cicloidal de 'irx 300' (informe, 4.7).
% Parametros de la tabla de perfiles del informe: v_max 0,35 m/s, a_max 0,3 m/s^2.
% Salida: Imagenes/perfil_irx300.pdf
D = 0.3; vmax = 0.35; amax = 0.3; g = 9.81;
T = max(2*D/vmax, sqrt(2*pi*D/amax));
t = linspace(-0.3, T + 0.5, 600); tau = min(max(t, 0), T); w = 2*pi/T;
dentro = t > 0 & t < T;
x = D*(tau/T - sin(w*tau)/(2*pi));
v = dentro .* (D/T*(1 - cos(w*tau)));
a = dentro .* (D/T*w*sin(w*tau));
Y = {1e3*x, v, a/g*180/pi}; L = {'x_r [mm]', 'v_r [m/s]', '\theta_r = a_r/g [°]'};
f = figure('Units', 'centimeters', 'Position', [2 2 16 4.6], 'Color', 'w');
for k = 1:3
    subplot(1, 3, k); plot(t, Y{k}, 'LineWidth', 1.3); grid on; hold on;
    xline(0, ':', 'Color', [0.5 0.5 0.5]); xline(T, ':', 'Color', [0.5 0.5 0.5]);
    xlabel('\tau [s]'); ylabel(L{k}); xlim([t(1) t(end)]);
end
fprintf('T = %.2f s, v pico %.3f m/s, a pico %.3f m/s2, theta pico %.2f grados\n', T, 2*D/T, D/T*w, D/T*w/g*180/pi);
dirI = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..', 'Imagenes');
exportgraphics(f, fullfile(dirI, 'perfil_irx300.pdf'), 'ContentType', 'vector');
close(f);

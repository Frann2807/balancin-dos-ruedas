function fig_informe_capa(cfg, config, lado, capa, niveles)
% FIG_INFORME_CAPA  Figura de validacion de una capa para el informe.
%   (a) escalones de PWM aplicados (identificacion): w medido y simulado
%       para algunos niveles representativos
%   (b) consigna de PWM de la secuencia de validacion (no usada para ajustar)
%   (c) w medido y simulado en la secuencia
%   (d) error de la secuencia (simulado - medido)
% Parametros: los de la capa identificada (<capa>_resultado.mat).
%   fig_informe_capa(0, 'desnudoL', 'L', 'D1')
% Guarda datos/T3/procesado/capas/fig_<capa>_<config>_<lado>.pdf y .png
if nargin < 5, niveles = [40 100 160 255]; end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
dT3 = fullfile(raiz, 'datos', 'T3');
dOut = fullfile(dT3, 'procesado', 'capas');
r = load(fullfile(dOut, [capa '_resultado.mat'])); par = r.par;
esc = arrayfun(@(n) fullfile(dT3, sprintf('T3_esc_%s_d1_p%d_01.csv', config, n)), niveles, 'UniformOutput', false);
Re = simular_registros(esc, cfg, lado, par);
Rs = simular_registros({fullfile(dT3, sprintf('T3_seq_%s_d1_01.csv', config))}, cfg, lado, par);

f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 16 18]);
tl = tiledlayout(f, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
col = lines(numel(Re));
% (a) escalones
ax = nexttile([1 1]); hold on;
% consigna de fondo (eje derecho): el PWM aplicado en cada ensayo
yyaxis right
for k = 1:numel(Re)
    stairs(1e3*Re(k).t, Re(k).u, ':', 'Color', col(k,:), 'LineWidth', 1, 'HandleVisibility', 'off');
end
ylim([0 280]); ylabel('PWM (punteado)'); ax.YAxis(2).Color = [0.3 0.3 0.3];
yyaxis left
for k = 1:numel(Re)
    t = Re(k).t; wr = velocidad_ventana(t, Re(k).th); ws = velocidad_ventana(t, Re(k).th_sim);
    plot(1e3*t, wr, '.', 'Color', col(k,:), 'MarkerSize', 3, 'HandleVisibility', 'off');
    plot(1e3*t, ws, '-', 'Color', col(k,:), 'LineWidth', 1, 'DisplayName', sprintf('PWM %d', niveles(k)));
end
ylim([0 2200]); ax.YAxis(1).Color = [0 0 0];
grid on; ylabel('\omega_m [rad/s]'); xlabel('t [ms]');
legend('Location', 'eastoutside');
title({'(a) Escalones de PWM (identificación)', 'punteado: PWM aplicado; puntos: \omega medida; líneas: \omega simulada'});
% (b) consigna de la secuencia
q = Rs(1); t = q.t;
wr = velocidad_ventana(t, q.th); ws = velocidad_ventana(t, q.th_sim);
ok = isfinite(wr) & isfinite(ws);
rmse = sqrt(mean((wr(ok) - ws(ok)).^2)); pct = 100*rmse/(max(wr(ok)) - min(wr(ok)));
a1 = nexttile; stairs(t, q.u, 'k', 'LineWidth', 1); grid on; ylabel('PWM');
ylim([-280 280]); title('(b) Consigna de la secuencia de validación (no usada para ajustar)');
% (c) respuesta
a2 = nexttile; plot(t, wr, '.', 'MarkerSize', 3); hold on; plot(t, ws, 'r-', 'LineWidth', 1);
grid on; ylabel('\omega_m [rad/s]'); legend('medido', 'simulado', 'Location', 'eastoutside');
title('(c) Velocidad del motor en la secuencia');
% (d) error
a3 = nexttile; plot(t, ws - wr, 'm-'); grid on; ylabel('error [rad/s]'); xlabel('t [s]');
title(sprintf('(d) Error simulado - medido: RMSE %s rad/s (%s %% del rango)', coma(rmse, 1), coma(pct, 2)));
linkaxes([a1 a2 a3], 'x'); xlim(a3, [t(1) t(end)]);
base = fullfile(dOut, sprintf('fig_%s_%s_%s', capa, config, lado));
exportgraphics(f, [base '.pdf'], 'ContentType', 'vector');
exportgraphics(f, [base '.png'], 'Resolution', 200);
close(f);
e = ws - wr; io = find(ok); [~, j] = max(abs(e(ok))); im = io(j);
fprintf('%s: niveles PWM (a) %s; secuencia RMSE %.2f rad/s (%.2f %% del rango); error max %.1f rad/s en t = %.2f s (PWM %d, w medido %.0f rad/s); figura %s.pdf\n', ...
    capa, mat2str(niveles), rmse, pct, e(im), t(im), q.u(im), wr(im), base);
end

function c = coma(x, d)
% numero con coma decimal (convencion del informe)
c = strrep(sprintf(['%.' num2str(d) 'f'], x), '.', ',');
end

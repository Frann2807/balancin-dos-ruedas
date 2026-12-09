function M = validar_banco(archivos, cfg, lado, etiqueta, par)
% VALIDAR_BANCO  Simula banco_motor_N<cfg>.slx con el PWM MEDIDO de cada
% registro en RAM y lo compara contra el encoder real.
%
%   M = validar_banco({'...csv', ...}, 20, 'L', '_D2')
%   M = validar_banco(archivos, 20, 'L', '_D2', par)   % par: parametros a
%                                                     % reemplazar (ver simular_registros)
% V_bat: interpolada por registro con la hora del archivo (vbat_registro.m).
% Compara la posicion del motor y la velocidad (diferencia de posicion en
% 20 ms, la misma en real y en simulado). Metricas:
%   rmse_w    RMSE de la velocidad [rad/s] y en % del rango del registro
%   e_wss     error de la velocidad de regimen por tramo de PWM constante [%]
% Guarda una figura por registro en simulacion/datos/T3/procesado/validacion/.

if ischar(archivos), archivos = {archivos}; end
if nargin < 3 || isempty(lado), lado = 'L'; end
if nargin < 4, etiqueta = ''; end
if nargin < 5, par = struct(); end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
dirFig = fullfile(raiz, 'datos', 'T3', 'procesado', 'validacion');
if ~isfolder(dirFig), mkdir(dirFig); end
R = simular_registros(archivos, cfg, lado, par);
M = struct('archivo', {}, 'V_bat', {}, 'rmse_w', {}, 'rmse_pct', {}, 'e_wss', {}, 'w_tramo', {});
for k = 1:numel(R)
    t = R(k).t; u = R(k).u;
    w_real = velocidad_ventana(t, R(k).th); w_sim = velocidad_ventana(t, R(k).th_sim);
    ok = isfinite(w_real) & isfinite(w_sim);
    rmse = sqrt(mean((w_real(ok) - w_sim(ok)).^2));
    rango = max(w_real(ok)) - min(min(w_real(ok)), 0);
    [e, wm] = error_regimen(t, u, w_real, w_sim);
    M(k).archivo = R(k).nombre; M(k).V_bat = R(k).V_bat;
    M(k).rmse_w = rmse; M(k).rmse_pct = 100*rmse/rango; M(k).e_wss = e; M(k).w_tramo = wm;
    fprintf('%-34s %s V_bat %.2f V: RMSE w = %6.1f rad/s (%4.1f %% del rango); regimen [%%]: %s\n', ...
        R(k).nombre, lado, R(k).V_bat, rmse, M(k).rmse_pct, mat2str(round(e, 1)));
    f = figure('Visible', 'off', 'Position', [100 100 900 650]);
    tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact');
    nexttile; stairs(t, u, 'k'); ylabel('PWM'); grid on;
    title(sprintf('%s, motor %s, N%d%s (V_{bat} = %.2f V)', strrep(R(k).nombre, '_', '\_'), ...
        lado, cfg, strrep(etiqueta, '_', ' '), R(k).V_bat));
    nexttile; plot(t, w_real, '.', 'MarkerSize', 3); hold on; plot(t, w_sim, 'r-');
    ylabel('\omega_m [rad/s]'); legend('medido (encoder)', 'simulado', 'Location', 'best'); grid on;
    nexttile; plot(t, w_sim - w_real, 'm'); ylabel('sim - medido [rad/s]'); xlabel('t [s]'); grid on;
    title(sprintf('RMSE = %.1f rad/s (%.1f %% del rango)', rmse, M(k).rmse_pct));
    exportgraphics(f, fullfile(dirFig, sprintf('%s_%s%s.png', R(k).nombre, lado, etiqueta)));
    close(f);
end
end

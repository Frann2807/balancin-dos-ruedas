function fig_limite_encoder(dOut, sufijo)
% FIG_LIMITE_ENCODER  Figuras del barrido de limite_encoder_pi.m, desde el .mat.
%   fig_limite_encoder          (carpeta y .mat por defecto)
% Una figura por N: desvio del PWM en regimen (con el analitico), tau63
% lograda, desvio de la velocidad real de la rueda y margen de fase (lineal).
% Color: encoder (28 cuentas, 112, ideal). Trazo y marcador: Ts (5, 2, 1 ms).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
if nargin < 1 || isempty(dOut), dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas', 'limite_encoder'); end
if nargin < 2, sufijo = ''; end
load(fullfile(dOut, ['limite_resultado' sufijo '.mat']), 'R', 'Ts_v', 'enc_n');
col = [0.85 0.2 0.1; 0.1 0.45 0.85; 0.25 0.25 0.25];   % real, 4x, ideal
est = {'-o', '--s', ':^'};
encl = {'28 cuentas (real)', '112 cuentas (4x)', 'ideal'};
for nf = fieldnames(R)'
    Rn = R.(nf{1}); T = Rn.T; T = T(strcmp(T.carga, 'aire'), :); Nc = T.N(1);
    f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 18 17]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('Limite del PI de velocidad por el encoder, N = %d, rueda en el aire (banco D6)', Nc), 'FontSize', 10);
    campos = {'pwm_std', 'tau63', 'w_std', 'PM'};
    ylab = {'desvio del PWM en regimen [cuentas de PWM]', '\tau_{63} lograda, escalon de 15 rad/s [ms]', ...
        'desvio de \omega_{rueda} real en regimen [rad/s]', 'margen de fase del diseno discreto [deg]'};
    hl = gobjects(0); nl = {};
    for p = 1:4
        ax = nexttile; hold(ax, 'on'); grid(ax, 'on'); set(ax, 'XScale', 'log');
        tdv = unique(T.tau_d);
        for s = 1:numel(Ts_v)
            if p == 1   % analitico: media cuenta de diferencia (desvio de +-1 cuenta ~ dPWM/2)
                plot(ax, 1e3*tdv, 0.5*Rn.cte./(tdv*Ts_v(s)), est{s}(1:end-1), 'Color', [0.6 0.6 0.6], ...
                    'LineWidth', 0.5, 'HandleVisibility', 'off');
            end
            for e = 1:3
                if p == 4 && e > 1, continue; end
                x = T(T.Ts == Ts_v(s) & strcmp(T.enc, enc_n{e}), :);
                y = x.(campos{p}); if p == 2, y = 1e3*y; end
                c = col(e, :); if p == 4, c = [0 0 0]; end
                h = plot(ax, 1e3*x.tau_d, y, est{s}, 'Color', c, 'MarkerSize', 4, 'MarkerFaceColor', 'w');
                if p == 1
                    hl(end+1) = h; nl{end+1} = sprintf('%s, T_s = %g ms', encl{e}, 1e3*Ts_v(s)); %#ok<AGROW>
                end
                if p == 4, h.DisplayName = sprintf('T_s = %g ms', 1e3*Ts_v(s)); end
            end
        end
        xlabel(ax, '\tau_d pedida [ms]'); ylabel(ax, ylab{p}, 'FontSize', 8);
        xlim(ax, [1.8 45]); xticks(ax, [2 3 5 7 10 20 40]);
        xline(ax, 10, 'k--', 'D6', 'HandleVisibility', 'off', 'FontSize', 7);
        switch p
            case 1
                set(ax, 'YScale', 'log'); ylim(ax, [0.2 300]);
                yline(ax, 25.5, 'k:', '10 % de 255', 'HandleVisibility', 'off', 'FontSize', 7);
                text(ax, 2.1, 0.3, 'gris: analitico K_p q/(2 T_s N) 255/V', 'FontSize', 6, 'Color', [0.4 0.4 0.4]);
            case 2
                set(ax, 'YScale', 'log'); ylim(ax, [1 50]);
                plot(ax, [2 40], [2 40], 'k:', 'HandleVisibility', 'off');
                text(ax, 2.1, 8.5, {'piso ~6 ms: el PWM satura', '(K_p \cdot 15 rad/s > V_{bat} - fem)'}, 'FontSize', 6);
                text(ax, 15, 11, 'lograda = pedida', 'FontSize', 6, 'Rotation', 35);
            case 3
                set(ax, 'YScale', 'log'); ylim(ax, [1e-3 10]);
            case 4
                ylim(ax, [-20 100]);
                yline(ax, 60, 'k:', '60 deg', 'HandleVisibility', 'off', 'FontSize', 7);
                legend(ax, 'Location', 'southeast', 'FontSize', 7);
                text(ax, 2.1, 92, 'no depende del encoder', 'FontSize', 6);
        end
    end
    lg = legend(hl, nl, 'NumColumns', 3, 'FontSize', 7); lg.Layout.Tile = 'south';
    exportgraphics(f, fullfile(dOut, sprintf('fig_limite_N%d%s.png', Nc, sufijo)), 'Resolution', 200);
    exportgraphics(f, fullfile(dOut, sprintf('fig_limite_N%d%s.pdf', Nc, sufijo)), 'ContentType', 'vector');
    close(f);
end
end

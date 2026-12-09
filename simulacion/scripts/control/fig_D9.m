function fig_D9(R, dirOut)
% FIG_D9  Figuras de verificar_D9 (D9_resultado.mat): recuperacion desde 5
% grados, estimador del firmware contra observador, ciclos limite por el
% juego y empujon. PNG y PDF en dirOut.
if nargin < 1
    dirOut = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'datos', 'D9', 'procesado');
    S = load(fullfile(dirOut, 'D9_resultado.mat')); R = S.R;
end
col = struct('lqr', [0 0.447 0.741], 'pd', [0.85 0.325 0.098], 'cas', [0.466 0.674 0.188]);
nom = struct('lqr', 'LQR directo', 'pd', 'PD + posicion', 'cas', 'Cascada');
cfgs = [20 40];

%% 1) E1: 5 grados, observador, los tres controladores
f = figure('Visible', 'off', 'Position', [0 0 1000 750]);
for j = 1:2
    for t = {'lqr', 'pd', 'cas'}
        r = R.E1.(sprintf('N%d_%s_obs', cfgs(j), t{1})).o;
        x = r.r_w*(r.alpha + r.theta)*1e3;
        subplot(3, 2, j);     hold on; plot(r.t, r.theta*180/pi, 'Color', col.(t{1}), 'DisplayName', nom.(t{1}));
        subplot(3, 2, 2 + j); hold on; plot(r.t, x, 'Color', col.(t{1}));
        subplot(3, 2, 4 + j); hold on; plot(r.t, r.pwm(:,1), 'Color', col.(t{1}));
    end
    subplot(3, 2, j); title(sprintf('N = %d: 5 grados quieto, observador, juego medido', cfgs(j)));
    ylabel('\theta [grados]'); xlim([0 6]); grid on; if j == 1, legend('Location', 'northeast'); end
    subplot(3, 2, 2 + j); ylabel('x [mm]'); xlim([0 6]); grid on;
    subplot(3, 2, 4 + j); ylabel('PWM L'); xlabel('t [s]'); xlim([0 6]); ylim([-260 260]); grid on;
end
guardar(f, dirOut, 'fig_D9_recuperacion');

%% 2) Estimador: Kalman del firmware (rk 0,2) contra observador, LQR y cascada
f = figure('Visible', 'off', 'Position', [0 0 1000 550]);
for j = 1:2
    k = 0;
    for t = {'lqr', 'cas'}
        k = k + 1;
        subplot(2, 2, (k-1)*2 + j); hold on;
        for e = {'fw', 'obs'}
            r = R.E1.(sprintf('N%d_%s_%s', cfgs(j), t{1}, e{1})).o;
            if strcmp(e{1}, 'fw'), ls = '-'; c = [0.6 0.6 0.6]; else, ls = '-'; c = col.(t{1}); end
            plot(r.t, r.theta*180/pi, ls, 'Color', c, 'DisplayName', sprintf('%s, %s', nom.(t{1}), ...
                strrep(strrep(e{1}, 'fw', 'Kalman firmware rk 0,2'), 'obs', 'observador')));
        end
        title(sprintf('N = %d, %s', cfgs(j), nom.(t{1}))); ylabel('\theta [grados]'); grid on; xlim([0 15]);
        legend('Location', 'northeast'); if k == 2, xlabel('t [s]'); end
    end
end
guardar(f, dirOut, 'fig_D9_estimador');

%% 3) Ciclos limite: regimen con juego 0, medido y doble (LQR y cascada, observador)
f = figure('Visible', 'off', 'Position', [0 0 1000 550]);
cj = {[0.2 0.2 0.2], [0 0.447 0.741], [0.85 0.325 0.098]};
for j = 1:2
    k = 0;
    for t = {'lqr', 'cas'}
        k = k + 1;
        subplot(2, 2, (k-1)*2 + j); hold on;
        rr = {R.E4.(sprintf('N%d_%s_obs_j0', cfgs(j), t{1})).o, R.E1.(sprintf('N%d_%s_obs', cfgs(j), t{1})).o, ...
              R.E4.(sprintf('N%d_%s_obs_j2', cfgs(j), t{1})).o};
        nj = {'sin juego', 'juego medido', 'juego doble'};
        for q = 1:3
            plot(rr{q}.t, rr{q}.theta*180/pi, 'Color', cj{q}, 'DisplayName', nj{q});
        end
        xlim([10 15]); grid on; ylabel('\theta [grados]');
        title(sprintf('N = %d, %s, observador: regimen', cfgs(j), nom.(t{1})));
        legend('Location', 'northeast'); if k == 2, xlabel('t [s]'); end
    end
end
guardar(f, dirOut, 'fig_D9_ciclo_limite');

%% 4) Empujon chico (observador)
f = figure('Visible', 'off', 'Position', [0 0 1000 550]);
for j = 1:2
    for t = {'lqr', 'pd', 'cas'}
        r = R.E2.(sprintf('N%d_%s_obs', cfgs(j), t{1})).o;
        x = r.r_w*(r.alpha + r.theta)*1e3;
        subplot(2, 2, j);     hold on; plot(r.t, r.theta*180/pi, 'Color', col.(t{1}), 'DisplayName', nom.(t{1}));
        subplot(2, 2, 2 + j); hold on; plot(r.t, x, 'Color', col.(t{1}));
    end
    subplot(2, 2, j); title(sprintf('N = %d: empujon de 5 mN s en t = 2 s, observador', cfgs(j)));
    ylabel('\theta [grados]'); xlim([1.5 8]); grid on; if j == 1, legend('Location', 'northeast'); end
    subplot(2, 2, 2 + j); ylabel('x [mm]'); xlabel('t [s]'); xlim([1.5 8]); grid on;
end
guardar(f, dirOut, 'fig_D9_empujon');
end

function guardar(f, d, nombre)
exportgraphics(f, fullfile(d, [nombre '.png']), 'Resolution', 150);
exportgraphics(f, fullfile(d, [nombre '.pdf']), 'ContentType', 'vector');
close(f);
end

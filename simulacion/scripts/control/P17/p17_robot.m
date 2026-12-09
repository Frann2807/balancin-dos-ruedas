function p17_robot()
% P17_ROBOT  LQR + PI contra PD + PI en el robot y en la simulacion (validar_F4:
% mismo theta y theta_d al armar, V_bat, ganancias y estimador). Ensayos del 9/12:
% F4_final_lqr_01 (modo 2) y F4_final_pd_01 (modo 3). El modo 3 necesita la
% biblioteca con el modo 3 en bloques (copia parcheada, parche_modo3_copia.m).
% Figura (una sola, para el informe): theta, x y PWM, robot (continuo) y sim (trazos);
% abajo, x del PD en la simulacion con sesgo 0 / -0,2 / -3,2 grados/s (de P17_sesgo).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts', 'validacion'));
dirO = fullfile(raiz, 'datos', 'D9', 'procesado', 'P17');
regs = {'F4_final_lqr_01', 'LQR + PI', [0.466 0.674 0.188]; 'F4_final_pd_01', 'PD + PI', [0.85 0.325 0.098]};
fid = fopen(fullfile(dirO, 'P17_robot.txt'), 'w');
f = figure('Visible', 'off', 'Position', [0 0 760 620]);
for j = 1:2
    V = validar_F4(fullfile(raiz, 'datos', 'F4', [regs{j,1} '.csv']), struct('fig', false));
    o = V.o;  tR = V.tR;  k = tR <= o.ctrl.t(end);
    tS = o.ctrl.t;  pS = interp1(o.pwm.t, o.pwm.y(:,1), tS, 'previous', 'extrap');
    thR = V.thR*180/pi;  xR = V.xR;  pR = double(V.uR);
    thS = o.ctrl.y(:,4)*180/pi;  xS = o.ctrl.y(:,2);
    r = tR >= 2;  rs = tS >= 2;
    s = sprintf('%-9s robot / sim: theta sd %.2f / %.2f grados | x de %.0f a %.0f mm / de %.0f a %.0f mm, x final %.0f / %.0f mm | PWM sd %.0f / %.0f (t >= 2 s; duracion %.1f s)', ...
        regs{j,2}, std(thR(r)), std(thS(rs)), 1e3*min(xR), 1e3*max(xR), 1e3*min(xS), 1e3*max(xS), 1e3*xR(end), 1e3*xS(end), std(pR(r)), std(pS(rs)), tR(end));
    fprintf('%s\n', s);  fprintf(fid, '%s\n', s);
    c = regs{j,3};  cs = 0.5*c + 0.5;
    subplot(4, 1, 1); hold on; plot(tR, thR, '-', 'Color', c, 'DisplayName', [regs{j,2} ' robot']); plot(tS, thS, '--', 'Color', cs, 'DisplayName', [regs{j,2} ' sim']);
    subplot(4, 1, 2); hold on; plot(tR, 1e3*xR, '-', 'Color', c); plot(tS, 1e3*xS, '--', 'Color', cs);
    subplot(4, 1, 3); hold on; plot(tR, pR, '-', 'Color', c); plot(tS, pS, '--', 'Color', cs);
end
fclose(fid);
subplot(4,1,1); ylabel('\theta [°]'); grid on; ylim([-6 6]); legend('FontSize', 6, 'Location', 'northeast', 'NumColumns', 2);
title('LQR + PI contra PD + PI: robot (continuo) y simulación (trazos), mismas condiciones', 'FontSize', 8);
subplot(4,1,2); ylabel('x [mm]'); grid on;
subplot(4,1,3); ylabel('PWM'); grid on; ylim([-150 150]); xlabel('t [s]');
subplot(4,1,4); hold on;
S = fullfile(dirO, 'P17_sesgo_series.mat');
if exist(S, 'file')
    Z = load(S);
    plot(Z.t0, Z.x0, 'Color', [0.4 0.4 0.4], 'DisplayName', 'sesgo 0');
    plot(Z.t2, Z.x2, 'Color', [0.85 0.325 0.098], 'DisplayName', 'sesgo -0,2 °/s');
    plot(Z.t32, Z.x32, 'r', 'DisplayName', 'sesgo -3,2 °/s (pierde el equilibrio)');
    legend('FontSize', 6, 'Location', 'northwest'); title('Simulación del PD + PI, 20 s: x según el sesgo residual del giróscopo', 'FontSize', 8);
end
ylabel('x [m]'); xlabel('t [s]'); grid on; xlim([0 20]);
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
exportgraphics(f, fullfile(dirO, 'P17_lqr_vs_pd.png'), 'Resolution', 200);
exportgraphics(f, fullfile(dirO, 'P17_lqr_vs_pd.pdf'), 'ContentType', 'vector'); close(f);
end

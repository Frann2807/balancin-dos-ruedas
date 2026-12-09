function p3_regimen_robot_sim()
% Informe 5.4: LQR + PI en regimen, robot contra simulacion no lineal
% (validar_F4: mismo theta y theta_d al armar, V_bat y ganancias).
% Ensayos: F4_perfil4_01 (regimen) y F4_cascada_carga43_01 (43 g de carga;
% la simulacion no tiene la carga). Ventana: 5 a 20 s desde el armado.
% Figura: datos/D9/procesado/P3/P3_regimen_robot_sim.pdf
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');
regs = {'F4_perfil4_01', 'F4_cascada_carga43_01'};
tit = {'Régimen', 'Con 43 g de carga (la simulación no la tiene)'};
f = figure('Units', 'centimeters', 'Position', [2 2 16 7.5], 'Color', 'w');
for j = 1:2
    R = validar_F4(fullfile(raiz, 'datos', 'F4', [regs{j} '.csv']), struct('fig', false));
    tS = R.o.ctrl.t;  thS = R.o.ctrl.y(:, 4)*180/pi;  xS = 1e3*R.o.ctrl.y(:, 2);
    tR = R.tR;  thR = R.thR*180/pi;  xR = 1e3*R.xR;
    rR = tR >= 5 & tR <= 20;  rS = tS >= 5 & tS <= 20;
    fprintf('%s: theta robot %.2f a %.2f, sim %.2f a %.2f grados; x robot %.1f a %.1f, sim %.1f a %.1f mm\n', ...
        regs{j}, min(thR(rR)), max(thR(rR)), min(thS(rS)), max(thS(rS)), min(xR(rR)), max(xR(rR)), min(xS(rS)), max(xS(rS)));
    qR = tR >= 10 & tR <= 12;  qS = tS >= 10 & tS <= 12;   % theta: ventana de 2 s para ver la forma
    subplot(2, 2, j); plot(tR(qR), thR(qR), 'LineWidth', 0.8); hold on; plot(tS(qS), thS(qS), '--', 'LineWidth', 0.8);
    grid on; ylabel('\theta [°]'); title(tit{j}, 'FontSize', 8); xlim([10 12]);
    if j == 1, legend('robot', 'simulación', 'Location', 'northeast', 'FontSize', 7); end
    subplot(2, 2, j + 2); plot(tR(rR), xR(rR), 'LineWidth', 0.8); hold on; plot(tS(rS), xS(rS), '--', 'LineWidth', 0.8);
    grid on; ylabel('x [mm]'); xlabel('t [s]'); xlim([5 20]);
end
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
exportgraphics(f, fullfile(dirP, 'P3_regimen_robot_sim.pdf'), 'ContentType', 'vector');
close(f);
end

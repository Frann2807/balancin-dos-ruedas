function p3_secuencia_robot_sim(reg)
% Informe 5.6: LQR + PI con la secuencia irx 300, girar 180, irx 300
% (comandos tras el armado, del _param.json), robot contra simulacion no
% lineal (validar_F4 con la referencia de secuencia de desagregar_lib).
% psi en los dos con las cuentas de los encoders, como el firmware:
% psi = -r_w q ((pR - pR0) - (pL - pL0))/d_w  (+ = giro a la izquierda).
% Figura: datos/D9/procesado/P3/P3_secuencia_robot_sim.pdf
if nargin < 1, reg = 'F4_final_secuencia_02'; end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
q = 2*pi/(28*config_N);
R = validar_F4(fullfile(raiz, 'datos', 'F4', [reg '.csv']), struct('fig', false));
% robot
T = readtable(fullfile(raiz, 'datos', 'F4', [reg '.csv']));
ia = find(T.armado == 1 & T.pausa == 0, 1);
tR = T.t_s(ia:end) - T.t_s(ia);
thR = T.th_rad(ia:end)*180/pi;  xR = 1e3*T.x_m(ia:end);
psR = -r_w*q*((T.pR(ia:end) - T.pR(ia)) - (T.pL(ia:end) - T.pL(ia)))/d_w*180/pi;
% simulacion
tS = R.o.ctrl.t;  thS = R.o.ctrl.y(:, 4)*180/pi;  xS = 1e3*R.o.ctrl.y(:, 2);
cL = R.o.cuentas_L;  cR = R.o.cuentas_R;
tc = cL.t;  pLs = cL.y(:, 1);  pRs = interp1(cR.t, cR.y(:, 1), tc, 'previous', 'extrap');
psS = -r_w*q*((pRs - pRs(1)) - (pLs - pLs(1)))/d_w*180/pi;
if abs(psS(end) + psR(end)) < abs(psS(end) - psR(end)), psS = -psS; end   % mismo sentido que el robot
fprintf('robot: x final %.0f mm, psi final %.1f grados, theta %.1f a %.1f\n', xR(end), psR(end), min(thR), max(thR));
fprintf('sim:   x final %.0f mm, psi final %.1f grados, theta %.1f a %.1f\n', xS(end), psS(end), min(thS), max(thS));
f = figure('Units', 'centimeters', 'Position', [2 2 16 9], 'Color', 'w');
subplot(3, 1, 1); plot(tR, thR, 'LineWidth', 0.7); hold on; plot(tS, thS, '--', 'LineWidth', 0.8);
grid on; ylabel('\theta [°]'); xlim([0 20]);
legend('robot', 'simulación', 'Location', 'northwest', 'FontSize', 7);
title('irx 300 (5 s), girar 180 (9 s) e irx 300 (14 s)', 'FontSize', 8);
subplot(3, 1, 2); plot(tR, xR, 'LineWidth', 0.9); hold on; plot(tS, xS, '--', 'LineWidth', 0.9);
grid on; ylabel('x [mm]'); xlim([0 20]);
subplot(3, 1, 3); plot(tR, psR, 'LineWidth', 0.9); hold on; plot(tc, psS, '--', 'LineWidth', 0.9);
grid on; ylabel('\psi [°]'); xlabel('t [s]'); xlim([0 20]);
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
exportgraphics(f, fullfile(dirP, 'P3_secuencia_robot_sim.pdf'), 'ContentType', 'vector');
close(f);
end

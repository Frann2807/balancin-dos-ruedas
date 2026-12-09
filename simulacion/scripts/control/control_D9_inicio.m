function c = control_D9_inicio(p, pL, pR, ax_g, az_g)
%#codegen
% CONTROL_D9_INICIO  Estado inicial del control D9 al armar: los encoders
% arrancan en la cuenta actual (alpha = 0, posX = 0, como el firmware al
% armar) y el observador arranca en theta = p.th_ini,
% x = r_w theta (alpha = 0) y velocidades y sesgo nulos.
% En el robot el observador correria desde antes de armar (como el Kalman):
% la simulacion lo arranca convergido en p.th_ini (el angulo inicial). La
% primera muestra del acelerometro no sirve (el DLPF arranca en cero).
th0 = p.th_ini;
c = struct('t', 0, 'c0', (pL + pR)/2, 'lastPL', pL, 'lastPR', pR, 'posX', 0, ...
    'xp', [p.r_w*th0; 0; th0; 0; 0], 'up', 0, 'IL', 0, 'IR', 0, 'freno', 0, 'vf', 0, ...
    'c0L', pL, 'c0R', pR, 'yI', 0, 'racc', 0);   % racc: consigna integrada del modo 3   % yaw (F4, 5/12): cuentas de cada lado al armar e integral
end

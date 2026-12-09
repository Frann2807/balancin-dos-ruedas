function [xp, xa] = observador_paso(xp, u, y, O)
%#codegen
% OBSERVADOR_PASO  Observador de estado completo (Kalman de regimen, forma
% "estimacion actual"), un ciclo de Ts:
%   correccion:  xa = xp + M (y - C xp - D u)      (usa la medicion de este ciclo)
%   prediccion:  xp = Ad xa + Bd u                 (para el ciclo siguiente)
% Estado: [x; x_d; theta; theta_d; b] (b: sesgo del giro). y: [alpha_enc;
% giro; theta_acc] (rad, rad/s, rad). O: Ad, Bd, C, D, M (disenar_D8_observador.m).
xa = xp + O.M * (y - O.C * xp - O.D * u);
xp = O.Ad * xa + O.Bd * u;
end

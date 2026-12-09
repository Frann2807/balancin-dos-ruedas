function e = estimador_firmware_inicio(p, pL, pR)
%#codegen
% Estado inicial del estimador del firmware. El Kalman arranca en el
% angulo p.ang0 (salida, ya sin offTilt) y sesgo p.bias0, con la P de
% regimen (el robot corre el filtro desde el arranque). Los encoders
% arrancan en la cuenta actual (sin el salto del primer ciclo).
[P, ~, ~] = kalman_regimen(p.Ts, p.qang, p.qbias, p.rk);
k = struct('angle', p.invAng*p.ang0 + p.offTilt, 'bias', p.bias0, 'P', P);
e = struct('k', k, 'thetaP', p.ang0, 'angGiro', 0, 'lastPL', pL, 'lastPR', pR, ...
    'velXAnt', 0, 'xddEst', 0);
end

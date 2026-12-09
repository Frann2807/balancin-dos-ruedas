function [P, K0, K1] = kalman_regimen(dt, qang, qbias, rk)
%#codegen
% KALMAN_REGIMEN  Covarianza y ganancias de regimen del Kalman del firmware:
% itera la recursion de Kalman_GetAngle desde P = I (lo que hace el robot,
% que corre el filtro siempre, tambien antes de armar) hasta que no cambia.
P = eye(2); K0 = 0; K1 = 0;
for it = 1:200000
    P00 = P(1,1) + dt*(dt*P(2,2) - P(1,2) - P(2,1) + qang);
    P01 = P(1,2) - dt*P(2,2);  P10 = P(2,1) - dt*P(2,2);  P11 = P(2,2) + qbias*dt;
    S = max(P00 + rk, 1e-4);  K0 = P00/S;  K1 = P10/S;
    Pn = [P00 - K0*P00, P01 - K0*P01; P10 - K1*P00, P11 - K1*P01];
    if max(abs(Pn(:) - P(:))) < 1e-15, P = Pn; break; end
    P = Pn;
end
end

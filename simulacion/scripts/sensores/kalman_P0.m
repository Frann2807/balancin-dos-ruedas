function v = kalman_P0(dt, qang, qbias, rk, k)
% KALMAN_P0  Un elemento de la covarianza de regimen del Kalman del firmware
% (kalman_regimen), para la condicion inicial de los retardos del bloque
% "Kalman (2 estados)" de lib_balancin: k = 1 -> P00, 2 -> P01 (= P10),
% 3 -> P11. La P es simetrica: arranca en la identidad y la recursion la
% mantiene simetrica.
P = kalman_regimen(dt, qang, qbias, rk);
e = [P(1,1), P(1,2), P(2,2)];
v = e(k);
end

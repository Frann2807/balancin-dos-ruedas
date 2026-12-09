function [e, w_med, u_tr] = error_regimen(t, u, w_real, w_sim)
% ERROR_REGIMEN  Error de la velocidad de regimen por tramo de PWM constante:
% medias en el ultimo 25 % de cada tramo de al menos 0,2 s con PWM ~= 0 y
% |w| > 20 rad/s. e = 100 (w_sim - w_real)/w_real [%].
cambios = [1; find(diff(u) ~= 0) + 1; numel(u) + 1];
e = []; w_med = []; u_tr = [];
for j = 1:numel(cambios) - 1
    i1 = cambios(j); i2 = cambios(j+1) - 1;
    if u(i1) == 0 || (t(i2) - t(i1)) < 0.2, continue; end
    r = i1 + round(0.75*(i2 - i1)) : i2;
    wr = mean(w_real(r), 'omitnan'); ws = mean(w_sim(r), 'omitnan');
    if abs(wr) > 20
        e(end+1) = 100*(ws - wr)/wr; w_med(end+1) = wr; u_tr(end+1) = u(i1); %#ok<AGROW>
    end
end
end

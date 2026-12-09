% REVISION_RESULTADOS  Respaldo de dos frases de 06_resultados.tex (28/11/2026):
% instante del error maximo del estimador (S1) y forma del regimen con
% friccion de Coulomb (S3): ciclo limite o desvio sostenido.
% Uso: desde simulacion/, addpath(pwd); run('scripts/revision_resultados.m')
aqui = fileparts(mfilename('fullpath')); raiz = fullfile(aqui, '..');
cd(raiz); clear config_N; variables_silencio = true; variables;
tg = (0:0.001:3)'; rs = @(ts) interp1(ts.Time, squeeze(ts.Data), tg, 'linear', 'extrap');
mdl = 'balancin_lazo_cerrado'; load_system(fullfile(raiz,'modelos',mdl));
th0 = 5*pi/180; F_emp = 0; enc_suma_theta = 1;
% S1
usar_ruido = 0; usar_friccion = 0; out = sim(mdl);
th = rs(out.theta); the = rs(out.theta_est); v = rs(out.v);
[e, k] = max(abs(the-th)); [~, kv] = max(abs(v));
fprintf('S1: max|e_th| = %.3f grados en t = %.3f s; max|v| en t = %.3f s\n', e*180/pi, tg(k), tg(kv));
fprintf('    |e_th| medio en t > 1 s = %.4f grados\n', mean(abs(the(tg>1)-th(tg>1)))*180/pi);
% S3 sin ruido y 12 s, para ver la forma del regimen
usar_ruido = 0; usar_friccion = 1; out = sim(mdl, 'StopTime', '12');
tl = (0:0.001:12)'; rl = @(ts) interp1(ts.Time, squeeze(ts.Data), tl, 'linear', 'extrap');
th = rl(out.theta)*180/pi; x = rl(out.x)*1e3;
for a = [2 4 6 8 10]
    w = tl >= a & tl < a+2;
    fprintf('S3 t %2d-%2d s: theta %.2f a %.2f grados (media %.2f); x %.1f a %.1f mm\n', ...
        a, a+2, min(th(w)), max(th(w)), mean(th(w)), min(x(w)), max(x(w)));
end
pk = find(diff(sign(diff(th))) < 0) + 1; pk = pk(tl(pk) > 2 & th(pk) > max(th(tl>2)) - 0.5);
fprintf('    maximos de theta en t = %s s\n', mat2str(tl(pk).', 4));
close_system(mdl, 0);

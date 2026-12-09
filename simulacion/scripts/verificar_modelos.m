%% verificar_modelos.m - corre los modelos de Simulink de la revision 27/11
% 1) balancin_lineal_vs_nolineal: mismo LQR discreto y estado ideal, desde
%    theta0 = 1, 5, 10 y 20 grados. Compara (A) no lineal + motor con L,
%    (B) no lineal + motor reducido y (C) lineal.
% 2) balancin_lazo_cerrado: escenarios con sensores, Kalman y perturbacion.
% Figuras: Imagenes/rev_lineal_vs_nolineal.png, Imagenes/rev_lazo_cerrado.png
% Los numeros dependen de J_p [PROV] y de pesos LQR [PROV]: verifican que
% los modelos corren y son coherentes, no son resultados del informe.

aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..'); dirImg = fullfile(raiz, '..', 'Imagenes');
cd(raiz); clear config_N; variables_silencio = true; variables;
tg = (0:0.001:3)';
rs = @(ts) interp1(ts.Time, squeeze(ts.Data), tg, 'linear', 'extrap');

%% 1) Lineal frente a no lineal
mdl = 'balancin_lineal_vs_nolineal'; load_system(fullfile(raiz,'modelos',mdl));
fprintf('\n1) Lineal frente a no lineal (LQR discreto, Ts = %g ms, sin friccion)\n', 1e3*Ts);
fprintf('   %-8s %-10s %-14s %-14s %-12s %-10s\n', 'th0[deg]', 'max|th|', 'err L (A-B)', 'err lin (B-C)', 'max|v| [V]', 'satura');
figure('Visible','off','Position',[0 0 900 380]);
angs = [1 5 10 20]; R1 = struct();
for k = 1:numel(angs)
    th0 = angs(k)*pi/180; usar_friccion = 0;
    out = sim(mdl);
    tA = rs(out.theta_A); tB = rs(out.theta_B); tC = rs(out.theta_C); vB = rs(out.v_B);
    ref = max(abs(tC));
    eAB = max(abs(tA - tB))/ref; eBC = max(abs(tB - tC))/ref;
    fprintf('   %-8g %-10.2f %-14s %-14s %-12.2f %-10s\n', angs(k), ref*180/pi, ...
        sprintf('%.2f %%', 100*eAB), sprintf('%.2f %%', 100*eBC), max(abs(vB)), mat2str(max(abs(vB)) >= V_sat-1e-6));
    R1(k).th0 = angs(k); R1(k).eAB = eAB; R1(k).eBC = eBC;
    if angs(k) == 5 || angs(k) == 20
        subplot(1,2,1 + (angs(k)==20));
        plot(tg, tA*180/pi, 'LineWidth', 1.5); hold on;
        plot(tg, tB*180/pi, '--', 'LineWidth', 1.2); plot(tg, tC*180/pi, ':', 'LineWidth', 1.5);
        grid on; xlim([0 2]); xlabel('t [s]'); ylabel('\theta [grados]');
        title(sprintf('\\theta_0 = %g grados', angs(k)));
        legend('no lineal, motor con L', 'no lineal, motor reducido', 'lineal', 'Location', 'best');
    end
end
exportgraphics(gcf, fullfile(dirImg, 'rev_lineal_vs_nolineal.png'), 'Resolution', 150);
close_system(mdl, 0);

%% 2) Lazo cerrado con sensores y estimador
mdl = 'balancin_lazo_cerrado'; load_system(fullfile(raiz,'modelos',mdl));
esc = {
 'S1 ideal: sin ruido, sin friccion',             0, 0, 0,   1;
 'S2 ruido de hoja de datos',                     1, 0, 0,   1;
 'S3 ruido + friccion de Coulomb de la caja',     1, 1, 0,   1;
 'S4 ruido + empujon 0,5 N x 50 ms en t = 1 s',   1, 0, 0.5, 1;
 'S5 ruido, cinematica del encoder del firmware', 1, 0, 0,   0};
fprintf('\n2) Lazo cerrado (theta0 = 5 grados, J_p y LQR provisorios)\n');
fprintf('   %-46s %-9s %-11s %-10s %-11s %-12s %-8s\n', 'escenario', 'max|th|', '|th| fin', 'max|v|', 'max|e_th|', 'max uso/mu', 'cae');
figure('Visible','off','Position',[0 0 900 650]);
for k = 1:size(esc,1)
    th0 = 5*pi/180; usar_ruido = esc{k,2}; usar_friccion = esc{k,3};
    F_emp = esc{k,4}; enc_suma_theta = esc{k,5};
    out = sim(mdl);
    th = rs(out.theta); the = rs(out.theta_est); v = rs(out.v); x = rs(out.x);
    uso = rs(out.uso_adherencia);
    fin = tg > 2.5;
    cae = max(abs(th)) > 30*pi/180;
    fprintf('   %-46s %-9.2f %-11.3f %-10.2f %-11.3f %-12.2f %-8s\n', esc{k,1}, ...
        max(abs(th))*180/pi, mean(abs(th(fin)))*180/pi, max(abs(v)), ...
        max(abs(the - th))*180/pi, max(abs(uso))/mu, mat2str(cae));
    fprintf('      x final = %.1f mm, max|x| = %.1f mm\n', 1e3*x(end), 1e3*max(abs(x)));
    if k == 2 || k == 4
        c = 1 + (k==4);
        subplot(3,2,c); plot(tg, th*180/pi, tg, the*180/pi, '--'); grid on;
        ylabel('\theta [grados]'); legend('real','estimado (Kalman)'); title(esc{k,1});
        subplot(3,2,c+2); plot(tg, 1e3*x); grid on; ylabel('x [mm]');
        subplot(3,2,c+4); plot(tg, v); grid on; ylabel('v [V]'); xlabel('t [s]');
    end
end
exportgraphics(gcf, fullfile(dirImg, 'rev_lazo_cerrado.png'), 'Resolution', 150);
close_system(mdl, 0);
% restaurar los valores por defecto
clear config_N; variables;

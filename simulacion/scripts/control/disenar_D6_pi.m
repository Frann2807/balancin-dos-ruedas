%% disenar_D6_pi.m - D6: PI discreto de velocidad de rueda, un PI por motor
% Diseno LINEAL sobre el modelo validado D1-D4 (+ carga D5), para N = 20 y
% N = 40. La verificacion no lineal (friccion, saturacion, PWM entero,
% encoder de 28 cuentas, anti-windup) se hace en Simulink con
% simular_D6_pi.m (banco_pi_N20/N40.slx).
%
% Planta por motor (entrada: tension media del driver; salida: omega de rueda):
%   L di/dt = V - R i - k_e w_m ;  J_t dw_m/dt = k_t i (- friccion)
%   J_t = J_m + J_caja + J_etapa/20^2 + (J_rueda + J_carga)/N^2
%   w_r = w_m/N
% Medicion (D4): w_hat_k = (theta_k - theta_{k-1})/Ts/N  (diferencia de cuentas)
% PI (forma del firmware, integral por Euler hacia adelante):
%   e_k = r_k - w_hat_k ;  v_k = Kp e_k + I_k ;  I_{k+1} = I_k + Ki Ts e_k
%   C(z) = Kp + Ki Ts/(z - 1)
% Diseno por cancelacion: el cero del PI cancela el polo mecanico de la
% planta con la rueda en el aire (Ti = Kp/Ki = T_m) y Kp fija la constante
% de tiempo deseada del lazo cerrado tau_d:  Kp K_w / T_m = 1/tau_d.
% Se barre tau_d y se elige el menor que cumple los requisitos (abajo) con
% la rueda en el aire Y con el carrito.
%
% Requisitos (se justifican en anexo):
%   R1 margen de fase >= 60 deg (sobrepico chico; robustez frente al retardo
%      de medio ciclo del estimador y del ZOH)
%   R2 margen de ganancia >= 10 dB
%   R3 ruido de cuantizacion en el PWM: Kp * (una cuenta por ciclo) <= 10 % de 255
% Correr desde la raiz:  addpath('simulacion/scripts/control'); disenar_D6_pi
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas');
diary(fullfile(dOut, 'D6_diseno_log.txt')); diary on
fprintf('\n===== D6: diseno del PI de velocidad (%s) =====\n', char(datetime('now')));
Ts = 0.005;          % [s] periodo del lazo del firmware (variable Ts = 5 ms por defecto)
V_nom = 7.5;         % [V] bateria tipica de los ensayos (7,45-7,61 V el 30/11)
tau_v = (6:1:40)*1e-3;
res = struct();
for Nc = [20 40]
    config_N = Nc; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
    R = mot.R_a + drv.R; q = 2*pi/enc.cuentas_rev;
    J0 = mot.J + caja20.J_in + etapa.J_in/20^2*(Nc == 40);
    cargas = {'aire', rueda.J; 'carrito', rueda.J + carga.J_carrito};
    for c = 1:2
        Jt = J0 + cargas{c, 2}/Nc^2;
        Pc{c} = tf(mot.k_t, conv([mot.L_a R], [Jt 0]) + [0 0 mot.k_t*mot.k_e]); %#ok<SAGROW> % w_m/V
        Tm(c) = Jt*R/(mot.k_t*mot.k_e); %#ok<SAGROW>
        Pth = c2d(Pc{c}*tf(1, [1 0]), Ts, 'zoh');               % theta_m/V, discreta
        Hz{c} = minreal(Pth*tf([1 -1], [Ts 0], Ts)/Nc, 1e-6);  %#ok<SAGROW> % w_hat_rueda/V
        Pz{c} = c2d(Pc{c}/Nc, Ts, 'zoh');                       %#ok<SAGROW> % w_rueda/V (muestreada)
    end
    Kw = 1/(mot.k_e*Nc);           % [rad/s de rueda por V]
    fprintf('\nN = %d: T_m aire %.1f ms, carrito %.1f ms (J_t +%.0f %%); K_w = %.2f rad/s/V\n', ...
        Nc, 1e3*Tm(1), 1e3*Tm(2), 100*(Tm(2)/Tm(1) - 1), Kw);
    fprintf('%7s %8s %8s | %6s %6s %6s %7s | %6s %6s %6s %7s | %6s\n', 'tau_d', 'Kp', 'Ki', ...
        'PM_a', 'GM_a', 'Mp_a', 'ts2_a', 'PM_c', 'GM_c', 'Mp_c', 'ts2_c', 'ruido');
    tab = [];
    for td = tau_v
        Ti = Tm(1); Kp = Tm(1)/(Kw*td); Ki = Kp/Ti;
        C = Kp + Ki*Ts*tf(1, [1 -1], Ts);
        fila = [td Kp Ki];
        for c = 1:2
            Lz = C*Hz{c};
            [Gm, Pm] = margin(Lz);
            % r -> w_rueda (real, muestreada): C Pw / (1 + C H)
            Ty = minreal(C*Pz{c}/(1 + C*Hz{c}), 1e-6);
            si = stepinfo(Ty, 'SettlingTimeThreshold', 0.02);
            fila = [fila Pm 20*log10(Gm) si.Overshoot si.SettlingTime]; %#ok<AGROW>
        end
        ruido = 100*Kp*(q/Ts/Nc)/V_nom;   % % del PWM por una cuenta de diferencia
        fila = [fila ruido]; %#ok<AGROW>
        tab = [tab; fila]; %#ok<AGROW>
        fprintf('%5.0f ms %8.4f %8.3f | %6.1f %6.1f %6.1f %5.0f ms | %6.1f %6.1f %6.1f %5.0f ms | %5.1f %%\n', ...
            1e3*td, Kp, Ki, fila(4), fila(5), fila(6), 1e3*fila(7), fila(8), fila(9), fila(10), 1e3*fila(11), ruido);
    end
    ok = tab(:,4) >= 60 & tab(:,8) >= 60 & tab(:,5) >= 10 & tab(:,9) >= 10 & tab(:,12) <= 10;
    i = find(ok, 1);
    if isempty(i), error('Ningun tau_d cumple los requisitos con N = %d', Nc); end
    td = tab(i, 1);
    Kp = round(tab(i, 2), 3, 'significant'); Ki = round(tab(i, 3), 3, 'significant');
    fprintf('N = %d: elegido tau_d = %.0f ms -> Kp = %.4g V/(rad/s), Ki = %.4g V/rad (Ti = %.1f ms)\n', ...
        Nc, 1e3*td, Kp, Ki, 1e3*Kp/Ki);
    fprintf('        en PWM (V_bat %.1f V): Kp = %.3g PWM/(rad/s), Ki = %.3g PWM/rad\n', V_nom, Kp*255/V_nom, Ki*255/V_nom);
    res.(sprintf('N%d', Nc)) = struct('Ts', Ts, 'Kp', Kp, 'Ki', Ki, 'tau_d', td, 'Tm', Tm, ...
        'tabla', tab, 'Kw', Kw, 'H', {Hz}, 'Pw', {Pz});
end
save(fullfile(dOut, 'D6_diseno.mat'), 'res', 'tau_v');

%% figura: barrido y respuesta lineal al escalon
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 17 14]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('D6: diseno del PI de velocidad (lineal, Ts = %.0f ms)', 1e3*Ts));
for Nc = [20 40]
    r = res.(sprintf('N%d', Nc)); tb = r.tabla;
    ax = nexttile; plot(1e3*tb(:,1), tb(:,4), 'b-', 1e3*tb(:,1), tb(:,8), 'b--'); hold on;
    yyaxis right; plot(1e3*tb(:,1), tb(:,6), 'r-', 1e3*tb(:,1), tb(:,10), 'r--'); ylabel('sobrepico [%] (rojo)');
    ax.YAxis(2).Color = 'r';
    yyaxis left; ylabel('margen de fase [deg] (azul)'); ax.YAxis(1).Color = 'b'; yline(60, 'b:'); xline(1e3*r.tau_d, 'k:');
    xlabel('\tau_d [ms]'); grid on; title(sprintf('N = %d (continuo: aire; trazos: carrito)', Nc));
    nexttile; hold on; hs = gobjects(1, 2); cl = lines(2);
    for c = 1:2
        C = r.Kp + r.Ki*Ts*tf(1, [1 -1], Ts);
        Ty = minreal(C*r.Pw{c}/(1 + C*r.H{c}), 1e-6);
        [y, t] = step(Ty, 0.3); hs(c) = stairs(1e3*t, y, 'Color', cl(c, :));
    end
    grid on; xlabel('t [ms]'); ylabel('\omega_r / r'); legend(hs, {'rueda en el aire', 'carrito'}, 'Location', 'southeast');
    title(sprintf('N = %d: K_p = %.3g, K_i = %.3g (\\tau_d = %.0f ms)', Nc, r.Kp, r.Ki, 1e3*r.tau_d));
end
exportgraphics(f, fullfile(dOut, 'fig_D6_diseno.png'));
close(f);
diary off

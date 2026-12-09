%% verificar_D9.m - Control del balancin (D9): diseno lineal y verificacion no lineal
% Disena (disenar_D9) el LQR directo, el PD de angulo + PD de posicion y la
% cascada sobre el PI de D6, para N = 20 y N = 40, y los verifica en
% balancin.slx (planta D1-D7 con friccion, zona muerta, juego medido; encoder
% D4; IMU y estimador D8) con el control "como el firmware" (control_D9_paso).
% Escenarios (objetivos provisorios, anexo):
%   E1  recuperacion desde 5 grados quieto, 15 s (regimen: ultimos 8 s)
%   E2  empujon chico: 5 mN s en el CM (0,1 N durante 50 ms) desde la vertical
%   E3  empujon maximo que se recupera (biseccion) y angulo inicial maximo
%   E4  ciclos limite: juego 0 / medido / doble, amplitud y periodo
%   E5  robustez: J_p +-20 %, V_bat real 6,5 y 8,4 V (el firmware cree 7,61),
%       sesgo residual del giro -3,2 dps, rk = 5
% Estimacion: 'fw' (Kalman del firmware, rk = 0,2 guardado en el robot) y
% 'obs' (observador de D8 sin acelerometro, encoder + giro).
% Salidas: simulacion/datos/D9/procesado/ (D9_log.txt, D9_resultado.mat, figuras).
% Tarda ~30 min.
%   cd simulacion; addpath('scripts','scripts/control','scripts/validacion');
%   construir_balancin; verificar_D9
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(fullfile(raiz, 'scripts'), aqui, fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirOut = fullfile(raiz, 'datos', 'D9', 'procesado');
if ~isfolder(dirOut), mkdir(dirOut); end
if ~exist('rapido', 'var'), rapido = false; end
logf = fopen(fullfile(dirOut, 'D9_log.txt'), 'w');
P = @(varargin) fprintf_doble(logf, varargin{:});
deg = pi/180;
cfgs = [20 40]; tipos = {'lqr', 'pd', 'cas'}; ests = {'fw', 'obs'};
nomT = struct('lqr', 'LQR directo', 'pd', 'PD + posicion', 'cas', 'Cascada (PI D6)');
P('D9 - control del balancin. %s\n\n', datestr(now));
R = struct();

%% 1) Diseno lineal
for cfg = cfgs
    D = disenar_D9(cfg);
    R.(sprintf('D%d', cfg)) = D;
    P('==== N = %d: polo inestable %.2f rad/s; cero de fase no minima de x/v %.2f rad/s\n', cfg, D.p_inest, ...
        max(real(tzero(ss(D.A_c, D.B_c, [1 0 0 0], 0)))));
    P('Q = diag(1/s_max^2), s_max = [%.3g m, %.3g m/s, %.3g grados, %.3g rad/s]; R = 1/v_max^2, v_max = %.2f V\n', ...
        D.op.s_max(1), D.op.s_max(2), D.op.s_max(3)/deg, D.op.s_max(4), D.op.v_max);
    P('  LQR  K = %s [V por m, m/s, rad, rad/s]; polos de lazo cerrado (s): %s\n', mat2str(D.K_lqr, 4), mat2str(D.polos_lqr.', 3));
    P('       firmware (modo 0, uF en N): k1..k4 = %s (V por N de uF: %.4f)\n', mat2str(D.firmware.k, 4), D.firmware.V_por_N);
    P('       el mismo LQR en continuo: %s\n', mat2str(D.K_lqr_cont, 4));
    P('  PD   angulo: Kth = %.3f V/rad, Kw = %.4f V/(rad/s) (cruce %g rad/s, MF %g); polos del lazo de angulo solo: %s\n', ...
        D.pd.Kth, D.pd.Kw, D.op.pd.wc_in, D.op.pd.mf_in, mat2str(D.pd.polos_in.', 3));
    P('       posicion: Kx = %.4f rad/m, Kv = %.4f rad/(m/s) (cruce %g rad/s, MF %g)\n', D.pd.Kx, D.pd.Kv, D.op.pd.wc_out, D.op.pd.mf_out);
    P('       como realimentacion de estado: K = %s; polos: %s\n', mat2str(D.K_pd, 4), mat2str(D.polos_pd.', 3));
    P('  Cas  PI de D6: Kp = %.3f, Ki = %.2f. Ko (rad/s de rueda por m, m/s, rad, rad/s):\n', D.Kp, D.Ki);
    P('       con el lazo interno ideal: %s (sobre el PI real: J = %.2f)\n', mat2str(D.cas.Ko_ideal, 4), D.cas.J_ideal);
    P('       sobre el lazo interno cerrado: %s (J = %.2f; LQR directo J = %.2f; PD J = %.2f)\n', mat2str(D.cas.Ko, 4), D.cas.J, D.J_lqr, D.J_pd);
    P('       polos: %s\n', mat2str(D.cas.polos.', 3));
    P('  Margenes con el lazo abierto en la tension (ganancia: factor admisible hacia abajo y hacia arriba)\n');
    P('    %-34s %-8s %-14s %-12s %-9s\n', 'caso', 'estable', 'ganancia', 'fase [grad]', 'retardo');
    mm = {'m_lqr', 'LQR, estado medido'; 'm_lqr_obs0', 'LQR + observador (enc + giro)'; 'm_lqr_obs1', 'LQR + observador con acel';
          'm_lqr_fw02', 'LQR + Kalman fw rk 0,2'; 'm_lqr_fw5', 'LQR + Kalman fw rk 5';
          'm_pd', 'PD, estado medido'; 'm_pd_obs0', 'PD + observador'; 'm_pd_fw02', 'PD + Kalman fw rk 0,2'; 'm_pd_fw5', 'PD + Kalman fw rk 5';
          'm_cas', 'Cascada, estado medido'; 'm_cas_ideal', 'Cascada (Ko ideal), medido'; 'm_cas_obs0', 'Cascada + observador';
          'm_cas_fw02', 'Cascada + Kalman fw rk 0,2'; 'm_cas_fw5', 'Cascada + Kalman fw rk 5'};
    for k = 1:size(mm, 1)
        m = D.(mm{k,1});
        if m.estable
            P('    %-34s %-8s %.2f a %-8.2f %-12.1f %.1f ms\n', mm{k,2}, 'si', m.gm_bajo, m.gm_alto, m.mf, 1e3*m.dm);
        else
            P('    %-34s %-8s\n', mm{k,2}, 'NO');
        end
    end
    P('  Lineal (estado medido, sin saturar), 5 grados quieto: pico de tension / x / establecimiento de x al 5 %%\n');
    for t = tipos
        nm = struct('lqr', 'th0', 'pd', 'th0_pd', 'cas', 'th0_cas'); r = D.lin.(nm.(t{1}));
        P('    %-16s %.2f V   %.1f mm   %.2f s\n', nomT.(t{1}), r.v_pico, 1e3*r.x_pico, r.ts_x);
    end
    P('  Empujon que satura el PWM (lineal): LQR %.1f, PD %.1f, cascada %.1f mN s (theta_d inicial %.0f grados/s por 10 mN s)\n', ...
        1e3*D.lin.P_sat_lqr, 1e3*D.lin.P_sat_pd, 1e3*D.lin.P_sat_cas, 0.01*D.lin.thd_por_Ns/deg);
    P('  Una cuenta del encoder por ciclo: x_d %.4f m/s -> tension LQR %.2f V, PD %.2f V; PI %.2f V\n\n', ...
        D.q_xd, D.ruido_v_lqr, D.ruido_v_pd, D.ruido_v_cas);
end

%% 1b) Consistencia: la simulacion no lineal "ideal" (sin friccion, sin juego,
% sin ruido de la IMU) con el observador tiene que dar la respuesta lineal del
% diseno. Prueba los signos, las conversiones (V -> PWM -> V) y el bloque.
P('==== Consistencia: planta sin friccion ni juego, IMU sin ruido, observador, 5 grados; contra el lineal\n');
for cfg = cfgs
    D = R.(sprintf('D%d', cfg));
    config_N = cfg; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
    m0 = mot; m0.tau_c = 0; m0.tau_s = 0; c0 = caja20; c0.tau_c = 0; c0.tau_s = 0; i0 = imu; i0.ruido = 0;
    for t = tipos
        o = simular_D9(D, t{1}, 'obs', struct('t_fin', 3, 'mot', m0, 'caja20', c0, 'juego_L', 0, 'juego_R', 0, 'imu', i0));
        nm = struct('lqr', 'th0', 'pd', 'th0_pd', 'cas', 'th0_cas'); rl = D.lin.(nm.(t{1}));
        k = rl.t <= 3; tk = rl.t(k); tk = tk(:);
        th = interp1(o.theta.t, o.theta.y(:), tk, 'previous', 'extrap');
        x = o.V.r_w*(interp1(o.alpha.t, o.alpha.y(:), tk, 'previous', 'extrap') + th);
        thl = rl.s(3,k).'; xl = rl.s(1,k).';
        P('  N = %d %-16s RMS(theta - lineal) = %.3f grados (pico %.1f); RMS(x - lineal) = %.2f mm (pico %.1f)\n', cfg, nomT.(t{1}), ...
            sqrt(mean((th - thl).^2))/deg, max(abs(thl))/deg, 1e3*sqrt(mean((x - xl).^2)), 1e3*max(abs(xl)));
    end
end
P('\n');

%% 2) E1: recuperacion desde 5 grados (y E4 con el juego medido)
P('==== E1: 5 grados quieto, juego medido, 15 s (regimen: ultimos 8 s)\n');
P('%-3s %-16s %-4s | %-4s %6s %6s %6s %6s %5s | %6s %6s %6s %6s %6s %6s %6s\n', 'N', 'control', 'est', 'cae', 'thmax', 'ts1', 'xmax', 'pwmax', 'sat', ...
    'th_amp', 'th_rms', 'x_amp', 'x_med', 'T_th', 'T_x', 'pwmstd');
E1 = struct();
for cfg = cfgs
    D = R.(sprintf('D%d', cfg));
    for t = tipos
        for e = ests
            o = simular_D9(D, t{1}, e{1}, struct('t_fin', 15));
            m = metricas_D9(o, 8);
            E1.(sprintf('N%d_%s_%s', cfg, t{1}, e{1})) = struct('m', m, 'o', recorte(o));
            P('%-3d %-16s %-4s | %s\n', cfg, nomT.(t{1}), e{1}, fila(m));
        end
    end
end
R.E1 = E1;

%% 3) E4: ciclos limite con juego 0, medido y doble (observador; y fw para el LQR)
P('\n==== E4: ciclos limite (5 grados quieto, 15 s, regimen ultimos 8 s)\n');
P('%-3s %-16s %-4s %-7s | %6s %6s %6s %6s %6s %6s %6s\n', 'N', 'control', 'est', 'juego', 'th_amp', 'th_rms', 'x_amp', 'x_med', 'T_th', 'T_x', 'pwmstd');
E4 = struct();
for cfg = cfgs
    D = R.(sprintf('D%d', cfg));
    config_N = cfg; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
    jL = juego_L; jR = juego_R;
    for t = tipos
        for e = ests
            for jg = [0 2]
                c = struct('t_fin', 15, 'juego_L', jg*jL, 'juego_R', jg*jR);
                o = simular_D9(D, t{1}, e{1}, c);
                m = metricas_D9(o, 8);
                E4.(sprintf('N%d_%s_%s_j%d', cfg, t{1}, e{1}, jg)) = struct('m', m, 'o', recorte(o));
                P('%-3d %-16s %-4s %-7s | %s\n', cfg, nomT.(t{1}), e{1}, sprintf('x%d', jg), fila_reg(m));
            end
            m = E1.(sprintf('N%d_%s_%s', cfg, t{1}, e{1})).m;
            P('%-3d %-16s %-4s %-7s | %s\n', cfg, nomT.(t{1}), e{1}, 'medido', fila_reg(m));
        end
    end
end
R.E4 = E4;

%% 4) E2: empujon chico (5 mN s) desde la vertical, juego medido
P_chico = 5e-3; dt_emp = 0.05; t_emp = 2;
P('\n==== E2: empujon de %.0f mN s en el CM (%.2f N durante %.0f ms, en t = %g s), desde la vertical, juego medido\n', ...
    1e3*P_chico, P_chico/dt_emp, 1e3*dt_emp, t_emp);
P('%-3s %-16s %-4s | %-4s %6s %6s %6s %5s | %6s\n', 'N', 'control', 'est', 'cae', 'thmax', 'xmax', 'pwmax', 'sat', 'x_fin');
E2 = struct();
for cfg = cfgs
    D = R.(sprintf('D%d', cfg));
    for t = tipos
        for e = ests
            c = struct('t_fin', 8, 'th0', 0, 'ent_emp', [0 0; t_emp P_chico/dt_emp; t_emp+dt_emp 0]);
            o = simular_D9(D, t{1}, e{1}, c);
            m = metricas_D9(o, 2);
            E2.(sprintf('N%d_%s_%s', cfg, t{1}, e{1})) = struct('m', m, 'o', recorte(o));
            P('%-3d %-16s %-4s | %-4d %6.2f %6.1f %6.0f %5.3f | %6.1f\n', cfg, nomT.(t{1}), e{1}, m.cae, m.th_max, m.x_max, m.pwm_max, m.sat, m.x_med);
        end
    end
end
R.E2 = E2;

%% 5) E3: empujon maximo y angulo inicial maximo (biseccion; observador y fw)
P('\n==== E3: limites (biseccion, 6 pasos; juego medido)\n');
P('%-3s %-16s %-4s | %-22s | %-22s\n', 'N', 'control', 'est', 'empujon max [mN s]', 'angulo inicial max [grados]');
E3 = struct();
for cfg = cfgs
    D = R.(sprintf('D%d', cfg));
    for t = tipos
        for e = ests
            se_recupera = @(Pimp) ~metricas_D9(simular_D9(D, t{1}, e{1}, struct('t_fin', 4, 'th0', 0, ...
                'ent_emp', [0 0; 1 Pimp/dt_emp; 1+dt_emp 0])), 1).cae;
            Pmax = biseccion(se_recupera, 0, 0.08, 6);
            se_recupera_th = @(th) ~metricas_D9(simular_D9(D, t{1}, e{1}, struct('t_fin', 3, 'th0', th)), 1).cae;
            thmax = biseccion(se_recupera_th, 0, 30*deg, 6);
            E3.(sprintf('N%d_%s_%s', cfg, t{1}, e{1})) = [Pmax, thmax];
            P('%-3d %-16s %-4s | %-22s | %-22s\n', cfg, nomT.(t{1}), e{1}, sprintf('%.1f', 1e3*Pmax), sprintf('%.1f', thmax/deg));
        end
    end
end
R.E3 = E3;

%% 6) E5: robustez (observador; y el estimador del firmware con rk = 0,2 y 5 para el LQR)
P('\n==== E5: robustez (5 grados quieto, juego medido, 10 s; regimen ultimos 5 s)\n');
P('%-3s %-16s %-4s %-22s | %s\n', 'N', 'control', 'est', 'caso', 'cae thmax ts1 xmax pwmax sat | th_amp th_rms x_amp x_med T_th T_x pwmstd');
E5 = struct();
for cfg = cfgs
    D = R.(sprintf('D%d', cfg));
    config_N = cfg; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
    casos = {'J_p -20 %', struct('J_p', 0.8*J_p);
             'J_p +20 %', struct('J_p', 1.2*J_p);
             'V_bat 6,5 V (fw 7,61)', struct('drv', setfield(drv, 'V_bat', 6.5));
             'V_bat 8,4 V (fw 7,61)', struct('drv', setfield(drv, 'V_bat', 8.4));
             'sesgo giro -3,2 dps', struct('imu', setfield(setfield(imu, 'b_res', -3.2), 'sig_a', D.op.sig_a));
             'offset acel +3,7 (sin corregir)', struct('kal', setfield(kal, 'offTilt', -3.7*deg), 'th_ini_err', 3.7*deg);
             'offset acel -3,7 (sin corregir)', struct('kal', setfield(kal, 'offTilt', 3.7*deg), 'th_ini_err', -3.7*deg);
             'offset acel +5,7 (3,7 + 2)', struct('kal', setfield(kal, 'offTilt', -5.7*deg), 'th_ini_err', 5.7*deg);
             'offset residual +2 (corregido)', struct('kal', setfield(kal, 'offTilt', -2*deg), 'th_ini_err', 2*deg)};
    % offset del acelerometro: E2 colgado sobre la parte redonda del eje (2/12) da 3,7 grados con la
    % calibracion guardada; el signo en thetaP depende de invang (no verificado): se prueban los dos.
    % En la simulacion la IMU esta alineada; thetaP = angulo del Kalman - offTilt, asi que offTilt = -d
    % hace que el estimador marque theta + d. El observador sin acel solo arranca con ese error.
    for t = tipos
        for e = [ests, {'fw5'}]
            if strcmp(e{1}, 'fw5') && ~strcmp(t{1}, 'lqr'), continue; end
            for k = 1:size(casos, 1)
                c = casos{k,2}; c.t_fin = 10;
                o = simular_D9(D, t{1}, e{1}, c);
                m = metricas_D9(o, 5);
                E5.(sprintf('N%d_%s_%s_%d', cfg, t{1}, e{1}, k)) = m;
                P('%-3d %-16s %-4s %-22s | %s\n', cfg, nomT.(t{1}), e{1}, casos{k,1}, fila(m));
            end
        end
    end
end
R.E5 = E5;

%% 7) Tabla para G0: N = 20 frente a N = 40 (observador; juego medido salvo indicacion)
P('\n==== Tabla G0: N = 20 frente a N = 40\n');
D20 = R.D20; D40 = R.D40;
P('%-58s %-18s %-18s\n', '', 'N = 20', 'N = 40');
P('%-58s %-18.2f %-18.2f\n', 'Polo inestable [rad/s]', D20.p_inest, D40.p_inest);
P('%-58s %-18s %-18s\n', 'Juego a la rueda (L / R) [grados]', '2,8 / 2,8', '3,9 / 15,6');
for t = tipos
    mm = {'', 'estado medido'; '_obs0', 'observador'};
    for k = 1:2
        a = D20.(['m_' t{1} mm{k,1}]); b = D40.(['m_' t{1} mm{k,1}]);
        P('%-58s %-18s %-18s\n', sprintf('%s, margenes (%s): gan./fase/ret.', nomT.(t{1}), mm{k,2}), est_txt(a), est_txt(b));
    end
    a = D20.(['m_' t{1} '_fw02']); b = D40.(['m_' t{1} '_fw02']);
    P('%-58s %-18s %-18s\n', sprintf('%s, con el Kalman del firmware (rk 0,2)', nomT.(t{1})), est_txt(a), est_txt(b));
end
for t = tipos
    a = R.E1.(sprintf('N20_%s_obs', t{1})).m; b = R.E1.(sprintf('N40_%s_obs', t{1})).m;
    P('%-58s %-18s %-18s\n', sprintf('%s, 5 grados: PWM pico / x pico [mm]', nomT.(t{1})), ...
        sprintf('%.0f / %.0f', a.pwm_max, a.x_max), sprintf('%.0f / %.0f', b.pwm_max, b.x_max));
    a = R.E3.(sprintf('N20_%s_obs', t{1})); b = R.E3.(sprintf('N40_%s_obs', t{1}));
    P('%-58s %-18s %-18s\n', sprintf('%s, empujon max [mN s] / angulo max [grados]', nomT.(t{1})), ...
        sprintf('%.1f / %.1f', 1e3*a(1), a(2)/deg), sprintf('%.1f / %.1f', 1e3*b(1), b(2)/deg));
    a0 = R.E4.(sprintf('N20_%s_obs_j0', t{1})).m; a1 = R.E1.(sprintf('N20_%s_obs', t{1})).m; a2 = R.E4.(sprintf('N20_%s_obs_j2', t{1})).m;
    b0 = R.E4.(sprintf('N40_%s_obs_j0', t{1})).m; b1 = R.E1.(sprintf('N40_%s_obs', t{1})).m; b2 = R.E4.(sprintf('N40_%s_obs_j2', t{1})).m;
    P('%-58s %-18s %-18s\n', sprintf('%s, ciclo theta [grados]: juego 0 / medido / doble', nomT.(t{1})), ...
        sprintf('%.2f/%.2f/%.2f', a0.th_amp, a1.th_amp, a2.th_amp), sprintf('%.2f/%.2f/%.2f', b0.th_amp, b1.th_amp, b2.th_amp));
    P('%-58s %-18s %-18s\n', sprintf('%s, ciclo x [mm]: juego 0 / medido / doble', nomT.(t{1})), ...
        sprintf('%.0f/%.0f/%.0f', a0.x_amp, a1.x_amp, a2.x_amp), sprintf('%.0f/%.0f/%.0f', b0.x_amp, b1.x_amp, b2.x_amp));
    P('%-58s %-18s %-18s\n', sprintf('%s, desvio del PWM en regimen (juego medido)', nomT.(t{1})), ...
        sprintf('%.0f', a1.pwm_std), sprintf('%.0f', b1.pwm_std));
    a = [R.E5.(sprintf('N20_%s_obs_1', t{1})).th_amp, R.E5.(sprintf('N20_%s_obs_2', t{1})).th_amp];
    b = [R.E5.(sprintf('N40_%s_obs_1', t{1})).th_amp, R.E5.(sprintf('N40_%s_obs_2', t{1})).th_amp];
    P('%-58s %-18s %-18s\n', sprintf('%s, ciclo theta con J_p -20 / +20 %% [grados]', nomT.(t{1})), ...
        sprintf('%.2f / %.2f', a), sprintf('%.2f / %.2f', b));
end

save(fullfile(dirOut, 'D9_resultado.mat'), 'R', '-v7.3');
fclose(logf);
fig_D9(R, dirOut);
fprintf('Listo: %s\n', dirOut);

%% ===================== auxiliares =====================
function fprintf_doble(f, varargin)
fprintf(varargin{:}); fprintf(f, varargin{:});
end

function s = fila(m)
s = sprintf('%-4d %6.2f %6.2f %6.1f %6.0f %5.3f | %s', m.cae, min(m.th_max, 99), m.ts_th1, min(m.x_max, 999), m.pwm_max, m.sat, fila_reg(m));
end

function s = fila_reg(m)
s = sprintf('%6.2f %6.2f %6.1f %6.1f %6.2f %6.2f %6.1f', m.th_amp, m.th_rms, m.x_amp, m.x_med, m.per_th, m.per_x, m.pwm_std);
end

function s = est_txt(m)
if m.estable, s = sprintf('%.2f-%.1f/%.0f/%.0fms', m.gm_bajo, m.gm_alto, m.mf, 1e3*m.dm); else, s = 'INESTABLE'; end
end

function x = biseccion(ok, a, b, n)
% mayor valor en [a, b] con ok(valor) verdadero, suponiendo ok(a) verdadero
if ok(b), x = b; return; end
for k = 1:n
    c = (a + b)/2;
    if ok(c), a = c; else, b = c; end
end
x = a;
end

function r = recorte(o)
% guarda solo lo necesario para las figuras (1 kHz)
t = (0:1e-3:o.V.t_fin)';
f = @(s) interp1(s.t, s.y, t, 'previous', 'extrap');
r.t = t; r.theta = f(o.theta); r.alpha = f(o.alpha); r.pwm = f(o.pwm);
r.ctrl = f(o.ctrl); r.est_theta = f(o.est_theta); r.r_w = o.V.r_w;
r.DeltaL = f(o.Delta_L); r.DeltaR = f(o.Delta_R);
end

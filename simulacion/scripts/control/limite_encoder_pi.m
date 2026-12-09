%% limite_encoder_pi.m - D6: que limita la velocidad del lazo PI de velocidad
% Barrido de la velocidad pedida al lazo (tau_d) para Ts = 5, 2 y 1 ms, con
% N = 20 y N = 40, y tres encoders en el MISMO banco no lineal de D6
% (banco_pi_N20/N40.slx via simular_pi.m, sin cambiar nada validado):
%   - real:  28 cuentas por vuelta del motor (diferencia de cuentas por ciclo,
%            como el firmware)
%   - 4x:    112 cuentas (misma estimacion)
%   - ideal: 28e4 cuentas (velocidad practicamente continua, pero con el
%            mismo estimador de diferencia: conserva el atraso de Ts/2)
% Asi se separa lo que limita la cuantizacion (real vs ideal) de lo que
% limitan el muestreo y el atraso (el ideal, y el lineal) y la saturacion.
% Diseno como D6: Ti = T_m (rueda en el aire, cancelacion), Kp = T_m/(K_w tau_d).
%
% Metricas por caso:
%   lineales (diseno discreto con el atraso del estimador): margen de fase y
%     de ganancia, sobrepico, tau63 lineal, estabilidad
%   no lineales (banco): en regimen (r = 30 y 45 rad/s con N = 20; la mitad
%     con N = 40): desvio y pico del PWM, fraccion saturada, desvio de la
%     velocidad real de la rueda; en el escalon 30 -> 45 (15 rad/s, el de
%     M8): tau63 y subida 10-90 % de la velocidad real, sobrepico
% Ademas: carga del balancin (inercia efectiva del cuerpo libre, del
% modelo acoplado de variables.m) a Ts = 5 ms con el encoder real, y la
% fase que el lazo interno cerrado agrega a 10-40 rad/s (cascada).
%
% Salidas: datos/T3/procesado/capas/limite_encoder/ (log, .mat, figuras).
% Correr desde simulacion/:
%   addpath('scripts/control'); limite_encoder_pi            (~10-20 min)
%   rapido = true; limite_encoder_pi                         (prueba, pocos casos)
if ~exist('rapido', 'var'), rapido = false; end
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui, fullfile(raiz, 'scripts', 'validacion'));
dOut = fullfile(raiz, 'datos', 'T3', 'procesado', 'capas', 'limite_encoder');
if ~exist(dOut, 'dir'), mkdir(dOut); end
sufijo = ''; if rapido, sufijo = '_prueba'; end
flog = fullfile(dOut, ['limite_log' sufijo '.txt']); if isfile(flog), delete(flog); end
diary(flog); diary on
fprintf('\n===== D6: limite del PI por la resolucion del encoder (%s) =====\n', char(datetime('now')));

V = 7.5;                                   % [V] bateria (y vBat del firmware), como D6
Ts_v  = [5 2 1]*1e-3;
tau_v = [40 30 20 15 10 7 5 4 3 2]*1e-3;
enc_n = {'real', '4x', 'ideal'}; enc_c = [28 112 28e4];
N_v = [20 40];
if rapido, Ts_v = 5e-3; tau_v = [10 5]*1e-3; N_v = 20; end
w_cas = [10 20 30 40];                     % [rad/s] cruce posible del lazo externo

R = struct(); tic
for Nc = N_v
    config_N = Nc; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
    q = 2*pi/enc.cuentas_rev;
    Rm = mot.R_a + drv.R;
    J0 = mot.J + caja20.J_in + etapa.J_in/20^2*(Nc == 40);
    Kw = 1/(mot.k_e*Nc);
    Tm = (J0 + rueda.J/Nc^2)*Rm/(mot.k_t*mot.k_e);
    % carga del balancin: inercia efectiva de la coordenada relativa
    % alpha = x/r_w - theta con el cuerpo libre (sin gravedad ni fem: vale
    % por encima del polo inestable), de M0 del modelo acoplado. Por motor,
    % sin rotor ni rueda (eso ya esta en el banco).
    Ge = [1/r_w; -1];
    J_eff = 1/(Ge'*(M0\Ge));                       % dos motores, a la rueda
    J_bal = J_eff/2 - J_alpha/2 - J_w/2;
    fprintf('\nN = %d: T_m aire %.1f ms; K_w %.2f rad/s/V; 1 cuenta/ciclo a Ts = 5 ms = %.2f rad/s de rueda\n', ...
        Nc, 1e3*Tm, Kw, q/5e-3/Nc);
    fprintf('  carga por motor a la rueda: carrito %.3g kg m2, balancin (cuerpo libre) %.3g kg m2 (%.0f %% del carrito)\n', ...
        carga.J_carrito, J_bal, 100*J_bal/carga.J_carrito);
    cargas = {'aire', 0; 'balancin', J_bal; 'carrito', carga.J_carrito};
    % constante de la ondulacion del PWM: dPWM = Kp*q/(Ts N)*255/V = cte/(tau_d Ts)
    cte = Tm*mot.k_e*q*255/V;
    fprintf('  analitico: 1 cuenta de diferencia mueve el PWM %.3g/(tau_d Ts) [s^2] (independiente de N)\n', cte);
    ref = [0 0; 0.05 30; 0.6 45; 1.1 45]; ref(:, 2) = ref(:, 2)*20/Nc;   % mismas velocidades del motor
    T = table();
    for Ts = Ts_v
        for c = 1:3, Lin{c} = planta_lineal(mot, J0, rueda.J + cargas{c, 2}, Nc, Rm, Ts); end %#ok<SAGROW>
        for td = tau_v
            Kp = Tm/(Kw*td); Ki = Kp/Tm;
            C = Kp + Ki*Ts*tf(1, [1 -1], Ts);
            % --- lineal (aire), igual para los tres encoders ---
            li = lineal(C, Lin{1}, Ts);
            dpwm = cte/(td*Ts);                 % PWM por cuenta (analitico)
            % --- cascada: lazo interno cerrado, aire y balancin ---
            fas = NaN(2, numel(w_cas)); mag = fas;
            for c = 1:2
                Ty = minreal(C*Lin{c}.Pz/(1 + C*Lin{c}.Hz), 1e-6);
                if isstable(Ty)
                    h = squeeze(freqresp(Ty, w_cas));
                    fas(c, :) = rad2deg(unwrap(angle(h)))'; mag(c, :) = abs(h)';
                end
            end
            lb = lineal(C, Lin{2}, Ts);
            % --- no lineal: tres encoders en el aire ---
            for e = 1:3
                par = struct('V_bat', V, 'pi_vel', struct('Kp', Kp, 'Ki', Ki, 'Ts', Ts), ...
                    'enc', struct('cuentas_rev', enc_c(e)));
                m = correr(Nc, ref, par);
                T = [T; fila(Nc, Ts, td, Kp, Ki, enc_n{e}, 'aire', li, dpwm, m, fas(1,:), mag(1,:))]; %#ok<AGROW>
            end
            % --- balancin (carga efectiva), encoder real, solo Ts = 5 ms ---
            if Ts == 5e-3
                par = struct('V_bat', V, 'pi_vel', struct('Kp', Kp, 'Ki', Ki, 'Ts', Ts), ...
                    'carga', struct('J', J_bal));
                m = correr(Nc, ref, par);
                T = [T; fila(Nc, Ts, td, Kp, Ki, 'real', 'balancin', lb, dpwm, m, fas(2,:), mag(2,:))]; %#ok<AGROW>
            end
            fprintf('  N%d Ts %g ms tau_d %2g ms listo (%.0f s)\n', Nc, 1e3*Ts, 1e3*td, toc);
        end
    end
    R.(sprintf('N%d', Nc)) = struct('T', T, 'Tm', Tm, 'Kw', Kw, 'cte', cte, 'J_bal', J_bal, ...
        'J_carrito', carga.J_carrito, 'q', q);
end
save(fullfile(dOut, ['limite_resultado' sufijo '.mat']), 'R', 'Ts_v', 'tau_v', 'enc_n', 'V', 'w_cas');

%% tablas en el log
for Nc = N_v
    T = R.(sprintf('N%d', Nc)).T;
    for Ts = Ts_v
        fprintf('\n=== N = %d, Ts = %g ms (aire). PM/GM/Mp_lin/tau63_lin: lineal; resto: banco ===\n', Nc, 1e3*Ts);
        fprintf('%6s %6s | %5s %5s %5s %6s %4s | %4s | %6s %6s %6s %6s %7s %6s %6s %6s\n', 'tau_d', 'Kp', ...
            'PM', 'GM', 'Mplin', 'tau63L', 'est', 'dPWM', 'enc', 'sPWM', 'pPWM', 'sat%', 'sw_r', 'tau63', 'tr', 'Mp');
        for td = tau_v
            for e = 1:3
                x = T(T.Ts == Ts & T.tau_d == td & strcmp(T.enc, enc_n{e}) & strcmp(T.carga, 'aire'), :);
                if isempty(x), continue; end
                fprintf('%4.0f ms %6.3f | %5.1f %5.1f %5.1f %4.1f ms %4d | %4.0f | %6s %6.1f %6.0f %6.1f %7.3f %4.1f ms %4.1f ms %5.1f\n', ...
                    1e3*td, x.Kp, x.PM, x.GM, x.Mp_lin, 1e3*x.tau63_lin, x.estable, x.dpwm, x.enc{1}, ...
                    x.pwm_std, x.pwm_pico, 100*x.sat_reg, x.w_std, 1e3*x.tau63, 1e3*x.tr, x.Mp);
            end
        end
    end
    x = T(strcmp(T.carga, 'balancin'), :);
    if ~isempty(x)
        fprintf('\n=== N = %d, Ts = 5 ms, carga del BALANCIN (cuerpo libre), encoder real ===\n', Nc);
        fprintf('%6s | %5s %5s %5s %6s | %6s %6s %7s %6s %6s | fase del lazo interno a %s rad/s [deg]\n', ...
            'tau_d', 'PM', 'GM', 'Mplin', 'tau63L', 'sPWM', 'pPWM', 'sw_r', 'tau63', 'Mp', mat2str(w_cas));
        for i = 1:height(x)
            fprintf('%4.0f ms | %5.1f %5.1f %5.1f %4.1f ms | %6.1f %6.0f %7.3f %4.1f ms %5.1f | %s\n', 1e3*x.tau_d(i), ...
                x.PM(i), x.GM(i), x.Mp_lin(i), 1e3*x.tau63_lin(i), x.pwm_std(i), x.pwm_pico(i), x.w_std(i), ...
                1e3*x.tau63(i), x.Mp(i), sprintf('%6.1f', x.fase(i, :)));
        end
        xa = T(strcmp(T.carga, 'aire') & T.Ts == 5e-3 & strcmp(T.enc, 'real'), :);
        fprintf('  (en el aire, misma tabla de fase: )\n');
        for i = 1:height(xa)
            fprintf('%4.0f ms | %s\n', 1e3*xa.tau_d(i), sprintf('%6.1f', xa.fase(i, :)));
        end
    end
end

%% figuras (fig_limite_encoder.m las rehace desde el .mat)
fig_limite_encoder(dOut, sufijo);
fprintf('\nTiempo total %.0f s\n', toc);
diary off

%% ================= funciones locales =================
function P = planta_lineal(mot, J0, Jr, Nc, Rm, Ts)
% motor lineal (sin friccion) con la carga a la rueda Jr; discreto ZOH a Ts y
% el estimador de diferencia de cuentas (D4): w_hat(z) = (1 - z^-1)/Ts theta(z)
Jt = J0 + Jr/Nc^2;
Pc = tf(mot.k_t, conv([mot.L_a Rm], [Jt 0]) + [0 0 mot.k_t*mot.k_e]);   % w_m/V
Pth = c2d(Pc*tf(1, [1 0]), Ts, 'zoh');
P.Hz = minreal(Pth*tf([1 -1], [Ts 0], Ts)/Nc, 1e-6);   % w_hat de rueda / V
P.Pz = c2d(Pc/Nc, Ts, 'zoh');                           % w de rueda (muestreada) / V
P.Tm = Jt*Rm/(mot.k_t*mot.k_e);
end

function li = lineal(C, P, Ts)
Lz = C*P.Hz;
Ty = minreal(C*P.Pz/(1 + C*P.Hz), 1e-6);
li.estable = isstable(Ty);
[Gm, Pm] = margin(Lz);
li.PM = Pm; li.GM = 20*log10(Gm);
li.Mp_lin = NaN; li.tau63_lin = NaN;
if li.estable
    [y, t] = step(Ty, 0.4);
    li.Mp_lin = max(0, 100*(max(y)/y(end) - 1));
    li.tau63_lin = cruce(t, y/y(end), 0.632);
end
end

function m = correr(Nc, ref, par)
S = simular_pi(Nc, ref, par);
m = metricas_limite(S.t, S.w, S.w_hat, S.pwm, ref);
end

function tc = cruce(t, y, nivel)
% primer cruce de y por 'nivel', interpolado linealmente entre muestras
i = find(y >= nivel, 1);
if isempty(i), tc = NaN; return; end
if i == 1, tc = t(1); return; end
tc = t(i-1) + (nivel - y(i-1))*(t(i) - t(i-1))/(y(i) - y(i-1));
end

function x = fila(Nc, Ts, td, Kp, Ki, enc, carga, li, dpwm, m, fas, mag)
x = table(Nc, Ts, td, Kp, Ki, {enc}, {carga}, li.PM, li.GM, li.Mp_lin, li.tau63_lin, li.estable, dpwm, ...
    m.pwm_std, m.pwm_pico, m.sat_reg, m.w_std, m.w_hat_std, m.tau63, m.tr, m.Mp, m.sat_esc, fas, mag, ...
    'VariableNames', {'N', 'Ts', 'tau_d', 'Kp', 'Ki', 'enc', 'carga', 'PM', 'GM', 'Mp_lin', 'tau63_lin', ...
    'estable', 'dpwm', 'pwm_std', 'pwm_pico', 'sat_reg', 'w_std', 'w_hat_std', 'tau63', 'tr', 'Mp', ...
    'sat_esc', 'fase', 'mag'});
end

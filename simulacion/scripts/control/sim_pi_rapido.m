function S = sim_pi_rapido(o)
% SIM_PI_RAPIDO  PI de velocidad de D6 sobre un motor simplificado, en MATLAB
% (sin Simulink), para probar estimadores de velocidad que el bloque Encoder
% del banco no tiene. NO reemplaza al banco D6: se usa solo para comparar
% estimadores entre si, y se contrasta con el banco en el caso 'dif'
% (limite_encoder_alternativa.m).
%   o.Nc, o.Ts, o.Kp, o.Ki, o.V (bateria = vBat), o.ref [t r] (rad/s de rueda)
%   o.est   'dif': (c_k - c_{k-1}) q / Ts                (firmware actual)
%           'mt' : (c_k - c_{k-1}) q / (te_k - te_{k-1})  (M/T: cuentas sobre el
%                  tiempo entre el ultimo flanco de cada ciclo; te en us enteros,
%                  como micros() en la interrupcion)
%   o.nouni desvio relativo del ancho de cada cuenta (flancos no uniformes, D4:
%           ~0,15); fijo por posicion dentro de la vuelta. 0 = uniforme.
%   o.J_carga [kg m2] a la rueda (0 = aire); o.dt paso de integracion (1e-5 s)
% Planta: driver (V = PWM/255 V_bat, PWM entero), motor con L_a, R_a + R_drv,
% k_t, k_e, inercias de D1-D5 y Coulomb del motor + caja (tanh), sin Stribeck
% ni juego. Euler explicito a dt (L/R = 0,2 ms >> dt).
if ~isfield(o, 'est'), o.est = 'dif'; end
if ~isfield(o, 'nouni'), o.nouni = 0; end
if ~isfield(o, 'J_carga'), o.J_carga = 0; end
if ~isfield(o, 'dt'), o.dt = 1e-5; end
if ~isfield(o, 'semilla'), o.semilla = 1; end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
config_N = o.Nc; variables_silencio = true; run(fullfile(raiz, 'variables.m')); %#ok<NASGU>
Rm = mot.R_a + drv.R; L = mot.L_a; kt = mot.k_t; ke = mot.k_e;
Jt = mot.J + caja20.J_in + etapa.J_in/20^2*(o.Nc == 40) + (rueda.J + o.J_carga)/o.Nc^2;
tc = mot.tau_c + caja20.tau_c; ws = mot.w_s;
nc = enc.cuentas_rev; q = 2*pi/nc;
% flancos: ancho de cada cuenta dentro de la vuelta
rng(o.semilla);
anc = q*(1 + o.nouni*randn(1, nc)); anc = anc*2*pi/sum(anc);
E = [0 cumsum(anc(1:end-1))];                 % posicion de cada flanco en la vuelta
pos = @(n) floor(n/nc)*2*pi + E(mod(n, nc) + 1);   % posicion del flanco n (cuenta n empieza ahi)

Ts = o.Ts; dt = o.dt; ns = round(Ts/dt);
tfin = o.ref(end, 1); K = floor(tfin/Ts) + 1;
S.t = (0:K-1)'*Ts; S.r = interp1(o.ref(:,1), o.ref(:,2), S.t, 'previous', 'extrap');
S.w = zeros(K, 1); S.w_hat = S.w; S.pwm = S.w; S.c = S.w;
i = 0; w = 0; th = 0; c = 0; te = 0;           % estado continuo y del encoder
c_ant = 0; te_ant = 0; w_hat_ant = 0; I = 0; t = 0;
for k = 1:K
    % --- muestreo (inicio del ciclo k) ---
    if strcmp(o.est, 'dif') || c == c_ant
        wm = (c - c_ant)*q/Ts;
        if strcmp(o.est, 'mt') && c == c_ant      % sin flanco en el ciclo: cota por el tiempo
            wm = sign(w_hat_ant)*min(abs(w_hat_ant), q/max(t - te, 1e-6));
        end
    else
        wm = (c - c_ant)*q/max(te - te_ant, 1e-6);
    end
    w_hat_ant = wm; c_ant = c; te_ant = te;
    wr = wm/o.Nc;
    e = S.r(k) - wr; v = o.Kp*e + I;
    pc = v/o.V*255;
    if ~(abs(pc) > 255 && e*pc > 0), I = I + o.Ki*Ts*e; end
    u = fix(max(-255, min(255, pc)));
    S.w(k) = w/o.Nc; S.w_hat(k) = wr; S.pwm(k) = u; S.c(k) = c;
    Vm = u/255*o.V;
    % --- planta durante Ts ---
    for j = 1:ns
        di = (Vm - Rm*i - ke*w)/L;
        dw = (kt*i - tc*tanh(w/ws))/Jt;
        th_n = th + w*dt;
        i = i + di*dt; w = w + dw*dt; t = t + dt;
        % flancos cruzados en este paso (a lo sumo uno a estas velocidades)
        if th_n >= pos(c + 1)
            p = pos(c + 1); c = c + 1;
            te = floor(1e6*(t - dt + dt*(p - th)/(th_n - th)))/1e6;
        elseif th_n < pos(c)
            p = pos(c); c = c - 1;
            te = floor(1e6*(t - dt + dt*(p - th)/(th_n - th)))/1e6;
        end
        th = th_n;
    end
end
S.Ts = Ts; S.q = q;
end

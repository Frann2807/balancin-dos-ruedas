function [c, pwm, dbg] = control_D9_paso(c, thetaP, thetaPDot, ax_g, az_g, gy_dps, pL, pR, p, Ts)
%#codegen
% CONTROL_D9_PASO  Un ciclo del control del balancin (D9), escrito como lo
% haria el firmware (F3): cuentas -> alpha y velocidades; estimacion
% (Kalman del firmware o observador de D8); ley de control; PWM entero.
%   thetaP, thetaPDot: salida del "Estimador (firmware)" de este ciclo [rad, rad/s]
%   ax_g, az_g [g], gy_dps [dps]: IMU (lo que deja mpuLeer)
%   pL, pR: cuentas de los encoders (signo crudo: PWM > 0 -> cuentas +)
%   p: struct ctrl de variables.m (seccion 8) con K, modo, est, obs, ...
%   modo: 0 apagado, 1 directo (v = -K s), 2 cascada (r = -K s), 3 PD en aceleracion (r = int(-K s))
% Convencion: todo se calcula en el sentido de alpha (rueda respecto del
% cuerpo, + = x adelante). El driver recibe signo*v (signo = kappa_bal).
% dbg = [v aplicada (sentido alpha) [V]; x; x_d; theta; theta_d (estimados);
%        r [rad/s] (cascada); freno]
pwm = [0; 0];
dbg = zeros(8, 1);
if p.modo == 0, return; end
c.t = c.t + Ts;

% --- Encoders (como el firmware: diferencia de cuentas por ciclo) ---
dL = pL - c.lastPL;  dR = pR - c.lastPR;
c.lastPL = pL;  c.lastPR = pR;
alpha = p.signo*((pL + pR)/2 - c.c0)*p.q;        % [rad] rueda respecto del cuerpo
dalpha = p.signo*(dL + dR)/2*p.q/Ts;              % [rad/s]
wL = dL*p.q/Ts;  wR = dR*p.q/Ts;                  % [rad/s de rueda], signo crudo (PI de D6)

% --- Estimacion del estado s = [x; x_d; theta; theta_d] ---
s = zeros(4, 1);
xa = c.xp;
if p.est == 0
    th = thetaP;  thd = thetaPDot;
    if p.x_fw
        velX = p.r_w*dalpha;                      % firmware: velX = omega_rueda*R_WHEEL (omite theta_d)
        c.posX = c.posX + velX*Ts;
        s = [c.posX; velX; th; thd];
    else
        s = [p.r_w*(alpha + th); p.r_w*(dalpha + thd); th; thd];
    end
else
    ny = size(p.obs.C, 1);
    yy = [alpha; gy_dps*pi/180; -atan2(az_g, ax_g) - p.offTilt];
    y = yy(1:ny);
    xa = c.xp + p.obs.M*(y - p.obs.C*c.xp - p.obs.D*c.up);   % D: el acel ve la tension del ciclo anterior
    s = xa(1:4);
end

% --- Freno (firmware: |theta| > angMax -> freno, se queda frenado) ---
if abs(s(3)) > p.ang_max, c.freno = 1; end
fr = 1;
if p.rampa > 0, fr = min(c.t/p.rampa, 1); end
% Referencia de posicion (F4, 'irx'): perfil cicloidal de 0 a xr_D en xr_T s,
% desde t = xr_t0: x_r = D (tau/T - sin(2 pi tau/T)/(2 pi)), v_r = D/T (1 - cos(2 pi tau/T)).
% Velocidad y aceleracion nulas al empezar y al terminar. xr_D = 0: apagada.
se = s;  uff = 0;  rff = 0;
if p.xr_D ~= 0
    tau = min(max(c.t - p.xr_t0, 0), p.xr_T);
    xr = p.xr_D*(tau/p.xr_T - sin(2*pi*tau/p.xr_T)/(2*pi));
    vr = p.xr_D/p.xr_T*(1 - cos(2*pi*tau/p.xr_T));
    se(1) = s(1) - xr;  se(2) = s(2) - vr;
    if p.xr_ff                                   % inclinacion para acelerar: theta_r = a/g, y su derivada
        w = 2*pi/p.xr_T;  ent = (c.t - p.xr_t0 > 0) && (c.t - p.xr_t0 < p.xr_T);
        ar = ent*p.xr_D/p.xr_T*w*sin(w*tau);  jr = ent*p.xr_D/p.xr_T*w^2*cos(w*tau);
        se(3) = s(3) - ar/9.81;  se(4) = s(4) - jr/9.81;
    end
    if p.xr_ff >= 2                              % tension para rodar a v_r: fem + Coulomb del motor
        uff = p.xr_kv*vr + p.xr_v0*tanh(vr/0.01);
        % cascada (F4, 5/12; balance_F3.h): prealimentacion en velocidad de rueda,
        % rodar a v_r con theta_r variando pide alpha_d = v_r/r_w - theta_r_d
        rff = vr/p.r_w - jr/9.81;
    end
end
r = 0;
vo = 0;
if c.freno
    pwm = [0; 0];                                 % decaimiento lento: PWM 0 = freno
    c.racc = 0;                                   % modo 3: integrador de r en cero al frenar
elseif p.modo == 1
    % --- Directo: v = -K s (tension media, sentido alpha) ---
    v = -(p.K*se)*fr + uff;
    % pasabajos de primer orden sobre v, como el firmware (F4, 'fv'; balance_F3.h);
    % p.af = exp(-2 pi fv Ts), 0 = apagado
    c.vf = p.af*c.vf + (1 - p.af)*v;
    v = c.vf;
    vo =min(max(v, -p.V_bat), p.V_bat);          % la que ve el observador (sin la compensacion)
    if abs(v) > 0.01, v = v + sign(v)*p.dz; end   % compensacion de zona muerta (firmware: dzpos/dzneg)
    u = p.signo*v/p.V_bat*255;
    u = fix(min(max(u, -255), 255));              % saturacion y truncado de setMotor
    pwm = [u; u];
    c.IL = 0; c.IR = 0;
else
    % --- Cascada: r = -K s [rad/s de rueda] al PI de cada motor (D6, F2) ---
    if p.modo == 3
        % --- PD de angulo en aceleracion (9/12, D9_control.md 17): a = -K s [rad/s^2
        % de rueda] con K = [0 0 Kth Kw]; la consigna de velocidad lo integra,
        % r_k = r_{k-1} + Ts a_k, saturada a +-r_acc_max (anti-windup por saturacion)
        a = -(p.K*se)*fr;
        c.racc = min(max(c.racc + Ts*a, -p.r_acc_max), p.r_acc_max);
        r = c.racc + rff;
    else
        r = -(p.K*se)*fr + rff;
    end
    rL = r;  rR = r;
    if p.kpYawW ~= 0 || p.kiYawW ~= 0
        % yaw en velocidad (F4, 5/12; balance_F3.h): psi de los encoders desde el armado,
        % e = psi_r - psi, dW = Kp e + Ki int(e) + d_w psi_r_d / r_w, saturado a +-dWMax
        % con anti-windup condicional; R recibe r + dW/2 y L, r - dW/2
        psi = p.r_w*p.signo*p.q*((pR - c.c0R) - (pL - c.c0L))/p.dw;
        psr = 0;  psrd = 0;
        if p.yr_D ~= 0                            % 'girar': perfil cicloidal de 0 a yr_D en yr_T s
            tau = c.t - p.yr_t0;
            if tau >= p.yr_T
                psr = p.yr_D;
            elseif tau > 0
                w = 2*pi/p.yr_T;
                psr = p.yr_D*(tau/p.yr_T - sin(w*tau)/(2*pi));
                psrd = p.yr_D/p.yr_T*(1 - cos(w*tau));
            end
        end
        e = psr - psi;
        dwc = p.kpYawW*e + p.kiYawW*c.yI + p.dw*psrd/p.r_w;
        dW = min(max(dwc, -p.dWMax), p.dWMax);
        if ~(abs(dwc) > p.dWMax && e*dwc > 0), c.yI = c.yI + e*Ts; end
        rL = r - 0.5*dW;  rR = r + 0.5*dW;
    end
    % el PI trabaja con el signo crudo de las cuentas
    [uL, c.IL, voL] = pi_motor(p.signo*rL - wL, c.IL, p, Ts);
    [uR, c.IR, voR] = pi_motor(p.signo*rR - wR, c.IR, p, Ts);
    pwm = [uL; uR];
    vo = p.signo*(voL + voR)/2;
end
if c.freno, vo = 0; end
% tension media aplicada (la que cree el firmware), sin la compensacion de zona
% muerta: el modelo lineal del observador no tiene la friccion que esta compensa
ua = p.signo*(pwm(1) + pwm(2))/2/255*p.V_bat;
if p.dz > 0, ua = vo; end
if p.est == 1
    c.xp = p.obs.Ad*xa + p.obs.Bd*ua;             % prediccion para el ciclo siguiente
    c.up = ua;
end
dbg = [ua; s; r; c.freno; fr];
end

function [u, I, vo] = pi_motor(e, I, p, Ts)
% PI de velocidad de D6 / F2, linea por linea (anti-windup por integracion condicional;
% pidz: compensacion de zona muerta opcional, como piDz del firmware)
v = p.Kp*e + I;
vo = min(max(v, -p.V_bat), p.V_bat);
if abs(v) > 0.01, v = v + sign(v)*p.dz; end
u = v/p.V_bat*255;
if ~(p.aw && abs(u) > p.pisat && sign(e) == sign(u))
    I = I + p.Ki*Ts*e;
end
u = fix(min(max(u, -p.pisat), p.pisat));
end

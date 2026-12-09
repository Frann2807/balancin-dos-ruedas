function prueba_F3_vectores()
% PRUEBA_F3_VECTORES  Vectores de prueba para el control del firmware (F3).
% Corre control_D9_paso.m (el bloque de control de balancin.slx) en lazo
% cerrado con la planta LINEAL discreta de D9 (solo para tener entradas
% realistas: cuentas cuantizadas, giro con ruido y sesgo, saturacion) y
% guarda, ciclo por ciclo, las entradas y las salidas de control_D9_paso:
%   simulacion/datos/F3/vectores_F3.csv   (una fila por ciclo y caso)
%   simulacion/datos/F3/vectores_F3_casos.csv (parametros de cada caso)
% Despues prueba_F3/prueba_balance_F3.cpp corre balance_F3.h (el codigo
% del firmware) con las mismas entradas y compara las salidas.
% Uso: cd simulacion; addpath('scripts/control'); prueba_F3_vectores
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'scripts', 'control'), fullfile(raiz, 'scripts', 'sensores'));
dirdat = fullfile(raiz, 'datos', 'F3');
S = load(fullfile(dirdat, 'diseno_F3.mat'));     % exportar_F3
deg = pi/180;
% caso: N, tipo, est (1 obs, 0 Kalman), th0 [rad], thd0 [rad/s], rampa [s], dz [V],
%       V_bat del firmware, pasos, perturbacion del angulo del Kalman (freno)
C = {
  20, 'lqr', 1, 5*deg,  0,   0,   0,    8.26, 600, 0    % nominal (O1)
  20, 'lqr', 1, 7*deg,  0,   0.3, 0.27, 7.60, 600, 0    % rampa y zona muerta
  20, 'lqr', 1, 20*deg, 0,   0,   0,    7.60, 400, 0    % 20 grados: satura el PWM
  20, 'cas', 1, 5*deg,  0,   0,   0,    8.26, 600, 0    % cascada
  20, 'lqr', 0, 5*deg,  0,   0,   0,    8.26, 600, 0    % estimador Kalman (respaldo)
  40, 'lqr', 1, 5*deg,  0,   0,   0,    8.26, 600, 0    % N = 40
  40, 'cas', 1, 4*deg,  0.5, 0,   0,    7.90, 600, 0    % cascada N = 40
  20, 'lqr', 0, 5*deg,  0,   0,   0,    8.26, 200, 1    % freno: el Kalman salta a 70 grados
  20, 'cas', 1, 25*deg, 0,   0,   0,    7.60, 400, 0    % cascada saturada (anti-windup)
};
fv = fopen(fullfile(dirdat, 'vectores_F3.csv'), 'w');
fprintf(fv, 'caso,k,pL,pR,giro,thK,thdK,pwmL,pwmR,ua,s1,s2,s3,s4,r,freno\n');
fc = fopen(fullfile(dirdat, 'vectores_F3_casos.csv'), 'w');
fprintf(fc, 'caso,N,modo_fw,est,th_ini,rampa,dz,vbat,ang_max,pasos\n');
rng(3);
for ic = 1:size(C, 1)
    % variables.m primero: define nombres como th0 que pisarian los del caso
    config_N = C{ic, 1}; variables_silencio = true; %#ok<NASGU>
    run(fullfile(raiz, 'variables.m'));
    [cfg, tipo, est, th0, thd0, rampa, dz, Vfw, n, saltoK] = C{ic, :};
    D = S.DD.(sprintf('N%d', cfg));
    p = ctrl;
    if strcmp(tipo, 'lqr'), p.modo = 1; p.K = D.K_lqr; modo_fw = 0;
    else, p.modo = 2; p.K = D.cas.Ko; modo_fw = 2; end
    p.est = est;
    O = D.obs0;
    p.obs = struct('Ad', O.Ad, 'Bd', O.Bd, 'C', O.C, 'D', O.D, 'M', O.M);
    p.rampa = rampa; p.dz = dz; p.V_bat = Vfw; p.th_ini = th0;
    p.Kp = D.Kp; p.Ki = D.Ki;
    Ts = D.Ts; q = p.q; sgn = p.signo; r_w = p.r_w;
    % planta lineal discreta (s = [x; x_d; theta; theta_d]) y sesgo del giro
    s = [r_w*th0; r_w*thd0; th0; thd0];       % alpha = 0 al armar
    b = 0.004;                                 % [rad/s] sesgo residual (0,23 grados/s)
    cnt0 = 1000;                               % cuenta inicial arbitraria
    pL0 = cnt0; pR0 = cnt0;
    c = control_D9_inicio(p, pL0, pR0, 0, 0);
    fprintf(fc, '%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n', ic, cfg, modo_fw, est, ...
        th0, rampa, dz, Vfw, p.ang_max, n);
    for k = 1:n
        alpha = s(1)/r_w - s(3);
        cnt = cnt0 + sgn*alpha/q;
        pL = round(cnt + 0.4*(2*rand - 1));
        pR = round(cnt + 0.4*(2*rand - 1));
        gy_dps = round(((s(4) + b)*180/pi + 0.09*randn)*32.8)/32.8;   % cuantizado al LSB
        thK = s(3) + 0.05*deg*randn;  thdK = s(4) + 0.002*randn;
        if saltoK && k >= 100, thK = 70*deg; end
        [c, pwm, dbg] = control_D9_paso(c, thK, thdK, 1, 0, gy_dps, pL, pR, p, Ts);
        giro = gy_dps*pi/180;
        fprintf(fv, '%d,%d,%d,%d,%.17g,%.17g,%.17g,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n', ...
            ic, k, pL, pR, giro, thK, thdK, pwm(1), pwm(2), dbg(1), dbg(2:5), dbg(6), dbg(7));
        % planta: tension aplicada (la del PWM; si la bateria real fuera otra,
        % aca cambiaria la escala) mas una perturbacion chica
        u = dbg(1);
        s = D.Ad*s + D.Bd*u + [0; 1e-4; 0; 2e-3]*randn;
    end
end
fclose(fv); fclose(fc);
fprintf('Vectores escritos en %s (%d casos)\n', dirdat, size(C, 1));
end

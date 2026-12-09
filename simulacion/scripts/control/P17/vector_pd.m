% VECTOR_PD  Vector de prueba del modo 3 (PD de angulo en aceleracion) para F3,
% generado con control_D9_paso.m (modo 3, observador), en lazo cerrado con la planta
% lineal discreta de D9 (como prueba_F3_vectores.m: cuentas cuantizadas, giro con
% ruido, cuantizacion y sesgo). Mismo formato que datos/F3/vectores_F3.csv.
% Salida: datos/D9/procesado/P17/vector_pd.csv y vector_pd_casos.csv.
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts', 'control'), fullfile(raiz, 'scripts', 'control', 'P17'));
dirO = fullfile(raiz, 'datos', 'D9', 'procesado', 'P17');
S = load(fullfile(raiz, 'datos', 'F3', 'diseno_F3.mat'));
Rd = disenar_pd_acel(18, 50, false);
deg = pi/180;
% caso: th0 [rad], V_bat del firmware, r_acc_max [rad/s], pasos
C = {5*deg, 8.2, 100, 200;          % nominal
     20*deg, 8.2, 100, 200;         % 20 grados
     5*deg, 8.2, 5, 200};           % anti-windup: r saturada a +-5 rad/s
fv = fopen(fullfile(dirO, 'vector_pd.csv'), 'w');
fprintf(fv, 'caso,k,pL,pR,giro,thK,thdK,pwmL,pwmR,ua,s1,s2,s3,s4,r,freno\n');
fc = fopen(fullfile(dirO, 'vector_pd_casos.csv'), 'w');
fprintf(fc, 'caso,N,modo_fw,est,th_ini,vbat,ang_max,r_max,Kth,Kw,pasos\n');
rng(3);
for ic = 1:size(C, 1)
    config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
    [th0, Vfw, rmax, n] = C{ic, :};
    D = S.DD.N20;
    p = ctrl;  p.modo = 3;  p.K = [0 0 Rd.Kth Rd.Kw];  p.est = 1;
    O = D.obs0;  p.obs = struct('Ad', O.Ad, 'Bd', O.Bd, 'C', O.C, 'D', O.D, 'M', O.M);
    p.rampa = 0; p.dz = 0; p.V_bat = Vfw; p.th_ini = th0; p.Kp = D.Kp; p.Ki = D.Ki;
    p.r_acc_max = rmax;  p.ang_max = 30*deg;  p.kpYawW = 0;  p.kiYawW = 0;  p.xr_D = 0;  p.yr_D = 0;
    Ts = D.Ts; q = p.q; sgn = p.signo; r_w = p.r_w;
    s = [r_w*th0; 0; th0; 0];  b = 0.004;  cnt0 = 1000;
    c = control_D9_inicio(p, cnt0, cnt0, 0, 0);
    fprintf(fc, '%d,20,3,1,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n', ic, th0, Vfw, p.ang_max, rmax, Rd.Kth, Rd.Kw, n);
    for k = 1:n
        alpha = s(1)/r_w - s(3);
        cnt = cnt0 + sgn*alpha/q;
        pL = round(cnt + 0.4*(2*rand - 1));  pR = round(cnt + 0.4*(2*rand - 1));
        gy_dps = round(((s(4) + b)*180/pi + 0.09*randn)*32.8)/32.8;
        [c, pwm, dbg] = control_D9_paso(c, 0, 0, 1, 0, gy_dps, pL, pR, p, Ts);
        fprintf(fv, '%d,%d,%d,%d,%.17g,%.17g,%.17g,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d\n', ...
            ic, k, pL, pR, gy_dps*pi/180, 0, 0, pwm(1), pwm(2), dbg(1), dbg(2:5), dbg(6), dbg(7));
        s = D.Ad*s + D.Bd*dbg(1) + [0; 1e-4; 0; 2e-3]*randn;
    end
end
fclose(fv); fclose(fc);
fprintf('vector_pd: Kth = %.10g, Kw = %.10g\n', Rd.Kth, Rd.Kw);

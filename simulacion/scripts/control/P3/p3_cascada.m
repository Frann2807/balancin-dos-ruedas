function p3_cascada()
% P3_CASCADA  Cascada (perfil 4: modo 2, Ko de D9 N = 20, PI de D6, observador,
% sin fv) contra LQR B + fv 25 (perfil 1): robot y simulacion.
%  1) validar_F4 de F4_perfil4_01/_02 (y de perfil1_fv25_01/_02 para comparar);
%  2) simulacion de los dos controladores en las mismas condiciones (5 grados
%     quieto, V_bat 8,2 V, 20 s, observador): theta sd, x, PWM sd (t = 5-20 s);
%  3) estadisticas del registro (t = 5-20 s): fraccion de ciclos con |PWM| por
%     debajo de la zona muerta (V0 = 0,25 V -> |PWM| < 8 a 8,2 V), fraccion de
%     ciclos con las dos ruedas quietas (sin cuentas nuevas), desvio de uL - uR,
%     desvio y espectro del PWM.
% Salida: P3_log_cascada.txt en datos/D9/procesado/P3/.
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'control'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');
fid = fopen(fullfile(dirP, 'P3_log_cascada.txt'), 'w');
lg = @(varargin) fprintf_dos(fid, varargin{:});
lg('P3 cascada %s (t = 5-20 s del armado; 2 cifras significativas)\n', datestr(now));
regs = {'F4_perfil4_01', 'F4_perfil4_02', 'F4_perfil1_fv25_01', 'F4_perfil1_fv25_02'};
lg('\n1) validar_F4 (robot / sim): theta semiamp., x semiamp., desvio PWM, theta sd\n');
for i = 1:numel(regs)
    V = validar_F4(fullfile(raiz, 'datos', 'F4', [regs{i} '.csv']), struct('fig', false));
    o = V.o;  tg = (5:0.005:19.9)';
    thS = interp1(o.ctrl.t, o.ctrl.y(:,4), tg)*180/pi;  thR = interp1(V.tR, V.thR, tg)*180/pi;
    pS = interp1(o.pwm.t, o.pwm.y(:,1), tg, 'previous');  pR = interp1(V.tR, double(V.uR), tg, 'previous');
    lg('   %-20s | th %s / %s | x %s / %s mm | PWM sd %s / %s | th sd %s / %s grados | cae %d / %d\n', regs{i}(4:end), ...
        c2(V.real.th_amp), c2(V.sim.th_amp), c2(V.real.x_amp), c2(V.sim.x_amp), c2(std(pR)), c2(std(pS)), c2(std(thR)), c2(std(thS)), V.cae_real, V.cae_sim);
end
lg('\n2) Simulacion en las mismas condiciones (5 grados quieto, V_bat 8,2 V, 20 s, observador)\n');
S = load(fullfile(raiz, 'datos', 'F3', 'diseno_F3.mat'));  D = S.DD.N20;
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
dv = drv; dv.V_bat = 8.2;
for k = 1:2
    c = struct('th0', 5*pi/180, 't_fin', 20, 'drv', dv, 'ctrl_cambios', struct('V_bat', 8.2, 'ang_max', 30*pi/180));
    if k == 1, tipo = 'cas'; nm = 'cascada (Ko D9, PI D6)';
    else, tipo = 'lqr'; nm = 'LQR B + fv 25'; c.K = [-11.413 -10.423 -15.655 -1.104]*D.firmware.V_por_N; c.ctrl_cambios.af = exp(-2*pi*25*D.Ts); end
    o = simular_D9(D, tipo, 'obs', c);
    tg = (5:0.005:19.9)';  th = interp1(o.theta.t, o.theta.y, tg)*180/pi;
    x = 1e3*o.par.r_w*(interp1(o.alpha.t, o.alpha.y, tg) + interp1(o.theta.t, o.theta.y, tg));
    pw = interp1(o.pwm.t, o.pwm.y(:,1), tg, 'previous');  pr = interp1(o.pwm.t, o.pwm.y(:,2), tg, 'previous');
    lg('   %-24s | theta sd %s grados, x %s..%s mm, PWM sd %s, |PWM| < 8: %s %%, sd(uL - uR) %s\n', nm, c2(std(th)), c2(min(x)), c2(max(x)), ...
        c2(std(pw)), c2(100*mean(abs(pw) < 8)), c2(std(pw - pr)));
end
lg('\n3) Registro (t = 5-20 s)\n');
for i = 1:numel(regs)
    T = readtable(fullfile(raiz, 'datos', 'F4', [regs{i} '.csv']));
    ia = find(T.armado == 1 & T.pausa == 0, 1);  t = T.t_s - T.t_s(ia);  r = t >= 5 & t <= 19.9;
    uL = double(T.uL(r));  uR = double(T.uR(r));
    dL = [0; diff(T.pL)];  dR = [0; diff(T.pR)];  quietas = dL(r) == 0 & dR(r) == 0;
    [P, f] = pwelch(detrend(uL), hann(512), 256, 1024, 200);  b = f >= 4 & f <= 40;  fb = f(b);  [~, kk] = max(P(b));
    lg('   %-20s | PWM sd %s, |PWM| < 8: %s %%, ruedas quietas %s %% de los ciclos, sd(uL - uR) %s, media(uL - uR) %s, pico del PWM %s Hz\n', ...
        regs{i}(4:end), c2(std(uL)), c2(100*mean(abs(uL) < 8)), c2(100*mean(quietas)), c2(std(uL - uR)), c2(mean(uL - uR)), c2(fb(kk)));
end
fclose(fid);
end

function s = c2(v)
if ~isfinite(v), s = '-'; return; end
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

function fprintf_dos(fid, varargin)
fprintf(varargin{:});  fprintf(fid, varargin{:});
end

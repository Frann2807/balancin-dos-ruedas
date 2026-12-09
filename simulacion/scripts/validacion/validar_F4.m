function R = validar_F4(archivo, opciones)
% VALIDAR_F4  Compara un intento de balance del robot (F4) con la simulacion
% del mismo controlador en balancin.slx (planta D1-D7, IMU y estimador D8,
% control D9 con el codigo de control_D9_paso.m).
%   archivo: CSV de scripts_python/grabar_balance.py (junto a su _param.json)
%   opciones (struct, opcional):
%     V_bat_real  [V] tension real de la bateria (por defecto, la 'vbat' del intento)
%     t_fin       [s] duracion simulada desde el armado (por defecto, la del registro)
%     t_reg       [s] ventana de regimen al final (por defecto min(8, mitad), como D9)
%     cambios     struct extra para simular_D9 (J_p, juego_L, ...)
%     fig         true (por defecto): figura en datos/F4/procesado/
% Pasos:
%  1) Recalcula el observador de D8 en MATLAB con los datos CRUDOS del registro
%     (cuentas, giro en LSB, PWM aplicado, vbat) desde el estado registrado al
%     armar, y lo compara con el registrado: confirma que el firmware calculo
%     lo mismo con los datos reales (error esperado: el redondeo del registro).
%  2) Simula el intento: N, ganancias, estimador, vbat, rampa, zona muerta y
%     angmax del intento; theta y theta_d iniciales = los del observador al armar.
%  3) Compara theta (estimado, el unico que hay en el robot), x y el PWM:
%     se cae o no se cae igual; semiamplitud y periodo del ciclo en regimen
%     (criterio del plan: +-20 %); x medio y semiamplitud; desvio del PWM.
% Devuelve R con las metricas real/sim y las senales.
% Uso: cd simulacion; addpath('scripts/validacion');
%      R = validar_F4('datos/F4/F4_lqr_obs_01.csv');
if nargin < 2, opciones = struct(); end
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
addpath(fullfile(raiz, 'scripts', 'control'), fullfile(raiz, 'scripts', 'sensores'), ...
    fullfile(raiz, 'scripts', 'validacion'));
[dirA, nom] = fileparts(archivo);
T = readtable(archivo);
Hj = jsondecode(fileread(fullfile(dirA, [nom '_param.json'])));
cfg = Hj.cfgN;
% variables.m primero (define nombres genericos), despues lo propio
config_N = cfg; variables_silencio = true; %#ok<NASGU>
run(fullfile(raiz, 'variables.m'));
H = Hj;   % (variables.m define su propia H)
op = struct('V_bat_real', H.vbat, 't_fin', [], 't_reg', [], 'cambios', struct(), 'fig', true);
for f = fieldnames(opciones)', op.(f{1}) = opciones.(f{1}); end
deg = pi/180;
dirP = fullfile(raiz, 'datos', 'F4', 'procesado');
if ~exist(dirP, 'dir'), mkdir(dirP); end
flog = fopen(fullfile(dirP, [nom '_validacion.txt']), 'w');
lg = @(varargin) fprintf_dos(flog, varargin{:});
lg('validar_F4 %s: %s (%d muestras, N = %d, modo %d, est %d, vbat %.2f V)\n', ...
    datestr(now), nom, height(T), cfg, H.modo, H.est, H.vbat);

%% Datos del robot en unidades del modelo
t = T.t_s;  Ts = H.ts/1000;
q = 2*pi/(28*cfg);  sgn = H.sgn;  rw = H.rw;
gy_dps = T.gy_raw/H.glsb - H.gbias_dps;
giro = H.invang*H.invgiro*gy_dps*deg;                    % [rad/s], sentido de theta
ax = T.ax_raw/H.alsb - H.accoffx;  az = T.az_raw/H.alsb - H.accoffz;
th_acc = H.invang*(-atan2(az, ax) - H.offtilt_deg*deg); % acelerometro (sin compensar)
ia = find(T.armado == 1 & T.pausa == 0, 1);
if isempty(ia), error('El registro no tiene muestras con el control armado.'); end
c0 = (T.pL(ia) + T.pR(ia))/2;
alpha = sgn*((T.pL + T.pR)/2 - c0)*q;
ua = sgn*(T.uL + T.uR)/2/255*H.vbat;                    % tension aplicada que ve el observador
if H.dzpos > 0 || H.dzneg > 0
    lg('AVISO: zona muerta activa: el observador usa la tension pedida (no registrada exacta).\n');
end
obsR = [T.x_m, T.xd_m_s, T.th_rad, T.thd_rad_s, T.b_rad_s];
fin_arm = find(T.armado(ia:end) == 0 | T.pausa(ia:end) == 1, 1);
if isempty(fin_arm), ib = height(T); else, ib = ia + fin_arm - 2; end
cae_real = any(T.freno(ia:end) == 1) || any(abs(T.th_rad(ia:ib)) > H.angmax*deg);   % freno de D9 (no el manual)
tR = t(ia:end) - t(ia);
lg('Armado en la muestra %d (t = %.3f s); control hasta la %d (%.2f s armado). theta al armar: %.2f grados (Kalman %.2f), theta_d %.3f rad/s\n', ...
    ia, t(ia), ib, t(ib) - t(ia), T.th_rad(ia)/deg, T.thK_rad(ia)/deg, T.thd_rad_s(ia));
dtr = diff(t(ia:ib));
lg('Periodo real del lazo armado: media %.3f ms, max %.3f ms, ciclos > Ts + 0,5 ms: %d de %d; ejecucion max %d us\n', ...
    1e3*mean(dtr), 1e3*max(dtr), sum(dtr > Ts + 5e-4), numel(dtr), max(T.tej_us(ia:ib)));

%% 1) Observador recalculado con los datos crudos
S = load(fullfile(raiz, 'datos', 'F3', 'diseno_F3.mat'));
D = S.DD.(sprintf('N%d', cfg));
O = D.obs0;
xa = obsR(ia, :)';                                     % estado registrado al armar (redondeado)
xp = O.Ad*xa + O.Bd*ua(ia);
obsM = nan(height(T), 5);  obsM(ia, :) = xa';
for k = ia+1:height(T)
    xa = xp + O.M*([alpha(k); giro(k)] - O.C*xp);
    obsM(k, :) = xa';
    xp = O.Ad*xa + O.Bd*ua(k);
end
e = obsM(ia:ib, :) - obsR(ia:ib, :);
lg('1) Observador recalculado - registrado (armado): max |theta| %.4f grados, |theta_d| %.4f rad/s, |x| %.3f mm, |x_d| %.3f mm/s\n', ...
    max(abs(e(:,3)))/deg, max(abs(e(:,4))), 1e3*max(abs(e(:,1))), 1e3*max(abs(e(:,2))));
lg('   (resolucion del registro: 0,006 grados, 0,001 rad/s, 0,1 mm, 0,1 mm/s)\n');

%% 2) Simulacion del mismo intento
if H.modo == 2, tipo = 'cas'; Kv = [H.ko1 H.ko2 H.ko3 H.ko4];
elseif H.modo == 3, tipo = 'pda'; Kv = [H.ko1 H.ko2 H.ko3 H.ko4];   % PD de angulo en aceleracion (D9_control.md 17)
else, tipo = 'lqr'; Kv = [H.k1 H.k2 H.k3 H.k4]*H.vporn; end
t_fin = op.t_fin;
if isempty(t_fin), t_fin = min(t(end) - t(ia), 20); end
dv = drv; dv.V_bat = op.V_bat_real;
cc = struct('V_bat', H.vbat, 'rampa', H.rampa_ms/1000, 'dz', max(H.dzpos, H.dzneg), ...
    'ang_max', H.angmax*deg, 'pisat', H.pisat, 'aw', H.piaw, 'Kp', H.kpw, 'Ki', H.kiw);
% pasabajos de v del modo 0 ('fv' del firmware, F4; registros anteriores sin el campo: apagado)
fv = 0;  if isfield(H, 'fv'), fv = H.fv; end
cc.af = 0;  if fv > 0 && H.modo == 0, cc.af = exp(-2*pi*fv*Ts); end
if H.modo == 3 && isfield(H, 'rmax'), cc.r_acc_max = H.rmax; end
% referencia de posicion ('irx' del firmware, F4): comando mandado tras el
% armado, "t:irx <mm>" en tras_armado del _param.json. Como balIrx: duracion
% T = 2 |D| / irxv (minimo 0,5 s), inclinacion a/g y prealimentacion
% irxkv v_r + 0,25 tanh(v_r/0,01). irxv/irxkv del json si estan; si no, los
% valores por defecto del firmware (0,15 m/s y 4,37 V por m/s).
irx_txt = '';
% registros anteriores al campo tras_armado (irx300_0x): se pasa a mano,
% opciones.tras_armado = {'5:irx 300'} (tiempo desde el armado, de F4_ensayos.csv)
if isfield(op, 'tras_armado'), H.tras_armado = op.tras_armado; end
% 9/12: todos los 'irx' y 'girar' del registro (desagregar_lib, referencia_secuencia),
% con la duracion del firmware final (balDuracion e IRX_AC_EF): T = max(2|D|/v_max,
% sqrt(2 pi |D|/a_max)), con a_max reducida en proporcion a |D| si |D| < 0,2 m (irx).
% irxv, irxa, girov, gira y las ganancias de rumbo, del json; si faltan, los del firmware final.
if isfield(H, 'tras_armado') && ~isempty(H.tras_armado)   % [] en el json: sin comandos tras el armado
    ta = cellstr(H.tras_armado);
    irxv = 0.35;  if isfield(H, 'irxv'), irxv = H.irxv; end
    irxa = 0.3;   if isfield(H, 'irxa'), irxa = H.irxa; end
    girov = 100;  if isfield(H, 'girov'), girov = H.girov; end
    gira = 300;   if isfield(H, 'gira'), gira = H.gira; end
    irxkv = 4.37; if isfield(H, 'irxkv'), irxkv = H.irxkv; end
    durac = @(D, v, a) max(2*abs(D)/max(v, 1e-4), sqrt(2*pi*abs(D)/max(a, 1e-4)));
    Dx = []; tx = []; Dy = []; ty = [];
    for j = 1:numel(ta)
        tk = regexp(ta{j}, '^\s*([\d.]+)\s*:\s*irx\s+(-?[\d.]+)', 'tokens', 'once');
        if ~isempty(tk), Dx(end+1) = str2double(tk{2})/1000; tx(end+1) = str2double(tk{1}); continue, end %#ok<AGROW>
        tk = regexp(ta{j}, '^\s*([\d.]+)\s*:\s*girar\s+(-?[\d.]+)', 'tokens', 'once');
        if ~isempty(tk), Dy(end+1) = str2double(tk{2})*pi/180; ty(end+1) = str2double(tk{1}); end %#ok<AGROW>
    end
    if ~isempty(Dx)
        aef = irxa*min(abs(Dx)/0.2, 1);
        cc.xr_D = Dx;  cc.xr_T = arrayfun(@(k) durac(Dx(k), irxv, aef(k)), 1:numel(Dx));  cc.xr_t0 = tx;
        cc.xr_ff = 2;  cc.xr_kv = irxkv;  cc.xr_v0 = 0.25;
        irx_txt = [irx_txt sprintf(', irx %.0f mm en %.2f s desde t = %.2f s', [1e3*Dx; cc.xr_T; tx])];
    end
    if ~isempty(Dy)
        cc.yr_D = Dy;  cc.yr_T = arrayfun(@(D) durac(D, girov*pi/180, gira*pi/180), Dy);  cc.yr_t0 = ty;
        if isfield(H, 'kpyaww'), cc.kpYawW = H.kpyaww; end
        if isfield(H, 'kiyaww'), cc.kiYawW = H.kiyaww; end
        if isfield(H, 'dwmaxyaw'), cc.dWMax = H.dwmaxyaw; end
        irx_txt = [irx_txt sprintf(', girar %.0f grados en %.2f s desde t = %.2f s', [Dy*180/pi; cc.yr_T; ty])];
    end
end
camb = struct('th0', T.th_rad(ia), 'thd0', T.thd_rad_s(ia), 't_fin', t_fin, 'drv', dv, ...
    'K', Kv, 'ctrl_cambios', cc);
if H.est == 1
    est = 'obs';
else
    est = 'fw';
    kk = kal; kk.rk = H.rk; kk.qang = H.qang; kk.qbias = H.qbias; kk.comp = H.comp;
    kk.filtro = H.filtro;
    camb.kal = kk;
end
for f = fieldnames(op.cambios)', camb.(f{1}) = op.cambios.(f{1}); end
lg('2) Simulacion: %s + %s, K = [%s], V_bat real %.2f V (firmware %.2f V), fv %.0f Hz (af %.4f), %.2f s%s\n', ...
    tipo, est, sprintf(' %.4g', Kv), op.V_bat_real, H.vbat, fv, cc.af, t_fin, irx_txt);
o = simular_D9(D, tipo, est, camb);
tS = o.ctrl.t;  cy = o.ctrl.y;                          % [ua; x; x_d; th; th_d; r; freno; fr]
thS = cy(:, 4);  xS = cy(:, 2);
pwS = o.pwm.y;  tP = o.pwm.t;
thVer = interp1(o.theta.t, o.theta.y, tS, 'previous', 'extrap');   % theta verdadero simulado
cae_sim = o.met.cae;

%% 3) Comparacion
tr = op.t_reg;
if isempty(tr), tr = min(8, min(tR(ib - ia + 1), t_fin)/2); end   % D9: ultimos 8 s
mR = metricas(tR(1:ib-ia+1), T.th_rad(ia:ib)/deg, 1e3*T.x_m(ia:ib), double(T.uL(ia:ib)), tr);
% 5/12: el PWM simulado viene a paso variable (o.pwm.t, ~0,1 ms) y theta/x a 5 ms
% (o.ctrl.t): antes se pasaba sin remuestrear y la ventana de regimen, hecha con
% tS, tomaba el PWM de los primeros instantes. Se lleva a la base de tS.
pwSc = interp1(tP, pwS(:,1), tS, 'previous', 'extrap');
mS = metricas(tS, thS/deg, 1e3*xS, pwSc, tr);
mV = metricas(tS, thVer/deg, 1e3*xS, pwSc, tr);
lg('3) Comparacion (theta estimado por el observador en los dos; regimen = ultimos %.1f s)\n', tr);
lg('   %-28s %10s %10s %10s\n', '', 'robot', 'sim', 'sim/robot');
lg('   %-28s %10d %10d\n', 'se cae', cae_real, cae_sim);
filas = {'th_amp', 'semiamplitud theta [grados]'; 'per_th', 'periodo theta, banda dominante [s]'; ...
         'per_lento', 'periodo theta < 4 Hz [s]'; 'per_rapido', 'periodo theta 4-25 Hz [s]'; ...
         'frac_rapido', 'energia de theta en 4-25 Hz'; ...
         'th_med', 'theta medio [grados]'; 'x_amp', 'semiamplitud x [mm]'; ...
         'x_med', 'x medio [mm]'; 'per_x', 'periodo x [s]'; 'pwm_std', 'desvio del PWM'; ...
         'pwm_max', 'PWM maximo'; 'th_max', 'theta maximo [grados]'};
for i = 1:size(filas, 1)
    a = mR.(filas{i,1}); b = mS.(filas{i,1});
    lg('   %-28s %10.3f %10.3f %10.2f\n', filas{i,2}, a, b, b/a);
end
lg('   (theta verdadero simulado: semiamplitud %.3f grados, periodo %.3f s)\n', mV.th_amp, mV.per_th);
ok_cae = cae_real == cae_sim;
ok_amp = abs(mS.th_amp/mR.th_amp - 1) <= 0.2;
% el periodo se compara en la banda donde el robot tiene mas energia (D9: ciclo
% lento por la friccion, 1-4 s; ciclo rapido por el juego, 8-14 Hz)
if mR.frac_rapido > 0.5, pR_ = mR.per_rapido; pS_ = mS.per_rapido; banda = 'rapida';
else, pR_ = mR.per_lento; pS_ = mS.per_lento; banda = 'lenta'; end
ok_per = abs(pS_/pR_ - 1) <= 0.2;
lg('Periodo comparado en la banda %s: robot %.3f s, sim %.3f s\n', banda, pR_, pS_);
lg('Criterio del plan (se cae igual; periodo y amplitud +-20 %%): cae %s, amplitud %s, periodo %s\n', ...
    si(ok_cae), si(ok_amp), si(ok_per));
if isfield(cc, 'xr_D') && isscalar(cc.xr_D)   % solo con un irx: con una secuencia se grafica
    % avance: x al empezar (promedio del ultimo segundo antes de t0), sobrepico
    % sobre x0 + D y tiempo hasta entrar en +-10 % de D (x medido por el
    % observador en los dos)
    [x0R, spR, tlR] = avance_irx(tR(1:ib-ia+1), 1e3*T.x_m(ia:ib), cc.xr_t0, 1e3*cc.xr_D);
    [x0S, spS, tlS] = avance_irx(tS, 1e3*xS, cc.xr_t0, 1e3*cc.xr_D);
    lg('Avance (irx): robot x0 %.1f mm, sobrepico %.1f mm, llega a +-10 %% en %.2f s; sim x0 %.1f mm, sobrepico %.1f mm, %.2f s\n', ...
        x0R, spR, tlR, x0S, spS, tlS);
end
fclose(flog);

R = struct('H', H, 'real', mR, 'sim', mS, 'sim_verdadero', mV, 'cae_real', cae_real, ...
    'cae_sim', cae_sim, 'ok', [ok_cae ok_amp ok_per], 'err_obs', e, 'o', o, ...
    'tR', tR, 'thR', T.th_rad(ia:end), 'xR', T.x_m(ia:end), 'uR', T.uL(ia:end), ...
    'th_acc', th_acc(ia:end), 'thK', T.thK_rad(ia:end));
if op.fig
    fg = figure('Visible', 'off', 'Position', [100 100 900 800]);
    subplot(3,1,1);
    plot(tR, T.th_rad(ia:end)/deg, 'b', tR, T.thK_rad(ia:end)/deg, 'c:', tS, thS/deg, 'r', tS, thVer/deg, 'r:');
    ylabel('\theta [grados]'); grid on;
    legend('robot (observador)', 'robot (Kalman)', 'sim (observador)', 'sim (verdadero)', 'Location', 'best');
    title(sprintf('%s: N = %d, %s + %s', strrep(nom, '_', '\_'), cfg, tipo, est));
    subplot(3,1,2);
    plot(tR, 1e3*T.x_m(ia:end), 'b', tS, 1e3*xS, 'r'); ylabel('x [mm]'); grid on;
    subplot(3,1,3);
    plot(tR, T.uL(ia:end), 'b', tP, pwS(:,1), 'r'); ylabel('PWM L'); xlabel('t desde el armado [s]'); grid on;
    exportgraphics(fg, fullfile(dirP, ['fig_' nom '.png']), 'Resolution', 150);
    close(fg);
end
end

function m = metricas(t, th, x, pw, t_reg)
% Las mismas definiciones que metricas_D9 (regimen: ultimos t_reg s)
r = t >= t(end) - t_reg;
m.th_max = max(abs(th));
m.pwm_max = max(abs(pw));
m.th_amp = (max(th(r)) - min(th(r)))/2;  m.th_med = mean(th(r));
m.x_amp = (max(x(r)) - min(x(r)))/2;     m.x_med = mean(x(r));
m.pwm_std = std(pw(r));
[m.per_lento, El] = periodo(t(r), th(r), [0 4]);
[m.per_rapido, Er] = periodo(t(r), th(r), [4 25]);
m.frac_rapido = Er/(El + Er);
if m.frac_rapido > 0.5, m.per_th = m.per_rapido; else, m.per_th = m.per_lento; end
m.per_x = periodo(t(r), x(r), [0 25]);
end

function [p, E] = periodo(t, y, banda)
% periodo dominante por FFT dentro de la banda [Hz] (remuestreado a 1 ms, sin
% la media, ventana de Hann) y energia del espectro en esa banda
p = NaN; E = 0;
if numel(t) < 8, return; end
dt = 1e-3;
tt = (t(1):dt:t(end))';
yy = interp1(t, y, tt, 'previous', 'extrap');
yy = yy - mean(yy);
n = numel(yy);
w = 0.5 - 0.5*cos(2*pi*(0:n-1)'/(n-1));          % ventana de Hann (sin toolbox)
% 5/12: con ceros (8 veces la ventana): sin ellos la resolucion es 1/ventana
% (1/8 Hz) y el periodo solo puede salir 8, 4, 2,667, 2... s
nz = 8*n;
Y = abs(fft(yy .* w, nz));  n = nz;
f = (0:n-1)'/(n*dt);
v = f > max(1/(t(end) - t(1)), banda(1)) & f <= banda(2);
if ~any(v), return; end
E = sum(Y(v).^2);
[~, i] = max(Y(v));
fv = f(v);
p = 1/fv(i);
end

function s = si(b)
if b, s = 'CUMPLE'; else, s = 'NO CUMPLE'; end
end

function [x0, sp, tl] = avance_irx(t, x, t0, D)
% Avance de D [mm] pedido en t0. La referencia del firmware va de 0 (la
% posicion del armado, xr0 = 0) a D. x0 = x medio del segundo anterior a t0
% (dato); sp = sobrepico [mm] mas alla de la referencia final D (en el
% sentido del avance); tl = tiempo desde t0 hasta entrar en +-10 % de D.
x0 = mean(x(t > t0 - 1 & t <= t0));
d = sign(D)*x - abs(D);                 % > 0: se paso de la referencia
sp = max(d(t >= t0));
k = find(t >= t0 & abs(d) <= 0.1*abs(D), 1);
tl = NaN;  if ~isempty(k), tl = t(k) - t0; end
end

function fprintf_dos(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

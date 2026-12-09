% T1_PRUEBA_SINTETICA  Prueba de t1_procesar con DATOS INVENTADOS.
%
% Genera CSV con valores verdaderos conocidos (ruido, resolucion, pendulo
% no lineal con amortiguamiento y marcas de tiempo con jitter, como el
% registro BLE) en una carpeta TEMPORAL fuera del repositorio, los procesa
% y comprueba que cada valor verdadero quede dentro de U (k=2).
% Todas las filas llevan nota PRUEBA_DATOS_INVENTADOS. Nada se guarda en
% simulacion/datos.

clear; rng(42);
dir_out = fullfile(tempdir, ['T1_prueba_' datestr(now,'yyyymmdd_HHMMSS')]); %#ok<TNOW1,DATST>
mkdir(dir_out);
NOTA = "PRUEBA_DATOS_INVENTADOS";
g = 9.81;

% ---- valores verdaderos (inventados) ----
V.Mt = 0.120; V.mr = 0.0065; V.Mw = 2*V.mr; V.Mp = V.Mt - V.Mw; V.Mb = 0.014;
V.rw = 0.0148; V.D = 0.0296; V.h = 0.075; V.dw = 0.114;
V.lt = 0.030; V.kappa = 0.6; V.Jp = 5.0e-5; V.s2 = 0.070;
V.sa = 0.035; V.sg = 0.002; V.bg = 0.010; V.off = 3.0;
q = V.Mt*V.lt;
I0 = V.Jp + q^2/V.Mp + 2*V.kappa*V.mr*V.rw^2;
Is = I0 + V.Mt*V.s2^2 - 2*q*V.s2;
V.T0 = 2*pi*sqrt(I0/(V.Mt*g*V.lt));
V.Ts = 2*pi*sqrt(Is/(V.Mt*g*(V.s2-V.lt)));

% ---- masas: balanza 0.1 g ----
comp = ["total","rueda_1","rueda_2","ruedas_juntas","bateria","sin_ruedas"];
val  = [V.Mt V.mr V.mr V.Mw V.Mb V.Mp]*1000;
T = table();
for i = 1:numel(comp)
    for r = 1:5
        T = [T; {comp(i), r, round(val(i)+0.05*randn, 1), 0.1, "balanza", NOTA}]; %#ok<AGROW>
    end
end
T.Properties.VariableNames = {'componente','repeticion','valor_g','resolucion_g','instrumento','nota'};
writetable(T, fullfile(dir_out,'T1_masas_prueba.csv'));

% ---- geometria ----
G = table();
for r = 1:3
    G = [G; {"rodado", r, round(2*pi*V.rw*5*1000 + 1.0*randn), 1, 5, "cinta", NOTA}]; %#ok<AGROW>
end
mag = ["diametro_rueda","h_imu","d_w"]; vv = [V.D V.h V.dw]*1000;
for i = 1:3
    for r = 1:3
        G = [G; {mag(i), r, round((vv(i)+0.05*randn)/0.05)*0.05, 0.05, NaN, "calibre", NOTA}]; %#ok<AGROW>
    end
end
G.Properties.VariableNames = {'magnitud','repeticion','valor_mm','resolucion_mm','vueltas','instrumento','nota'};
writetable(G, fullfile(dir_out,'T1_geometria_prueba.csv'));

% ---- CM filo (0.5 mm) y plomada (1 mm) ----
C = table();
for r = 1:6
    C = [C; {r, 1+mod(r,2), round((V.lt*1000 + 0.4*randn)/0.5)*0.5, 0.5, "regla", NOTA}]; %#ok<AGROW>
end
C.Properties.VariableNames = {'repeticion','cara','distancia_mm','resolucion_mm','instrumento','nota'};
writetable(C, fullfile(dir_out,'T1_cm_filo_prueba.csv'));
Pl = table((1:3)', round(V.lt*1000 + 0.8*randn(3,1)), ones(3,1), repmat(NOTA,3,1), ...
    'VariableNames', {'repeticion','ell_mm','resolucion_mm','nota'});
writetable(Pl, fullfile(dir_out,'T1_cm_plomada_prueba.csv'));

% ---- pendulo: ODE no lineal, muestreo BLE con jitter ----
L = table();
cfg = {"eje", 0, V.T0, 5; "secundario", V.s2*1000, V.Ts, 3};
for c = 1:2
    wn = 2*pi/cfg{c,3}; zeta = 0.01;
    for r = 1:cfg{c,4}
        th0 = deg2rad(8 + 4*rand);
        ode = @(t,x) [x(2); -wn^2*sin(x(1)) - 2*zeta*wn*x(2)];
        [tt, xx] = ode45(ode, [0 15], [th0 0], odeset('RelTol',1e-9,'AbsTol',1e-11));
        ts = cumsum(0.0125 + 0.003*(2*rand(1300,1)-1)); ts = ts(ts < 15);
        w = interp1(tt, xx(:,2), ts) + V.bg + 0.003*randn(size(ts));
        t_ms = [ (0:0.0125:0.5)'; 0.5 + ts ]*1000;         % 0.5 s sostenido
        w = [ V.bg + 0.003*randn(41,1); w ];
        D = table(round(t_ms,1), zeros(size(w)), zeros(size(w)), w, zeros(size(w)), ...
            'VariableNames', {'t_ms','angulo_deg','acel_crudo_deg','tasa_rad_s','gz_dps'});
        nom = sprintf('T1_pendulo_%s_%02d_prueba.csv', cfg{c,1}, r);
        writetable(D, fullfile(dir_out, nom));
        L = [L; {string(nom), cfg{c,1}, cfg{c,2}, 0.5, "tasa_rad_s", NOTA}]; %#ok<AGROW>
    end
end
L.Properties.VariableNames = {'archivo','pivote','s_mm','resolucion_s_mm','columna','nota'};
writetable(L, fullfile(dir_out,'T1_pendulo_ensayos_prueba.csv'));

% ---- IMU en reposo ----
Li = table();
for r = 1:5
    t = (0:0.0125:60)'; n = numel(t);
    if r <= 3, cond = "mesa"; ang = 2.0; dur = 60; else, cond = "colgado"; ang = 180 + V.off; dur = 30; end
    t = t(t <= dur); n = numel(t);
    D = table(t*1000, zeros(n,1), ang + rad2deg(V.sa)*randn(n,1), V.bg + V.sg*randn(n,1), zeros(n,1), ...
        'VariableNames', {'t_ms','angulo_deg','acel_crudo_deg','tasa_rad_s','gz_dps'});
    nom = sprintf('T1_imu_%s_%02d_prueba.csv', cond, r);
    writetable(D, fullfile(dir_out, nom));
    Li = [Li; {string(nom), cond, NOTA}]; %#ok<AGROW>
end
Li.Properties.VariableNames = {'archivo','condicion','nota'};
writetable(Li, fullfile(dir_out,'T1_imu_ensayos_prueba.csv'));

% ---- pendulo de la rueda (cronometro 0.01 s, 30 oscilaciones) ----
Rw = table();
for rr = 1:2
    d = 0.0095; Icm = V.kappa*V.mr*V.rw^2;
    Tr = 2*pi*sqrt((Icm + V.mr*d^2)/(V.mr*g*d));
    for k = 1:5
        Rw = [Rw; {rr, k, 30, round((30*Tr + 0.08*randn)*100)/100, 0.01, ...
            round((d*1000 + 0.05*randn)/0.02)*0.02, 0.02, "cronometro", NOTA}]; %#ok<AGROW>
    end
end
Rw.Properties.VariableNames = {'rueda','suelta','n_osc','tiempo_s','resolucion_s','d_mm','resolucion_d_mm','metodo','nota'};
writetable(Rw, fullfile(dir_out,'T1_rueda_pendulo_prueba.csv'));

% ---- procesar ----
arch.masas      = fullfile(dir_out,'T1_masas_prueba.csv');
arch.geometria  = fullfile(dir_out,'T1_geometria_prueba.csv');
arch.cm_filo    = fullfile(dir_out,'T1_cm_filo_prueba.csv');
arch.cm_plomada = fullfile(dir_out,'T1_cm_plomada_prueba.csv');
arch.pendulo    = fullfile(dir_out,'T1_pendulo_ensayos_prueba.csv');
arch.imu        = fullfile(dir_out,'T1_imu_ensayos_prueba.csv');
arch.rueda      = fullfile(dir_out,'T1_rueda_pendulo_prueba.csv');
R = t1_procesar(arch, fullfile(dir_out,'T1_resultados_prueba.csv'));

% ---- comparar con los valores verdaderos ----
ref = { 'M_total', V.Mt*1e3; 'M_w (2 ruedas)', V.Mw*1e3; 'M_p (cuerpo)', V.Mp*1e3;
        'M_bateria', V.Mb*1e3; 'r_w (rodado, con carga)', V.rw*1e3; 'h_imu', V.h*1e3;
        'l total (filo, robot completo)', V.lt*1e3; 'l total (plomada)', V.lt*1e3;
        'l_p (CM del cuerpo)', q/V.Mp*1e3; 'T eje (pequena amplitud)', V.T0;
        'T secundario', V.Ts; 'J_ptheta (l del filo)', V.Jp;
        'l total (dos pivotes)', V.lt*1e3; 'J_ptheta (dos pivotes)', V.Jp;
        'sigma acel (angulo)', V.sa; 'sigma giro', V.sg; 'bias giro', V.bg;
        'offset IMU (colgado - 180)', V.off; 'kappa (ruedas)', V.kappa };
fprintf('\n=== Verificacion contra los valores verdaderos (PRUEBA) ===\n');
fprintf('%-32s %12s %12s %10s %8s  %s\n','magnitud','verdadero','medido','U (k=2)','err/U','');
fallas = 0;
for i = 1:size(ref,1)
    k = strcmp(R.magnitud, ref{i,1});
    e = (R.valor(k) - ref{i,2})/R.U_k2(k);
    okk = abs(e) <= 1; fallas = fallas + ~okk;
    fprintf('%-32s %12.5g %12.5g %10.3g %8.2f  %s\n', ref{i,1}, ref{i,2}, R.valor(k), R.U_k2(k), e, ...
        ifelse(okk,'OK','FUERA'));
end
fprintf('Magnitudes fuera de U: %d de %d (se espera ~5 %% por azar)\n', fallas, size(ref,1));
fprintf('Carpeta de la prueba (temporal, fuera del repo): %s\n', dir_out);

% control: el guardado en simulacion/datos debe rechazarse con datos de prueba
try
    t1_procesar(arch, fullfile('simulacion','datos','no_debe_existir.csv'));
    fprintf('CONTROL FALLIDO: se permitio guardar datos de prueba en simulacion/datos\n');
catch err
    fprintf('Control de guardado OK: %s\n', err.message);
end

function s = ifelse(c, a, b)
if c, s = a; else, s = b; end
end

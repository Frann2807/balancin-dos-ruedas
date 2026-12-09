%% t1_resultados.m - Procesa los datos REALES de T1 en las dos configuraciones
% (con etapa 1:2, N = 40; sin etapa, N = 20) con t1_procesar.m y guarda las
% tablas en simulacion/datos/T1/T1_resultados_<config>.csv.
% Correr desde la raiz del repo:
%   matlab -batch "cd('<repo>'); addpath('simulacion/scripts'); t1_resultados"
% Lo que todavia no se midio se saltea (t1_procesar ignora los campos que faltan).

d = fullfile('simulacion','datos','T1');
f = @(n) fullfile(d, n);
existe = @(n) isfile(f(n));

% --- Con etapa 1:2 (N = 40) ---
a = struct();
a.masas     = f('T1_masas_2026-11-27_01.csv');
a.geometria = f('T1_geometria_2026-11-27_01.csv');
a.cm_filo   = f('T1_cm_filo_2026-11-27_01.csv');
a.rueda     = f('T1_rueda_pendulo_2026-11-27_01.csv');
a.pendulo   = f('T1_pendulo_ensayos_conetapa.csv');
a.imu       = f('T1_imu_ensayos.csv');
fprintf('\n=============== CON ETAPA 1:2 (N = 40) ===============\n');
R40 = t1_procesar(a, f('T1_resultados_conetapa.csv'));

% --- Sin etapa (N = 20) ---
b = struct();
b.masas     = f('T1_masas_2026-11-27_sinetapa_01.csv');
b.geometria = f('T1_geometria_2026-11-27_sinetapa_01.csv');
b.cm_filo   = f('T1_cm_filo_2026-11-27_sinetapa_01.csv');
b.rueda     = f('T1_rueda_pendulo_2026-11-27_sinetapa_01.csv');
if existe('T1_pendulo_eje_sinetapa_01.csv'), b.pendulo = f('T1_pendulo_ensayos_sinetapa.csv'); end
if existe('T1_imu_colgado_sinetapa_01.csv'),  b.imu     = f('T1_imu_ensayos_sinetapa.csv');     end
fprintf('\n=============== SIN ETAPA (N = 20) ===============\n');
R20 = t1_procesar(b, f('T1_resultados_sinetapa.csv'));

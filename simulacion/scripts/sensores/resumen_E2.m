function T = resumen_E2(archivos)
% RESUMEN_E2  Ensayo E repetido con balancin.ino (1/12 noche): ruido y offset
% del acelerometro desde la telemetria BLE (grabar_telemetria.py).
%   resumen_E2({'simulacion/datos/T1/E2_parado_01.csv', ...})
%   resumen_E2   -> todos los datos/T1/E2_*.csv
% Columnas usadas: t_ms (llegada a la PC), AA (angulo crudo del acel [deg],
% -atan2(az, ax) con los offsets de calaccel, sin compensacion si comp = 0),
% W (tasa del estimador [rad/s]), A (angulo del estimador [deg]).
% Por archivo: muestras, frecuencia media y huecos, media y desvio de AA, desvio
% de AA sin la tendencia lineal, deriva (pendiente en deg/min), desvio de W.
% AA se lleva a (-180, 180] alrededor de su mediana (colgado esta cerca de 180).
if nargin < 1
    raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
    d = dir(fullfile(raiz, 'datos', 'T1', 'E2_*.csv'));
    archivos = fullfile({d.folder}, {d.name});
end
T = table();
for k = 1:numel(archivos)
    D = readtable(archivos{k});
    t = (D.t_ms - D.t_ms(1))/1000; aa = D.AA; w = D.W;
    m0 = median(aa); aa = m0 + mod(aa - m0 + 180, 360) - 180;
    dt = diff(t);
    p = polyfit(t, aa, 1);
    [~, nom] = fileparts(archivos{k});
    T = [T; table(string(nom), numel(t), t(end), 1/median(dt), max(dt), mean(aa), std(aa), ...
        std(aa - polyval(p, t)), 60*p(1), std(aa)*pi/180, std(w), ...
        'VariableNames', {'archivo', 'n', 'dur_s', 'f_Hz', 'hueco_max_s', 'AA_media_deg', 'AA_std_deg', ...
        'AA_std_sintend_deg', 'deriva_deg_min', 'AA_std_rad', 'W_std_rad_s'})]; %#ok<AGROW>
end
disp(T);
end

function [V, hora] = vbat_registro(archivo)
% VBAT_REGISTRO  Tension de bateria [V] para un registro de T3.
% Interpola linealmente las lecturas del multimetro (datos/T3/T3_vbat.csv)
% con la hora del registro (datos/T3/T3_horas.csv, hora de escritura del
% CSV). Fuera del intervalo medido se mantiene la lectura mas cercana.
persistent H Vb
dirT3 = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'datos', 'T3');
if isempty(H)
    H = readtable(fullfile(dirT3, 'T3_horas.csv'), 'TextType', 'string', 'Delimiter', ',');
    Vb = readtable(fullfile(dirT3, 'T3_vbat.csv'), 'TextType', 'string', 'Delimiter', ',');
end
[~, nom, ext] = fileparts(archivo);
k = find(H.archivo == string([nom ext]), 1);
if isempty(k), error('vbat_registro: %s no esta en T3_horas.csv', [nom ext]); end
hora = hdec(H.hora_archivo(k));
hv = arrayfun(@hdec, Vb.hora);
V = interp1(hv, Vb.vbat_V, min(max(hora, hv(1)), hv(end)));
end

function h = hdec(s)
p = sscanf(char(s), '%d:%d:%d');
if numel(p) < 3, p(3) = 0; end
h = p(1) + p(2)/60 + p(3)/3600;
end

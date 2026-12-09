function p3_tabla()
% P3_TABLA  Tabla modelo contra robot (P3.4) con las validaciones F4 vigentes,
% leidas de datos/D9/procesado/P3/P3_validaciones.mat (validar_F4 con la
% biblioteca actual, que tiene fv e irx en bloques). Regimen: ultimos 8 s.
% Salida: P3_4_modelo_vs_robot.txt (tabla markdown, 2 cifras significativas).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');
S = load(fullfile(dirP, 'P3_validaciones.mat'));
fid = fopen(fullfile(dirP, 'P3_4_modelo_vs_robot.txt'), 'w');
fprintf(fid, 'P3.4 modelo contra robot (%s). robot / sim; regimen = ultimos 8 s; 2 cifras significativas.\n\n', datestr(now));
fprintf(fid, '| Registro | Control | Se cae | theta semiamp. [°] | x semiamp. [mm] | desvío PWM | PWM máx | ciclo lento [s] | banda rápida [Hz] |\n|---|---|---|---|---|---|---|---|---|\n');
for i = 1:numel(S.L)
    V = S.V{i};
    if isempty(V), fprintf(fid, '| %s | (sin validar) |\n', S.L{i}); continue, end
    H = V.H;  a = V.real;  b = V.sim;
    if H.est == 0, e = 'Kalman'; else, e = 'obs.'; end
    if H.modo == 2, c = 'Cascada'; elseif H.k1 > -8, c = 'PD'; elseif H.k1 < -13, c = 'LQR D9'; else, c = 'LQR B'; end
    fv = 0; if isfield(H, 'fv'), fv = H.fv; end
    c = sprintf('%s, fv %g, %s', c, fv, e);
    sc = sprintf('%s / %s', sn(V.cae_real), sn(V.cae_sim));
    if V.cae_real || V.cae_sim
        fprintf(fid, '| %s | %s | %s | máx %s / %s | | | %s / %s | | |\n', strrep(S.L{i}(4:end), '_', '\_'), c, sc, ...
            c2(a.th_max), c2(b.th_max), c2(a.pwm_max), c2(b.pwm_max));
        continue
    end
    fprintf(fid, '| %s | %s | %s | %s / %s | %s / %s | %s / %s | %s / %s | %s / %s | %s / %s |\n', strrep(S.L{i}(4:end), '_', '\_'), c, sc, ...
        c2(a.th_amp), c2(b.th_amp), c2(a.x_amp), c2(b.x_amp), c2(a.pwm_std), c2(b.pwm_std), c2(a.pwm_max), c2(b.pwm_max), ...
        c2(a.per_lento), c2(b.per_lento), c2(1/a.per_rapido), c2(1/b.per_rapido));
end
fclose(fid);
type(fullfile(dirP, 'P3_4_modelo_vs_robot.txt'));
end

function s = sn(b), if b, s = 'sí'; else, s = 'no'; end, end

function s = c2(v)
if ~isfinite(v), s = '-'; return; end
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

%% validar_D4_encoder.m - Capa D4: encoder como lo lee el firmware
% El bloque Encoder de lib_balancin.slx reproduce balancin.ino:
%   - cuadratura 4x con tabla de transiciones (ISR en los dos canales,
%     CHANGE): 7 pulsos x 4 flancos = 28 cuentas por vuelta del MOTOR;
%     cuenta = floor(theta_m / q), q = 2*pi/28 = 0,224 rad
%   - el lazo (TaskControl) lee la cuenta una vez por ciclo, cada Ts
%   - velocidad = (p_k - p_{k-1}) / Ts * 2*pi/28, sin ventana ni filtro
%     (velocidad_firmware.m); omega de rueda = vel/N_REDUCTOR
% No hay nada que identificar (28 cuentas: hoja del encoder y firmware;
% Ts: el del registro). Se valida:
%   1) las metricas de D2/D3 (evaluar_capa) con el simulado cuantizado por
%      el bloque, igual que el medido: si cambian o no
%   2) la secuencia M3 con el estimador del firmware (medido y simulado)
%   3) el ruido de cuantizacion en regimen: medido contra simulado
%   4) la uniformidad de los 4 flancos de cada ciclo del encoder
% Correr desde la raiz del repo:
%   addpath('simulacion/scripts/validacion'); validar_D4_encoder
aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..', '..');
addpath(aqui);
dT3 = fullfile(raiz, 'datos', 'T3');
dOut = fullfile(dT3, 'procesado', 'capas');
q = 2*pi/28;
diary(fullfile(dOut, 'D4_log.txt')); diary on
fprintf('\n===== D4: encoder (%s) =====\n', char(datetime('now')));

%% 1-2) metricas de D2/D3 con el encoder en el simulado
casos = {20, 'sinetapa', 'D2'; 40, 'conetapa', 'D3'};
T = {};
for i = 1:size(casos, 1)
    [cfg, config, capa] = casos{i, :};
    r = load(fullfile(dOut, [capa '_resultado.mat']));
    par = struct('mot', r.par.mot, 'caja20', r.par.caja20, 'encoder', true);
    if cfg == 40, par.etapa = r.par.etapa; end
    for lado = 'LR'
        S0 = r.S1; if lado == 'R', S0 = r.S1R; end      % sin encoder (D2/D3)
        fprintf('\n--- %s %s, motor %s: simulado con encoder ---\n', capa, config, lado);
        S = evaluar_capa(cfg, config, lado, par, 'D4');
        T(end+1, :) = {capa, lado, S0, S}; %#ok<SAGROW>
    end
end
fprintf('\n===== Resumen: metricas sin encoder (D2/D3) -> con encoder (D4) =====\n');
fprintf('%-4s %s | %-15s | %-15s | %-17s | %-17s | %-15s | %s\n', 'capa', 'lado', ...
    'reg max>=40 [%]', 'Tm medio [%]', 'arranque [V]', 'parada [V]', 'seq RMSE [%]', 'seq RMSE fw [%]');
for i = 1:size(T, 1)
    a = T{i, 3}; b = T{i, 4};
    fprintf('%-4s %s    | %5.2f -> %5.2f  | %+5.2f -> %+5.2f | %+.3f -> %+.3f | %+.3f -> %+.3f | %4.2f -> %4.2f  | %s\n', ...
        T{i, 1}, T{i, 2}, a.e_w_max40, b.e_w_max40, a.e_Tm_med, b.e_Tm_med, a.e_arr, b.e_arr, ...
        a.e_par, b.e_par, max(a.seq_rmse_pct), max(b.seq_rmse_pct), mat2str(round(b.seq_rmse_fw_pct, 2)));
end
save(fullfile(dOut, 'D4_resultado.mat'), 'T');

%% 3) ruido de cuantizacion en regimen (estimador del firmware)
% En la secuencia (Ts = 2 ms) y en los escalones (Ts = 1 ms; y remuestreados
% a 5 ms, el Ts por defecto del firmware): desvio estandar de la velocidad
% del firmware en la segunda mitad de cada tramo, en cuentas por ciclo.
% Un encoder ideal da a lo sumo 0,5 cuentas (la cuenta salta entre n y n+1).
fprintf('\n===== Ruido de cuantizacion en regimen (desvio, en cuentas por ciclo) =====\n');
r = load(fullfile(dOut, 'D2_resultado.mat'));
par = struct('mot', r.par.mot, 'caja20', r.par.caja20, 'encoder', true);
arch = {fullfile(dT3, 'T3_seq_sinetapa_d1_01.csv')};
for n = [40 100 200 255]
    arch{end+1} = fullfile(dT3, sprintf('T3_esc_sinetapa_d1_p%d_01.csv', n)); %#ok<SAGROW>
end
R = simular_registros(arch, 20, 'L', par);
fprintf('%-34s %5s %6s %10s %10s %10s %10s\n', 'registro', 'PWM', 'Ts[ms]', 'cuentas/c', 'sd medido', 'sd sim', 'sd teorico');
N3 = [];
for k = 1:numel(R)
    for dec = unique([1, round(0.005/R(k).Ts)])     % Ts del registro y 5 ms
        idx = 1:dec:numel(R(k).t); u = R(k).u(idx);
        dr = [NaN; diff(R(k).c(idx))]; ds = [NaN; diff(R(k).c_sim(idx))];
        cam = [1; find(diff(u) ~= 0) + 1; numel(u) + 1];
        for j = 1:numel(cam) - 1
            i1 = cam(j); i2 = cam(j+1) - 1;
            if u(i1) == 0 || i2 - i1 < 40/dec, continue; end
            m = round((i1 + i2)/2):i2;
            f = mean(dr(m), 'omitnan'); fr = f - floor(f);
            sd_teo = sqrt(fr*(1 - fr));         % salto entre floor(f) y floor(f)+1
            N3(end+1, :) = [u(i1), dec*R(k).Ts*1e3, f, std(dr(m), 'omitnan'), std(ds(m), 'omitnan'), sd_teo]; %#ok<SAGROW>
            fprintf('%-34s %5d %6.0f %10.2f %10.2f %10.2f %10.2f\n', R(k).nombre, N3(end, :));
        end
    end
end
fprintf('Promedio: sd medido %.2f, simulado %.2f, teorico %.2f cuentas por ciclo\n', mean(N3(:, 4:6)));

%% 4) uniformidad de los flancos (escalones lentos a 1 ms, motores L y R)
% Si los 4 flancos de un ciclo (A sube, B sube, A baja, B baja) no estan
% equiespaciados, la cuenta no es floor(theta/q). Se mide el tiempo que la
% cuenta pasa en cada fase (c mod 4) en regimen lento; con flancos
% uniformes cada fase dura 1/4 del ciclo.
fprintf('\n===== Uniformidad de los flancos (fraccion del ciclo por fase c mod 4) =====\n');
Fas = [];
for lado = 'LR'
    for n = [20 30 40]
        for sg = 'pm'
            D = readtable(fullfile(dT3, sprintf('T3_esc_sinetapa_d1_%s%d_01.csv', sg, n)));
            u = D.(['u' lado]); p = D.(['p' lado]); t = D.t_s;
            on = find(u ~= 0); m = on(round(end/2)):on(end);  % segunda mitad del tramo
            c = p(m); tt = t(m);
            ic = find(diff(c) ~= 0) + 1;                       % instante de cada cambio
            if numel(ic) < 12, continue; end
            dur = diff(tt(ic)); fase = mod(c(ic(1:end-1)), 4);
            if any(abs(diff(c)) > 1), continue; end            % solo un flanco por ciclo del lazo
            fr = arrayfun(@(f) mean(dur(fase == f)), 0:3); fr = fr/sum(fr);
            Fas(end+1, :) = fr; %#ok<SAGROW>
            fprintf('%s %s%-3d flancos %3d: fases %s\n', lado, sg, n, numel(ic), mat2str(round(fr, 3)));
        end
    end
end
if ~isempty(Fas)
    fprintf('Desvio de cada fase respecto de 0,25: max %.3f (%.0f %% de un cuarto de ciclo)\n', ...
        max(abs(Fas(:) - 0.25)), 100*max(abs(Fas(:) - 0.25))/0.25);
end

%% figura: secuencia con el estimador del firmware y ruido
r = load(fullfile(dOut, 'D2_resultado.mat'));
Rs = simular_registros({fullfile(dT3, 'T3_seq_sinetapa_d1_01.csv')}, 20, 'L', ...
    struct('mot', r.par.mot, 'caja20', r.par.caja20, 'encoder', true));
s = Rs(1); wr = velocidad_firmware(s.c, s.Ts); ws = velocidad_firmware(s.c_sim, s.Ts);
wc = [NaN; diff(s.th_cont)]/s.Ts;
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 16 16]);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'D4: encoder (28 cuentas/vuelta) y estimador del firmware, N = 20, motor L');
a1 = nexttile; h1 = plot(s.t, wr, '.', 'MarkerSize', 4); hold on; h2 = plot(s.t, ws, '.', 'MarkerSize', 4);
h3 = plot(s.t, wc, 'k-', 'LineWidth', 0.8); grid on; ylabel('\omega_m [rad/s]');
legend([h1 h2 h3], {'medido (firmware)', 'simulado + encoder', 'simulado continuo'}, 'Location', 'best');
title(sprintf('Secuencia M3, Ts = %.0f ms (resolucion %.0f rad/s)', 1e3*s.Ts, q/s.Ts));
a2 = nexttile; plot(s.t, wr, '.-', 'MarkerSize', 6); hold on; plot(s.t, ws, '.-', 'MarkerSize', 6);
plot(s.t, wc, 'k-'); grid on; ylabel('\omega_m [rad/s]');
xl = s.t(find(s.u ~= 0, 1)) + [0.05 0.25]; xlim(xl); title('Detalle del arranque');
nexttile; bar(N3(:, 4:6)); grid on; ylabel('desvio [cuentas/ciclo]');
legend('medido', 'simulado', 'teorico (floor)', 'Location', 'best');
etq = arrayfun(@(i) sprintf('%d/%g', N3(i, 1), N3(i, 2)), 1:size(N3, 1), 'UniformOutput', false);
set(gca, 'XTick', 1:size(N3, 1), 'XTickLabel', etq, 'XTickLabelRotation', 60);
xlabel('PWM / Ts [ms]'); title('Ruido de cuantizacion en regimen');
exportgraphics(f, fullfile(dOut, 'fig_D4_encoder.png'));
exportgraphics(f, fullfile(dOut, 'fig_D4_encoder.pdf'), 'ContentType', 'vector');
close(f);
diary off

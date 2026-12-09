function S = evaluar_capa(cfg, config, lado, par, etiqueta)
% EVALUAR_CAPA  Metricas de una capa del accionamiento contra los criterios
% del plan v3 (tabla "Capa / Magnitud / Criterio"), con los mismos registros
% y el mismo metodo para medido y simulado:
%   - escalones M1 (T3_esc_<config>_d1_*): w de regimen (error < 3 %) y
%     T_m (error < 5 %)
%   - rampas M2 (T3_rampa_<config>_decay1_*): tension de arranque y de
%     parada (+-0,05 V)
%   - secuencia M3 (T3_seq_<config>_d1_*), NO usada para identificar:
%     RMSE de w(t) (< 5 % del rango) y error de regimen por tramo
%   S = evaluar_capa(0, 'desnudoL', 'L', par, 'D1')
% Guarda datos/T3/procesado/capas/<etiqueta>_<config>_<lado>.png y _resumen.txt
% D4: con par.encoder = true el simulado pasa por el bloque Encoder (cuentas
% enteras al periodo del registro), igual que el medido, y la secuencia se
% compara ademas con el estimador del firmware (diferencia de cuentas / Ts,
% velocidad_firmware.m): RMSE "fw".
if nargin < 4, par = struct(); end
usar_enc = isfield(par, 'encoder') && par.encoder;
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
dT3 = fullfile(raiz, 'datos', 'T3');
dOut = fullfile(dT3, 'procesado', 'capas'); if ~isfolder(dOut), mkdir(dOut); end
lista = @(pat) arrayfun(@(d) fullfile(d.folder, d.name), dir(fullfile(dT3, pat)), 'UniformOutput', false);
esc = lista(sprintf('T3_esc_%s_d1_*_01.csv', config));
ram = lista(sprintf('T3_rampa_%s_decay1_*.csv', config));
seq = lista(sprintf('T3_seq_%s_d1_*.csv', config));

% --- escalones
Re = simular_registros(esc, cfg, lado, par);
E = zeros(numel(Re), 7);   % pwm, w_real, w_sim, e_w, Tm_real, Tm_sim, e_Tm
for k = 1:numel(Re)
    r = Re(k); u0 = r.u(find(r.u ~= 0, 1));
    [Tr, wr] = tm_escalon(r.t, r.th, r.u); [Ts_, ws] = tm_escalon(r.t, r.th_sim, r.u);
    E(k, :) = [u0, wr, ws, 100*(ws - wr)/wr, 1e3*Tr, 1e3*Ts_, 100*(Ts_ - Tr)/Tr];
end
E = sortrows(E, 1);
% --- rampas
Rr = simular_registros(ram, cfg, lado, par);
Z = zeros(numel(Rr), 4);
for k = 1:numel(Rr)
    r = Rr(k);
    [a, p] = zona_muerta(r.t, r.th, r.u, r.V_bat); [as, ps] = zona_muerta(r.t, r.th_sim, r.u, r.V_bat);
    Z(k, :) = [a, as, p, ps];
end
% --- secuencia de validacion
Rs = simular_registros(seq, cfg, lado, par);
Q = struct('rmse', {}, 'pct', {}, 'e', {}, 'pct_fw', {});
for k = 1:numel(Rs)
    r = Rs(k);
    wr = velocidad_ventana(r.t, r.th); ws = velocidad_ventana(r.t, r.th_sim);
    ok = isfinite(wr) & isfinite(ws);
    Q(k).rmse = sqrt(mean((wr(ok) - ws(ok)).^2));
    Q(k).pct = 100*Q(k).rmse/(max(wr(ok)) - min(wr(ok)));
    Q(k).e = error_regimen(r.t, r.u, wr, ws);
    Q(k).t = r.t; Q(k).wr = wr; Q(k).ws = ws; Q(k).u = r.u;
    Q(k).pct_fw = NaN;
    if usar_enc   % estimador del firmware sobre cuentas medidas y simuladas
        fr = velocidad_firmware(r.c, r.Ts); fs = velocidad_firmware(r.c_sim, r.Ts);
        okf = isfinite(fr) & isfinite(fs);
        Q(k).rmse_fw = sqrt(mean((fr(okf) - fs(okf)).^2));
        Q(k).pct_fw = 100*Q(k).rmse_fw/(max(wr(ok)) - min(wr(ok)));
        Q(k).wr_fw = fr; Q(k).ws_fw = fs; Q(k).Ts = r.Ts;
    end
end

% --- resumen
gr = abs(E(:,1)) >= 40;     % T_m: |PWM| >= 40 (abajo de eso domina la friccion)
S.etiqueta = etiqueta; S.config = config; S.lado = lado;
S.esc = E; S.zona = Z; S.seq_rmse_pct = [Q.pct]; S.seq_rmse_fw_pct = [Q.pct_fw];
S.e_w_max = max(abs(E(:,4)));          S.e_w_rms = sqrt(mean(E(:,4).^2));
S.e_w_max40 = max(abs(E(gr,4)));
S.e_Tm_max = max(abs(E(gr,7)));        S.e_Tm_med = mean(E(gr,7));
S.Tm_real = mean(E(gr,5));             S.Tm_sim = mean(E(gr,6));
S.e_arr = mean(Z(:,2) - Z(:,1));       S.e_par = mean(Z(:,4) - Z(:,3));
S.e_arr_max = max(abs(Z(:,2) - Z(:,1))); S.e_par_max = max(abs(Z(:,4) - Z(:,3)));
eseq = [Q.e]; S.e_seq_max = max(abs(eseq)); S.e_seq_rms = sqrt(mean(eseq.^2));
txt = {};
txt{end+1} = sprintf('Capa %s, config %s, motor %s (banco N%d)', etiqueta, config, lado, cfg);
txt{end+1} = sprintf('%6s %10s %10s %7s %9s %9s %7s', 'PWM', 'w_real', 'w_sim', 'e_w[%]', 'Tm_real', 'Tm_sim', 'e_Tm[%]');
for k = 1:size(E,1), txt{end+1} = sprintf('%6d %10.1f %10.1f %7.2f %9.1f %9.1f %7.2f', E(k,:)); end %#ok<AGROW>
txt{end+1} = sprintf('Regimen (escalones): |e| max %.2f %% (todos), %.2f %% (|PWM|>=40), rms %.2f %%  [criterio < 3 %%]', S.e_w_max, S.e_w_max40, S.e_w_rms);
txt{end+1} = sprintf('T_m (|PWM|>=40): medido %.1f ms, simulado %.1f ms; error medio %.2f %%, max %.2f %%  [criterio < 5 %%]', S.Tm_real, S.Tm_sim, S.e_Tm_med, S.e_Tm_max);
for k = 1:size(Z,1), txt{end+1} = sprintf('Rampa %-36s arranque %.3f / %.3f V, parada %.3f / %.3f V (medido / sim)', Rr(k).nombre, Z(k,:)); end %#ok<AGROW>
txt{end+1} = sprintf('Zona muerta: error medio arranque %+.3f V (max %.3f), parada %+.3f V (max %.3f)  [criterio +-0,05 V]', S.e_arr, S.e_arr_max, S.e_par, S.e_par_max);
for k = 1:numel(Q), txt{end+1} = sprintf('Secuencia %s: RMSE %.2f %% del rango; regimen por tramo [%%] %s', Rs(k).nombre, Q(k).pct, mat2str(round(Q(k).e,1))); end %#ok<AGROW>
txt{end+1} = sprintf('Secuencia: RMSE max %.2f %%  [criterio < 5 %%]; regimen |e| max %.2f %%, rms %.2f %%', max(S.seq_rmse_pct), S.e_seq_max, S.e_seq_rms);
if usar_enc
    txt{end+1} = sprintf('Encoder (D4): simulado cuantizado por el bloque Encoder; secuencia con el estimador del firmware (Ts = %.0f ms): RMSE %s %% del rango', ...
        1e3*Q(1).Ts, mat2str(round([Q.pct_fw], 2)));
end
fprintf('%s\n', txt{:});
base = sprintf('%s_%s_%s', etiqueta, config, lado);
fid = fopen(fullfile(dOut, [base '_resumen.txt']), 'w'); fprintf(fid, '%s\n', txt{:}); fclose(fid);

% --- figura (medido contra simulado y error)
f = figure('Visible', 'off', 'Position', [50 50 1100 1000]);
tl = tiledlayout(f, 4, 2, 'TileSpacing', 'compact');
title(tl, sprintf('%s: %s, motor %s', etiqueta, config, lado));
nexttile; plot(E(:,1), E(:,2), 'o'); hold on; plot(E(:,1), E(:,3), 'r.', 'MarkerSize', 12);
grid on; xlabel('PWM'); ylabel('\omega_{ss} [rad/s]'); legend('medido', 'simulado', 'Location', 'northwest');
title('Escalones: velocidad de regimen');
nexttile; bar(E(:,1), E(:,4)); hold on; yline([-3 3], 'k--'); grid on; xlabel('PWM'); ylabel('error [%]');
title('Error de regimen (criterio \pm3 %)');
nexttile; plot(E(gr,1), E(gr,5), 'o'); hold on; plot(E(gr,1), E(gr,6), 'r.', 'MarkerSize', 12);
grid on; xlabel('PWM'); ylabel('T_m [ms]'); legend('medido', 'simulado'); title('Constante de tiempo (|PWM| \geq 40)');
nexttile; bar(E(gr,1), E(gr,7)); hold on; yline([-5 5], 'k--'); grid on; xlabel('PWM'); ylabel('error [%]');
title('Error de T_m (criterio \pm5 %)');
q = Q(1);
a1 = nexttile([1 2]); plot(q.t, q.wr, '.', 'MarkerSize', 3); hold on; plot(q.t, q.ws, 'r-');
ylabel('\omega_m [rad/s]'); grid on; legend('medido', 'simulado', 'Location', 'best');
title(sprintf('Secuencia de validacion %s (no usada para ajustar)', strrep(Rs(1).nombre, '_', '\_')));
a2 = nexttile([1 2]); plot(q.t, q.ws - q.wr, 'm-'); grid on;
ylabel('sim - medido [rad/s]'); xlabel('t [s]');
title(sprintf('Error de la secuencia: RMSE %.1f rad/s (%.1f %% del rango)', q.rmse, q.pct));
linkaxes([a1 a2], 'x');
exportgraphics(f, fullfile(dOut, [base '.png'])); close(f);
end

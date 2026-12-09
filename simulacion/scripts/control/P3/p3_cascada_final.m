function p3_cascada_final(solo_yaw)
% p3_cascada_final(true): solo la figura del yaw (log en P3_log_cascada_yaw.txt)
% P3_CASCADA_FINAL  Cascada como control final (5/12).
%  1) validar_F4 de F4_perfil4_01/_02, F4_cascada_carga43_01 y F4_cascada_irx300_01
%     (se agregan a P3_validaciones.mat, para p3_tabla);
%  2) figura compacta, solo robot: cascada (perfil4_01) contra LQR B + fv 25
%     (perfil1_fv25_01): theta (observador), x y PWM L, con tabla (t = 5-20 s);
%  3) yaw con los datos del robot (cascada_girar_01, cascada_secuencia_01):
%     psi de los encoders, psi = r_w (alpha_R - alpha_L) / d_w (lo que ve el lazo;
%     el registro no tiene el giro z, y el patinamiento no se ve).
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts', 'validacion'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');  dF4 = fullfile(raiz, 'datos', 'F4');
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
if nargin < 1, solo_yaw = false; end
if solo_yaw, fid = fopen(fullfile(dirP, 'P3_log_cascada_yaw.txt'), 'w'); else, fid = fopen(fullfile(dirP, 'P3_log_cascada_final.txt'), 'w'); end
lg = @(varargin) fprintf_dos(fid, varargin{:});
lg('P3 cascada final %s\n', datestr(now));

if ~solo_yaw
%% 1) validaciones
S = load(fullfile(dirP, 'P3_validaciones.mat'));  V = S.V;  L = S.L;
nuevos = {'F4_perfil4_01', 'F4_perfil4_02', 'F4_cascada_carga43_01', 'F4_cascada_irx300_01'};
for i = 1:numel(nuevos)
    Vi = validar_F4(fullfile(dF4, [nuevos{i} '.csv']), struct('fig', false));
    Vi = rmfield(Vi, 'o');
    k = find(strcmp(L, nuevos{i}));
    if isempty(k), L = [nuevos(i), L]; V = [{Vi}, V]; else, V{k} = Vi; end  %#ok<AGROW>
end
% la cascada primero
orden = [find(contains(L, 'perfil4') | contains(L, 'cascada')), find(~(contains(L, 'perfil4') | contains(L, 'cascada')))];
L = L(orden);  V = V(orden);
save(fullfile(dirP, 'P3_validaciones.mat'), 'V', 'L');

%% 2) figura: cascada contra directo en el robot
regs = {'F4_perfil4_01', 'Cascada (perfil final)', [0.466 0.674 0.188]; 'F4_perfil1_fv25_01', 'LQR directo B + fv 25', [0 0.447 0.741]};
f = figure('Visible', 'off', 'Position', [0 0 760 560]);
lg('\nRobot, t = 5-20 s: desvio de theta, x min/max, desvio del PWM\n');
for j = 1:2
    [t, th, x, pw] = leer(fullfile(dF4, [regs{j,1} '.csv']));
    r = t >= 5;
    m = {c2(std(th(r))), c2(1e3*min(x(r))), c2(1e3*max(x(r))), c2(std(pw(r)))};
    lg('   %-24s (%s): theta sd %s grados, x %s / %s mm, PWM sd %s\n', regs{j,2}, regs{j,1}(4:end), m{:});
    subplot(4, 2, j); plot(t, th, 'Color', regs{j,3}); grid on; ylim([-6 6]); title(sprintf('%s (%s)', regs{j,2}, strrep(regs{j,1}(4:end), '_', '\_')), 'FontSize', 8);
    if j == 1, ylabel('\theta [°]'); end
    subplot(4, 2, 2 + j); plot(t, 1e3*x, 'Color', regs{j,3}); grid on; ylim([-60 60]); if j == 1, ylabel('x [mm]'); end
    subplot(4, 2, 4 + j); plot(t, pw, 'Color', regs{j,3}); grid on; ylim([-150 150]); xlabel('t [s]'); if j == 1, ylabel('PWM'); end
    ax = subplot(4, 2, 6 + j); axis(ax, 'off');
    text(ax, 0, 0.9, sprintf('desvío de θ      %s°\nx mín / máx      %s / %s mm\ndesvío del PWM   %s', m{:}), ...
        'FontName', 'Consolas', 'FontSize', 9, 'VerticalAlignment', 'top', 'Interpreter', 'none');
end
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
sgtitle('Robot: cascada contra LQR directo (t = 5-20 s para las métricas)', 'FontSize', 9);
guardar(f, dirP, 'P3_cascada_vs_directo_robot');

end
%% 3) yaw con los datos del robot
lg('\nYaw (psi de los encoders, r_w (alpha_R - alpha_L)/d_w; sin el giro z, el patinamiento no se ve)\n');
f = figure('Visible', 'off', 'Position', [0 0 760 260]);
yw = {'F4_cascada_girar_01', 'F4_cascada_secuencia_01'};
titulos = {'girar 90 y girar -90', 'irx 300, girar 90 e irx 300'};
for j = 1:2
    T = readtable(fullfile(dF4, [yw{j} '.csv']));
    ia = find(T.armado == 1 & T.pausa == 0, 1);  t = T.t_s(ia:end) - T.t_s(ia);
    q = 2*pi/(28*N);
    % signo del firmware: + = giro a la izquierda visto desde atras ('girar +90');
    % con las cuentas crudas, r_w (alpha_R - alpha_L)/d_w da el signo opuesto
    psi = -r_w*q*((T.pR(ia:end) - T.pR(ia)) - (T.pL(ia:end) - T.pL(ia)))/d_w*180/pi;
    x = T.x_m(ia:end);
    fin = t >= t(end) - 3;
    [pm, km] = max(abs(psi));
    lg('   %-22s: psi final %s grados (ultimos 3 s: %s a %s), |psi| max %s grados en t = %s s; x final %s mm\n', yw{j}(4:end), ...
        c2(mean(psi(fin))), c2(min(psi(fin))), c2(max(psi(fin))), c2(pm), c2(t(km)), c2(1e3*mean(x(fin))));
    subplot(1, 2, j); yyaxis left; plot(t, psi); ylabel('\psi [°]'); yyaxis right; plot(t, 1e3*x); ylabel('x [mm]');
    grid on; xlabel('t [s]'); title(titulos{j}, 'FontSize', 8);
end
set(findall(f, 'Type', 'axes'), 'FontSize', 8);
guardar(f, dirP, 'P3_cascada_yaw_robot');
fclose(fid);
end

function [t, th, x, pw] = leer(arch)
T = readtable(arch);  ia = find(T.armado == 1 & T.pausa == 0, 1);
t = T.t_s(ia:end) - T.t_s(ia);  th = T.th_rad(ia:end)*180/pi;  x = T.x_m(ia:end);  pw = double(T.uL(ia:end));
end

function s = c2(v)
if ~isfinite(v), s = '-'; return; end
if v == 0, s = '0'; return; end
d = max(0, 1 - floor(log10(abs(v))));
s = strrep(sprintf('%.*f', d, round(v, 2, 'significant')), '.', ',');
end

function guardar(f, d, nombre)
exportgraphics(f, fullfile(d, [nombre '.png']), 'Resolution', 200);
exportgraphics(f, fullfile(d, [nombre '.pdf']), 'ContentType', 'vector');
close(f);
end

function fprintf_dos(fid, varargin)
fprintf(varargin{:});  fprintf(fid, varargin{:});
end

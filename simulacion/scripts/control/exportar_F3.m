function exportar_F3()
% EXPORTAR_F3  Lleva el control de D9 al firmware (F3): escribe
% firmware/balancin/balance_F3_param.h con, para N = 20 y N = 40,
%   - el observador de D8 sin acelerometro (encoder + giro), forma de
%     estimacion actual: Ad (5x5), Bd (5x1), C (2x5), M (5x2), al Ts = 5 ms;
%   - el LQR directo en la forma del firmware (modo 0): k1..k4 en N por
%     unidad de estado y V por N de uF (v por motor = uF * VPORN);
%   - la cascada (modo 2): Ko en rad/s de rueda por unidad de estado;
%   - el PI de D6 y las constantes de la configuracion (r_w, q, signo).
% Todo sale de disenar_D9(cfg) (que usa variables.m): un solo origen.
% Ademas guarda simulacion/datos/F3/diseno_F3.mat (D de las dos
% configuraciones, para las pruebas) y un log con los valores.
% Uso: cd simulacion; addpath('scripts/control'); exportar_F3
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
proy = fullfile(raiz, '..');
addpath(fullfile(raiz, 'scripts', 'control'), fullfile(raiz, 'scripts', 'sensores'));
dirdat = fullfile(raiz, 'datos', 'F3');
if ~exist(dirdat, 'dir'), mkdir(dirdat); end
arch = fullfile(proy, 'firmware', 'balancin', 'balance_F3_param.h');
flog = fopen(fullfile(dirdat, 'exportar_F3_log.txt'), 'w');
lg = @(varargin) fprintf_dos(flog, varargin{:});
lg('exportar_F3 %s\n', datestr(now));

R_TOTAL = 11.65; K_T = 0.00288;        % constantes del firmware (balancin.ino)
txt = {};
txt{end+1} = '// ============================================================';
txt{end+1} = '// balance_F3_param.h  (GENERADO: no editar a mano)';
txt{end+1} = sprintf('// Generado por simulacion/scripts/control/exportar_F3.m el %s', datestr(now, 'yyyy-mm-dd HH:MM'));
txt{end+1} = '// Origen: disenar_D9(cfg) sobre variables.m (D9, anexo).';
txt{end+1} = '// Observador de D8 SIN acelerometro (encoder + giro), Ts = 5 ms, forma de';
txt{end+1} = '// estimacion actual:  xa = xp + M (y - C xp);  xp+ = Ad xa + Bd u.';
txt{end+1} = '// Estado [x (m), x_d (m/s), theta (rad), theta_d (rad/s), b (rad/s)];';
txt{end+1} = '// y = [alpha (rad de rueda respecto del cuerpo), giro (rad/s)]; u = tension';
txt{end+1} = '// media de los motores (V) en el sentido de alpha.';
txt{end+1} = '// LQR (modo 0): uF = -(k1 x + k2 x_d + k3 th + k4 th_d) [N]; v = uF*VPORN [V].';
txt{end+1} = '// Cascada (modo 2): r = -(ko . s) [rad/s de rueda] al PI de D6 (KP, KI).';
txt{end+1} = '// ============================================================';
txt{end+1} = '#pragma once';
txt{end+1} = '#include "balance_F3.h"';
txt{end+1} = '';
txt{end+1} = sprintf('#define F3_TS_S %.4ff   // periodo para el que se calcularon las matrices', 0.005);
txt{end+1} = '';
DD = struct();
for cfg = [20 40]
    D = disenar_D9(cfg);
    if abs(D.Ts - 0.005) > 1e-12, error('D.Ts distinto de 5 ms'); end
    O = D.obs0;
    if size(O.C, 1) ~= 2 || any(O.D(:) ~= 0), error('se esperaba el observador sin acelerometro'); end
    VporN = R_TOTAL*D.r_w/(2*cfg*K_T);
    k = D.K_lqr/VporN;
    if isfield(D, 'firmware') && max(abs(D.firmware.k - k)) > 1e-9, error('gan_firmware no coincide'); end
    Ko = D.cas.Ko;
    sgn = ifelse(cfg == 40, 1, -1);           % kappa_bal de variables.m
    q = 2*pi/(28*cfg);
    DD.(sprintf('N%d', cfg)) = D;
    lg('\n==== N = %d (r_w = %.5f m, q = %.6g rad, signo = %+d)\n', cfg, D.r_w, q, sgn);
    lg('LQR K [V por m, m/s, rad, rad/s] = [%s]\n', sprintf(' %.6g', D.K_lqr));
    lg('firmware k1..k4 [N] = [%s]  (V por N = %.6g)\n', sprintf(' %.6g', k), VporN);
    lg('cascada Ko = [%s]; PI Kp = %.6g, Ki = %.6g\n', sprintf(' %.6g', Ko), D.Kp, D.Ki);
    lg('observador: polos discretos (s) = [%s]\n', sprintf(' %.4g', log(eig(O.Ad - O.Ad*O.M*O.C))/D.Ts));
    n = sprintf('N%d', cfg);
    txt{end+1} = sprintf('// ---- N = %d ----', cfg); %#ok<*AGROW>
    txt{end+1} = sprintf('static const ObsParam OBS_%s = {', n);
    txt{end+1} = ['  { ' strjoin(arrayfun(@(i) fila(O.Ad(i,:)), 1:5, 'UniformOutput', false), ',\n    ') ' },'];
    txt{end+1} = ['  ' fila(O.Bd(:)') ','];
    txt{end+1} = ['  { ' fila(O.C(1,:)) ', ' fila(O.C(2,:)) ' },'];
    txt{end+1} = ['  { ' strjoin(arrayfun(@(i) fila(O.M(i,:)), 1:5, 'UniformOutput', false), ', ') ' }'];
    txt{end+1} = '};';
    txt{end+1} = sprintf('static const float K_FW_%s[4] = %s;   // N por [m, m/s, rad, rad/s]', n, fila(k));
    txt{end+1} = sprintf('static const float VPORN_%s = %.9ef;    // V por N de uF (R_TOTAL r_w/(2 N K_T))', n, VporN);
    txt{end+1} = sprintf('static const float KO_%s[4] = %s;   // rad/s de rueda por [m, m/s, rad, rad/s]', n, fila(Ko));
    txt{end+1} = sprintf('static const float PI_KP_%s_F3 = %.9ef, PI_KI_%s_F3 = %.9ef;', n, D.Kp, n, D.Ki);
    txt{end+1} = sprintf('static const float RW_%s_F3 = %.9ef, Q_%s_F3 = %.9ef, SGN_%s_F3 = %.1ff;', ...
        n, D.r_w, n, q, n, sgn);
    txt{end+1} = '';
end
txt = strrep(txt, '\n', newline);
fid = fopen(arch, 'w');
fprintf(fid, '%s\n', txt{:});
fclose(fid);
save(fullfile(dirdat, 'diseno_F3.mat'), 'DD');
lg('\nEscrito %s\n', arch);
fclose(flog);
end

function s = fila(v)
s = ['{' strjoin(arrayfun(@(x) sprintf('%.9ef', x), v, 'UniformOutput', false), ', ') '}'];
end

function y = ifelse(c, a, b)
if c, y = a; else, y = b; end
end

function fprintf_dos(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

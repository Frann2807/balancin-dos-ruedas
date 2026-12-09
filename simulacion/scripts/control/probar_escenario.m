% PROBAR_ESCENARIO  Simula el balancin con el control cerrado en un escenario
% elegido a mano y grafica theta, x y PWM. Guia: anexo
%
% Uso:
%   1) En MATLAB, abrir este archivo, cambiar los valores de "EDITAR AQUI"
%      y apretar F5 (Run).
%   2) Sin abrir el editor (o desde -batch): definir antes un struct
%      "escenario" con los campos que se quieren cambiar (mismos nombres que
%      abajo) y correr el script. Ejemplo:
%        escenario = struct('th0_grados', 15, 'nombre', 'th0_15');
%        run('scripts/control/probar_escenario.m')
%      Los campos que no se den quedan con el valor de "EDITAR AQUI".
%
% Modelo: simulacion/modelos/balancin.slx (planta no lineal completa: driver,
% motor con friccion, cajas con juego, encoder, IMU con ruido) con el
% control de D9 tal como lo corre el firmware (control_D9_paso.m).

%% ===================== EDITAR AQUI =====================
P.N            = 20;     % reduccion: 20 (sin etapa, la del robot) o 40 (con etapa impresa)
P.control      = 'lqr';  % 'lqr' (LQR directo), 'pd' (PD de angulo + posicion), 'cas' (cascada sobre el PI de velocidad)
P.estimador    = 'obs';  % 'obs' (observador: encoder + giro; el del robot) o 'fw' (Kalman del firmware, rk 0,2)
P.ganancias_k  = [];     % [] = las de D9. Si no, k1..k4 como se cargan desde el celular (modo 0, en N de uF),
                         %      por ejemplo las B: [-11.413 -10.423 -15.655 -1.104]. Solo con 'lqr' o 'pd'.
P.th0_grados   = 5;      % angulo inicial del cuerpo [grados] (+ = inclinado hacia adelante)
P.thd0         = 0;      % velocidad angular inicial del cuerpo [rad/s] (1 rad/s = 57 grados/s)
P.empujon_N    = 0;      % fuerza horizontal en el CM [N] (0 = sin empujon; 0,1 N durante 50 ms = 5 mN s)
P.empujon_t    = 2;      % instante en que empieza el empujon [s]
P.empujon_dur  = 0.05;   % duracion del empujon [s]
P.carga_g      = 0;      % masa agregada arriba del cuerpo [g] (0 = sin carga; la del ensayo: 43)
P.carga_alt_mm = 90;     % altura de la carga sobre el eje de las ruedas [mm] (no medida en el ensayo: 80-100)
P.t_fin        = 10;     % duracion de la simulacion [s]
P.fv_Hz        = 0;      % pasabajos de la tension pedida, como 'fv' del firmware [Hz] (0 = apagado). Solo 'lqr'/'pd'.
P.V_bat        = 8.16;   % tension real de la bateria [V] (el firmware usa la misma)
P.angmax_grados = 30;    % el control frena (se considera caido) si |theta| pasa este angulo; en el robot, 'angmax 30'
P.nombre       = '';     % nombre para guardar la figura (vacio = no se guarda)
%% =======================================================

%% Cambios pasados en "escenario" (opcional)
if exist('escenario', 'var') && isstruct(escenario)
    for f_ = fieldnames(escenario)'
        if ~isfield(P, f_{1}), error('probar_escenario: el campo "%s" no existe. Campos validos: %s', f_{1}, strjoin(fieldnames(P)', ', ')); end
        P.(f_{1}) = escenario.(f_{1});
    end
end
clear escenario   % se usa una sola vez: la corrida siguiente con F5 toma de nuevo "EDITAR AQUI"

%% Validacion de las entradas
es_num = @(v) isnumeric(v) && isscalar(v) && isfinite(v);
if ~ismember(P.N, [20 40]), error('N tiene que ser 20 o 40 (vale %g).', P.N); end
if ~ischar(P.control) || ~ismember(P.control, {'lqr', 'pd', 'cas'}), error('control tiene que ser ''lqr'', ''pd'' o ''cas''.'); end
if ~ischar(P.estimador) || ~ismember(P.estimador, {'obs', 'fw'}), error('estimador tiene que ser ''obs'' o ''fw''.'); end
if ~isempty(P.ganancias_k)
    if ~(isnumeric(P.ganancias_k) && numel(P.ganancias_k) == 4), error('ganancias_k tiene que ser [] o 4 numeros [k1 k2 k3 k4].'); end
    if strcmp(P.control, 'cas'), error('ganancias_k no se usa con la cascada: dejar [].'); end
end
if ~es_num(P.th0_grados) || abs(P.th0_grados) > 60, error('th0_grados tiene que ser un numero entre -60 y 60.'); end
if ~es_num(P.thd0) || abs(P.thd0) > 20, error('thd0 tiene que ser un numero entre -20 y 20 rad/s.'); end
if ~es_num(P.empujon_N) || abs(P.empujon_N) > 5, error('empujon_N tiene que ser un numero entre -5 y 5 N.'); end
if ~es_num(P.empujon_dur) || P.empujon_dur <= 0 || P.empujon_dur > 1, error('empujon_dur tiene que estar entre 0 y 1 s.'); end
if ~es_num(P.t_fin) || P.t_fin < 1 || P.t_fin > 60, error('t_fin tiene que estar entre 1 y 60 s.'); end
if ~es_num(P.empujon_t) || P.empujon_t < 0 || (P.empujon_N ~= 0 && P.empujon_t + P.empujon_dur >= P.t_fin)
    error('empujon_t tiene que ser >= 0 y el empujon tiene que terminar antes de t_fin.'); end
if ~es_num(P.carga_g) || P.carga_g < 0 || P.carga_g > 200, error('carga_g tiene que estar entre 0 y 200 g.'); end
if ~es_num(P.carga_alt_mm) || P.carga_alt_mm < 0 || P.carga_alt_mm > 200, error('carga_alt_mm tiene que estar entre 0 y 200 mm.'); end
if ~es_num(P.fv_Hz) || P.fv_Hz < 0 || P.fv_Hz > 100, error('fv_Hz tiene que estar entre 0 y 100 (0 = apagado).'); end
if P.fv_Hz > 0 && strcmp(P.control, 'cas'), error('fv_Hz solo actua con ''lqr'' o ''pd'' (modo 0 del firmware).'); end
if ~es_num(P.V_bat) || P.V_bat < 5.5 || P.V_bat > 8.5, error('V_bat tiene que estar entre 5,5 y 8,5 V.'); end
if ~es_num(P.angmax_grados) || P.angmax_grados < 5 || P.angmax_grados > 80, error('angmax_grados tiene que estar entre 5 y 80.'); end
if abs(P.th0_grados) >= P.angmax_grados, error('th0_grados (%g) tiene que ser menor que angmax_grados (%g): si no, frena al arrancar.', P.th0_grados, P.angmax_grados); end

%% Preparacion
raiz_ = fullfile(fileparts(which('probar_escenario')), '..', '..');
if isempty(fileparts(which('probar_escenario'))), raiz_ = pwd; end
addpath(fullfile(raiz_, 'scripts'), fullfile(raiz_, 'scripts', 'control'), ...
    fullfile(raiz_, 'scripts', 'validacion'), fullfile(raiz_, 'scripts', 'sensores'));
SD_ = load(fullfile(raiz_, 'datos', 'F3', 'diseno_F3.mat'));   % diseno de D9 (el que usa el firmware)
D_ = SD_.DD.(sprintf('N%d', P.N));
config_N = P.N; variables_silencio = true;
run(fullfile(raiz_, 'variables.m'));                          % parametros nominales (M_p, l_p, J_p, drv, ...)
dv_ = drv; dv_.V_bat = P.V_bat;
cam_ = struct('th0', P.th0_grados*pi/180, 'thd0', P.thd0, 't_fin', P.t_fin, 'drv', dv_);
cc_ = struct('V_bat', P.V_bat, 'ang_max', P.angmax_grados*pi/180);
if P.fv_Hz > 0, cc_.af = exp(-2*pi*P.fv_Hz*D_.Ts); end
cam_.ctrl_cambios = cc_;
if ~isempty(P.ganancias_k)
    vpn_ = D_.firmware.V_por_N;
    cam_.K = P.ganancias_k(:)'*vpn_;                          % k del celular [V por N] -> V
end
if P.empujon_N ~= 0
    cam_.ent_emp = [0 0; P.empujon_t P.empujon_N; P.empujon_t + P.empujon_dur 0];
end
if P.carga_g > 0                                              % carga como masa puntual sobre el eje
    mc_ = P.carga_g/1000;  hc_ = P.carga_alt_mm/1000;
    Mp2_ = M_p + mc_;  lp2_ = (M_p*l_p + mc_*hc_)/Mp2_;
    cam_.M_tot = M_tot + mc_;  cam_.M_p = Mp2_;  cam_.l_p = lp2_;
    cam_.J_p = J_p + M_p*(l_p - lp2_)^2 + mc_*(hc_ - lp2_)^2;  % respecto del CM nuevo (Steiner)
end

%% Simulacion
fprintf('\nprobar_escenario: N = %d, %s + %s, th0 = %g grados, thd0 = %g rad/s, empujon %g N x %g s (%.1f mN s) en t = %g s,\n', ...
    P.N, P.control, P.estimador, P.th0_grados, P.thd0, P.empujon_N, P.empujon_dur, 1e3*P.empujon_N*P.empujon_dur*(P.empujon_N ~= 0), P.empujon_t);
fprintf('                  carga %g g a %g mm, fv %g Hz, V_bat %.2f V, %g s. Simulando...\n', P.carga_g, P.carga_alt_mm, P.fv_Hz, P.V_bat, P.t_fin);
tic_ = tic;
dir0_ = pwd;  cd(raiz_);                                       % la cache de Simulink (slprj) queda en simulacion/
try
    o_ = simular_D9(D_, P.control, P.estimador, cam_);
catch err_
    cd(dir0_);  rethrow(err_);
end
cd(dir0_);
t_ = o_.theta.t;  th_ = o_.theta.y*180/pi;                    % theta verdadero (el de la planta)
x_ = r_w*interp1(o_.alpha.t, o_.alpha.y, t_, 'previous', 'extrap') + r_w*o_.theta.y;   % x de la rueda [m]
pw_ = interp1(o_.pwm.t, o_.pwm.y(:, 1), t_, 'previous', 'extrap');
cy_ = o_.ctrl.y;  kf_ = find(cy_(:, 7) > 0, 1);
% se cae = el control frena (|theta estimado| > angmax, como el firmware) o el
% cuerpo pasa angmax. Despues de caerse la planta sigue girando: las metricas
% se calculan hasta ese instante.
k1_ = find(abs(th_) > P.angmax_grados, 1);
cae_ = ~isempty(kf_) || ~isempty(k1_);
hasta_ = true(size(t_));  t_cae_ = NaN;
if cae_
    t_cae_ = inf;
    if ~isempty(k1_), t_cae_ = t_(k1_); end
    if ~isempty(kf_), t_cae_ = min(t_cae_, o_.ctrl.t(kf_)); end
    hasta_ = t_ <= t_cae_;
end

%% Resumen
reg_ = t_ >= max(0, P.t_fin - 5);                               % regimen: ultimos 5 s
fprintf('Listo en %.0f s.\n', toc(tic_));
if cae_
    fprintf('RESULTADO: SE CAE en t = %.2f s (|theta| pasa %g grados: el control frena).\n', t_cae_, P.angmax_grados);
else
    fprintf('RESULTADO: BALANCEA los %g s.\n', P.t_fin);
end
fprintf('  theta maximo           %.1f grados\n', max(abs(th_(hasta_))));
fprintf('  x maximo               %.0f mm\n', 1e3*max(abs(x_(hasta_))));
fprintf('  PWM maximo             %.0f de 255 (saturado el %.1f %% del tiempo)\n', max(abs(pw_(hasta_))), 100*mean(abs(pw_(hasta_)) >= 255));
if ~cae_
    fprintf('  En regimen (ultimos 5 s): theta +-%.1f grados, x +-%.0f mm alrededor de %.0f mm, desvio del PWM %.0f\n', ...
        (max(th_(reg_)) - min(th_(reg_)))/2, 1e3*(max(x_(reg_)) - min(x_(reg_)))/2, 1e3*mean(x_(reg_)), std(pw_(reg_)));
    fprintf('  (los ciclos limite tienen ~10 %% de incertidumbre numerica: citar con 2 cifras)\n');
end

%% Figura
fg_ = figure('Name', 'probar_escenario', 'Position', [100 80 900 700]);
if cae_, ct_ = [0.8 0.1 0.1]; else, ct_ = [0 0.447 0.741]; end
subplot(3, 1, 1); plot(t_(hasta_), th_(hasta_), 'Color', ct_); grid on; ylabel('\theta [grados]');
if cae_, xline(t_cae_, 'r--', 'se cae'); res_ = 'SE CAE'; else, res_ = 'balancea'; end
title(sprintf('N = %d, %s + %s, th0 %g°, thd0 %g rad/s, empujón %g N × %g s, carga %g g, fv %g Hz: %s', ...
    P.N, upper(P.control), P.estimador, P.th0_grados, P.thd0, P.empujon_N, P.empujon_dur, P.carga_g, P.fv_Hz, res_), 'FontSize', 9);
if P.empujon_N ~= 0, xline(P.empujon_t, 'k:', 'empujón'); end
subplot(3, 1, 2); plot(t_(hasta_), 1e3*x_(hasta_), 'Color', ct_); grid on; ylabel('x [mm]');
subplot(3, 1, 3); plot(t_(hasta_), pw_(hasta_), 'Color', ct_); grid on; ylabel('PWM (L)'); xlabel('t [s]'); ylim([-270 270]);
for a_ = findobj(fg_, 'Type', 'axes')', xlim(a_, [0 P.t_fin]); end
yline([-255 255], 'k:');
if ~isempty(P.nombre)
    dsal_ = fullfile(raiz_, 'datos', 'D9', 'procesado', 'escenarios');
    if ~exist(dsal_, 'dir'), mkdir(dsal_); end
    exportgraphics(fg_, fullfile(dsal_, [P.nombre '.png']), 'Resolution', 130);
    fprintf('Figura guardada en simulacion/datos/D9/procesado/escenarios/%s.png\n', P.nombre);
end
clear escenario

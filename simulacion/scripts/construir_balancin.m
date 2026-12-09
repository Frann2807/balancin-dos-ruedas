%% construir_balancin.m - Modelo del balancin sin control (plan v3, D7)
% Genera simulacion/modelos/balancin.slx con bloques ENLAZADOS a
% lib_balancin.slx (los mismos del banco del motor) y agrega a la biblioteca,
% si faltan, dos bloques nuevos:
%   "Juego (backlash)"  contacto entre la salida de la transmision y la rueda
%   "Cuerpo y ruedas"   cuerpo (pendulo) + ruedas, en el piso o colgado del eje
% y una salida "tau_m" (par del motor menos su friccion) en el Motor CC, que
% hace falta para la reaccion sobre el cuerpo (los bancos no la usan).
%
% Cadena por lado (L y R, cada uno con su juego):
%   PWM -> Driver -> Motor CC -> Caja 1:20 -> Etapa 1:2 (o puenteada, N = 20)
%       -> Juego -> rueda (comun a los dos lados: modelo plano, sin giro en yaw)
%
% Coordenadas (anexo):
%   theta  pitch del cuerpo (0 vertical, + hacia +x; colgado: theta ~ pi)
%   phi    angulo absoluto de las ruedas; en el piso x = r_w phi (sin deslizar)
%   alpha  = phi - theta, giro de la rueda RELATIVO al cuerpo
%   beta   = kappa theta_out/N: salida de la transmision relativa al cuerpo,
%          en el mismo sentido que alpha. kappa = -1 sin etapa, +1 con etapa
%          (M4: el par externo de la etapa invierte el sentido; el encoder
%          cuenta + con PWM +)
%   Delta  = alpha - beta, posicion dentro del juego (|Delta| <= juego/2: sin
%          contacto, no se transmite par)
% Rotor: gira respecto del cuerpo; su velocidad absoluta es theta_dot +
% rho*omega_m, con rho = +-1 el sentido fisico del rotor respecto del eje de
% las ruedas (no se midio; M6 lo decide, ver validar_D7_balancin.m).
%   Motor:  J (dw_m/dt + rho theta_dd) = tau_m - tau_in      (tau_m = k_t i - tau_f)
%   Cuerpo: recibe -tau_c (reaccion del contacto) y -rho(tau_m - tau_in)
%           (lo que cambia el momento angular del rotor)
%
% D8 (sensores y estimador, anexo) agrega, si faltan:
%   salida "x_dd" en "Cuerpo y ruedas" (aceleracion del eje: s r_w phi_dd)
%   "IMU MPU6050"                   (sensor) giro y acelerometro en el punto de montaje
%   "Estimador (firmware)"          (control) un ciclo de TaskControl, linea por linea
%   "Observador de estado completo" (control) Kalman de regimen sobre el modelo lineal
% Son derivaciones (no realimentan la planta): no cambian lo validado en D7.
% rehacer_D8 = true (en el workspace) borra y vuelve a crear solo esos bloques.
%
% D9 (control, anexo) agrega, si falta:
%   "Control del balancin (firmware)" (control) un ciclo del control como en
%       el firmware (F3): estimacion (Kalman del firmware u observador de D8),
%       ley directa (v = -K s) o cascada (r = -K s al PI de D6), PWM entero.
%       Su PWM se SUMA al de ent_pwm. Con ctrl.modo = 0 da 0: D7 y D8 no cambian.
%   en balancin.slx: entrada "Empujon" (ent_emp, fuerza horizontal en el CM):
%       F x_cm -> par F s r_w sobre las ruedas y F (s r_w + l_p cos(theta))
%       sobre el cuerpo (trabajo virtual: x_cm = s r_w phi + l_p sin(theta)).
% rehacer_D9 = true borra y vuelve a crear solo ese bloque.
%
% Correr desde la raiz del repo:  addpath('simulacion/scripts'); construir_balancin

aqui = fileparts(mfilename('fullpath'));
dirMod = fullfile(aqui, '..', 'modelos');
addpath(dirMod);
addpath(fullfile(aqui, 'sensores'), fullfile(aqui, 'control'));
if ~exist('rehacer_D8', 'var'), rehacer_D8 = false; end
if ~exist('rehacer_D9', 'var'), rehacer_D9 = false; end
mdl = 'balancin';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if bdIsLoaded('lib_balancin'), close_system('lib_balancin', 0); end
actualizar_lib(dirMod, rehacer_D8, rehacer_D9);
desagregar_lib(dirMod);   % 2/12: expresiones Fcn -> bloques elementales, colores pastel
armar_balancin(mdl, dirMod);
fprintf('balancin.slx generado en %s\n', dirMod);

%% ================= biblioteca =================
function actualizar_lib(dirMod, rehacer_D8, rehacer_D9)
lib = 'lib_balancin';
load_system(fullfile(dirMod, [lib '.slx']));
set_param(lib, 'Lock', 'off');
col = colores_balancin();
cambio = false;
% 1) Motor CC: salida tau_m = k_t i - tau_f (sin la carga)
m = [lib '/Motor CC'];
if getSimulinkBlockHandle([m '/tau_m']) < 0
    B(m, 'simulink/Math Operations/Sum', 'Torque motor', 'Inputs', '+-');
    B(m, 'simulink/Sinks/Out1', 'tau_m');
    L(m, 'k_t/1', 'Torque motor/1', '');
    L(m, 'Friccion/1', 'Torque motor/2', '');
    L(m, 'Torque motor/1', 'tau_m/1', 'tau_m');
    set_param([m '/Torque motor'], 'Position', [520 330 550 360]);
    set_param([m '/tau_m'], 'Position', [600 338 630 352]);
    cambio = true;
end
% 2) Juego (backlash)
if getSimulinkBlockHandle([lib '/Juego (backlash)']) < 0
    lib_juego(lib, col);
    set_param([lib '/Juego (backlash)'], 'Position', [40 200 160 300]);
    cambio = true;
end
% 3) Cuerpo y ruedas
if getSimulinkBlockHandle([lib '/Cuerpo y ruedas']) < 0
    lib_cuerpo(lib, col);
    set_param([lib '/Cuerpo y ruedas'], 'Position', [210 200 330 300]);
    cambio = true;
end
% 4) D8: aceleracion del eje en "Cuerpo y ruedas" (para la IMU)
c = [lib '/Cuerpo y ruedas'];
if getSimulinkBlockHandle([c '/x_dd out']) < 0
    B(c, 'simulink/Math Operations/Gain', 'x_dd', 'Gain', 's*r_w');
    B(c, 'simulink/Sinks/Out1', 'x_dd out');
    L(c, 'phi_dd/1', 'x_dd/1', '');
    L(c, 'x_dd/1', 'x_dd out/1', 'x_dd');
    cambio = true;
end
% 5-7) D8: IMU, estimador del firmware y observador
nuevos = {'IMU MPU6050', @lib_imu, [380 200 500 300];
          'Estimador (firmware)', @lib_estimador, [550 200 670 300];
          'Observador de estado completo', @lib_observador, [720 200 840 300]};
for k = 1:size(nuevos, 1)
    b = [lib '/' nuevos{k,1}];
    if rehacer_D8 && getSimulinkBlockHandle(b) > 0, delete_block(b); end
    if getSimulinkBlockHandle(b) < 0
        nuevos{k,2}(lib, col);
        set_param(b, 'Position', nuevos{k,3});
        cambio = true;
    end
end
% 8) D9: control del balancin
b = [lib '/Control del balancin (firmware)'];
if rehacer_D9 && getSimulinkBlockHandle(b) > 0, delete_block(b); end
if getSimulinkBlockHandle(b) < 0
    lib_control(lib, col);
    set_param(b, 'Position', [890 200 1010 300]);
    cambio = true;
end
if cambio, save_system(lib); end
close_system(lib, 0);
end

function lib_control(lib, col)
% Control del balancin (D9), un ciclo como en el firmware (F3):
% control/control_D9_paso.m. Entradas: salida del Estimador (firmware), IMU y
% cuentas. Salidas: PWM L y R (enteros, +-255) y un vector de diagnostico.
s = [lib '/Control del balancin (firmware)'];
add_block('built-in/Subsystem', s);
nom_in = {'thetaP', 'thetaPDot', 'ax_g', 'az_g', 'gy_dps', 'cuentas L', 'cuentas R'};
for k = 1:7, B(s, 'simulink/Sources/In1', nom_in{k}); end
B(s, 'simulink/Discrete/Zero-Order Hold', 'Lectura L', 'SampleTime', 'Ts');
B(s, 'simulink/Discrete/Zero-Order Hold', 'Lectura R', 'SampleTime', 'Ts');
codigo = strjoin({
    'function [pwmL, pwmR, dbg] = fcn(thetaP, thetaPDot, ax_g, az_g, gy_dps, pL, pR, ctrl, Ts)'
    '% Un ciclo del control del balancin: control/control_D9_paso.m'
    'persistent c'
    'if isempty(c), c = control_D9_inicio(ctrl, pL, pR, ax_g, az_g); end'
    '[c, pwm, dbg] = control_D9_paso(c, thetaP, thetaPDot, ax_g, az_g, gy_dps, pL, pR, ctrl, Ts);'
    'pwmL = pwm(1); pwmR = pwm(2);'
    'end'}, newline);
mfun(s, 'TaskControl D9', codigo, {'ctrl', 'Ts'}, 'Ts');
nom_out = {'pwmL', 'pwmR', 'dbg'};
for k = 1:3, B(s, 'simulink/Sinks/Out1', nom_out{k}); end
for k = 1:5, L(s, [nom_in{k} '/1'], ['TaskControl D9/' num2str(k)], nom_in{k}); end
L(s, 'cuentas L/1', 'Lectura L/1', 'pL'); L(s, 'Lectura L/1', 'TaskControl D9/6', '');
L(s, 'cuentas R/1', 'Lectura R/1', 'pR'); L(s, 'Lectura R/1', 'TaskControl D9/7', '');
for k = 1:3, L(s, ['TaskControl D9/' num2str(k)], [nom_out{k} '/1'], nom_out{k}); end
ordenar(s);
mascara(s, 'Control del balancin (firmware)', ...
    ['Control del balancin (D9) como en el firmware: estimacion (Kalman del firmware o ' ...
     'observador de D8), ley directa v = -K s o cascada r = -K s al PI de velocidad de D6, ' ...
     'saturacion y truncado del PWM, freno si |theta| > angMax. ctrl.modo = 0: apagado (PWM 0). ' ...
     'Corre cada Ts. Control/estimacion.'], ...
    {'ctrl', 'Controlador (struct ctrl de variables.m, seccion 8)', 'ctrl'; 'Ts', 'Periodo [s]', 'Ts_imu'});
set_param(s, 'BackgroundColor', col.control);
end

function lib_imu(lib, col)
% MPU-6050 montado a h del eje, sobre el eje del cuerpo (x a lo largo del
% cuerpo, z al frente). Fuerza especifica en el punto de montaje (aceleracion
% del punto menos la gravedad), en ejes del cuerpo y en g:
%   f_x = ( x_dd sin(th) - h th_d^2 + g cos(th) )/g
%   f_z = ( x_dd cos(th) + h th_dd  - g sin(th) )/g
% (quieto: f_x = cos th, f_z = -sin th -> -atan2(f_z, f_x) = th)
% Giro: th_d [dps] + sesgo crudo. Cada canal: DLPF (primer orden) -> muestreo
% cada Ts -> + ruido blanco -> saturacion del rango -> cuantizacion del LSB.
% Despues, lo que hace mpuLeer: restar el sesgo calibrado al arranque
% (b_g - b_res: queda b_res) y los offsets del acel (0 en la simulacion).
s = [lib '/IMU MPU6050'];
add_block('built-in/Subsystem', s);
B(s, 'simulink/Sources/In1', 'theta');
B(s, 'simulink/Sources/In1', 'theta_d');
B(s, 'simulink/Sources/In1', 'theta_dd');
B(s, 'simulink/Sources/In1', 'x_dd');
B(s, 'simulink/Signal Routing/Mux', 'Mux', 'Inputs', '4');
B(s, 'simulink/User-Defined Functions/Fcn', 'f_x', 'Expr', '(u(4)*sin(u(1)) - h*u(2)^2 + g*cos(u(1)))/g');
B(s, 'simulink/User-Defined Functions/Fcn', 'f_z', 'Expr', '(u(4)*cos(u(1)) + h*u(3) - g*sin(u(1)))/g');
B(s, 'simulink/Math Operations/Gain', 'a dps', 'Gain', '180/pi');
B(s, 'simulink/Sources/Constant', 'Sesgo crudo', 'Value', 'b_g');
B(s, 'simulink/Math Operations/Sum', 'Giro crudo', 'Inputs', '++');
L(s, 'theta/1', 'Mux/1', 'theta'); L(s, 'theta_d/1', 'Mux/2', 'theta_d');
L(s, 'theta_dd/1', 'Mux/3', 'theta_dd'); L(s, 'x_dd/1', 'Mux/4', 'x_dd');
L(s, 'Mux/1', 'f_x/1', ''); L(s, 'Mux/1', 'f_z/1', '');
L(s, 'theta_d/1', 'a dps/1', ''); L(s, 'a dps/1', 'Giro crudo/1', '');
L(s, 'Sesgo crudo/1', 'Giro crudo/2', '');
% canal: fuente, nombre, sigma, LSB, rango, lo que resta mpuLeer, semilla
canales = {'f_x', 'a_x', 'sig_a', 'lsb_a', 'sat_a', '0', 'semilla+1';
           'f_z', 'a_z', 'sig_a', 'lsb_a', 'sat_a', '0', 'semilla+2';
           'Giro crudo', 'g_y', 'sig_g*180/pi', 'lsb_g', 'sat_g', 'b_g - b_res', 'semilla'};
nom_out = {'ax_g', 'az_g', 'gy_dps'};
for k = 1:3
    c = canales(k,:); X = c{2};
    B(s, 'simulink/Continuous/Transfer Fcn', ['DLPF ' X], 'Numerator', '1', 'Denominator', '[tau_f 1]');
    B(s, 'simulink/Discrete/Zero-Order Hold', ['Muestreo ' X], 'SampleTime', 'Ts');
    B(s, 'simulink/Sources/Random Number', ['Ruido ' X], 'Mean', '0', ...
        'Variance', ['(ruido*' c{3} ')^2'], 'Seed', c{7}, 'SampleTime', 'Ts');
    B(s, 'simulink/Math Operations/Sum', ['Mas ruido ' X], 'Inputs', '++');
    B(s, 'simulink/Discontinuities/Saturation', ['Rango ' X], 'UpperLimit', c{5}, 'LowerLimit', ['-' c{5}]);
    B(s, 'simulink/Discontinuities/Quantizer', ['LSB ' X], 'QuantizationInterval', c{4});
    B(s, 'simulink/Math Operations/Bias', ['mpuLeer ' X], 'Bias', ['-(' c{6} ')']);
    B(s, 'simulink/Sinks/Out1', nom_out{k});
    L(s, [c{1} '/1'], ['DLPF ' X '/1'], '');
    L(s, ['DLPF ' X '/1'], ['Muestreo ' X '/1'], '');
    L(s, ['Muestreo ' X '/1'], ['Mas ruido ' X '/1'], '');
    L(s, ['Ruido ' X '/1'], ['Mas ruido ' X '/2'], '');
    L(s, ['Mas ruido ' X '/1'], ['Rango ' X '/1'], '');
    L(s, ['Rango ' X '/1'], ['LSB ' X '/1'], '');
    L(s, ['LSB ' X '/1'], ['mpuLeer ' X '/1'], ['crudo ' X]);
    L(s, ['mpuLeer ' X '/1'], [nom_out{k} '/1'], nom_out{k});
end
ordenar(s);
mascara(s, 'IMU MPU6050', ...
    ['MPU-6050 a h del eje: giro (pitch) y acelerometro (gravedad + aceleracion del ' ...
     'punto de montaje), con DLPF, muestreo cada Ts, ruido, saturacion y LSB del rango ' ...
     'configurado, y la resta del sesgo calibrado (mpuLeer). Entradas: theta, theta_d, ' ...
     'theta_dd, x_dd (aceleracion del eje). Salidas: ax_g, az_g [g], gy_dps [dps]. Sensor.'], ...
    {'h', 'Eje - IMU [m] (T1)', 'imu.h'; 'Ts', 'Periodo de lectura [s]', 'Ts_imu';
     'g', 'Gravedad [m/s2]', 'g'; 'tau_f', 'DLPF, constante de tiempo [s]', 'imu.tau_f';
     'sig_g', 'Ruido del giro [rad/s] (ensayo E)', 'imu.sig_g';
     'sig_a', 'Ruido del acel [g] (hoja de datos)', 'imu.sig_a';
     'b_g', 'Sesgo crudo del giro [dps] (ensayo E)', 'imu.b_g';
     'b_res', 'Sesgo residual despues de calibrar [dps]', 'imu.b_res';
     'lsb_g', 'LSB del giro [dps]', 'imu.lsb_g'; 'lsb_a', 'LSB del acel [g]', 'imu.lsb_a';
     'sat_g', 'Rango del giro [dps]', 'imu.sat_g'; 'sat_a', 'Rango del acel [g]', 'imu.sat_a';
     'ruido', '1 = ruido activo', 'imu.ruido'; 'semilla', 'Semilla del ruido', 'imu.semilla'});
set_param(s, 'BackgroundColor', col.sensor);
end

function lib_estimador(lib, col)
% Un ciclo de TaskControl de balancin.ino (MPU + Kalman/complementario y la
% compensacion con los encoders), linea por linea: sensores/estimador_firmware.m
% (el mismo codigo que usa la validacion con los registros del robot).
s = [lib '/Estimador (firmware)'];
add_block('built-in/Subsystem', s);
nom_in = {'ax_g', 'az_g', 'gy_dps', 'cuentas L', 'cuentas R'};
for k = 1:5, B(s, 'simulink/Sources/In1', nom_in{k}); end
B(s, 'simulink/Discrete/Zero-Order Hold', 'Lectura L', 'SampleTime', 'Ts');
B(s, 'simulink/Discrete/Zero-Order Hold', 'Lectura R', 'SampleTime', 'Ts');
codigo = strjoin({
    'function [thetaP, thetaPDot, angAccel, biasK, xddEst] = fcn(ax_g, az_g, gy_dps, pL, pR, kal, Ts, N_red, r_rueda, cuentas_rev)'
    '% Un ciclo de TaskControl (balancin.ino): sensores/estimador_firmware.m'
    'persistent e'
    'p = struct(''Ts'', Ts, ''filtro'', kal.filtro, ''qang'', kal.qang, ''qbias'', kal.qbias, ''rk'', kal.rk, ...'
    '    ''alphaF'', kal.alphaF, ''comp'', kal.comp, ''invAng'', kal.invAng, ''invGiro'', kal.invGiro, ...'
    '    ''trim'', kal.trim, ''offTilt'', kal.offTilt, ''ang0'', kal.ang0, ''bias0'', kal.bias0, ...'
    '    ''dir'', kal.dir, ''N'', N_red, ''R_WHEEL'', r_rueda, ''CUENTAS_REV'', cuentas_rev);'
    'if isempty(e), e = estimador_firmware_inicio(p, pL, pR); end'
    '[e, out] = estimador_firmware(e, ax_g, az_g, gy_dps, pL, pR, p);'
    'thetaP = out(1); thetaPDot = out(2); angAccel = out(3); biasK = out(4); xddEst = out(5);'
    'end'}, newline);
mfun(s, 'TaskControl', codigo, {'kal', 'Ts', 'N_red', 'r_rueda', 'cuentas_rev'}, 'Ts');
nom_out = {'thetaP', 'thetaPDot', 'angAccel', 'biasK', 'xddEst'};
for k = 1:5, B(s, 'simulink/Sinks/Out1', nom_out{k}); end
for k = 1:3, L(s, [nom_in{k} '/1'], ['TaskControl/' num2str(k)], nom_in{k}); end
L(s, 'cuentas L/1', 'Lectura L/1', 'pL'); L(s, 'Lectura L/1', 'TaskControl/4', '');
L(s, 'cuentas R/1', 'Lectura R/1', 'pR'); L(s, 'Lectura R/1', 'TaskControl/5', '');
for k = 1:5, L(s, ['TaskControl/' num2str(k)], [nom_out{k} '/1'], nom_out{k}); end
ordenar(s);
mascara(s, 'Estimador (firmware)', ...
    ['Estimador del angulo de balancin.ino (TaskControl), linea por linea: Kalman de 2 estados ' ...
     '(filtro 0), solo giro (1) o complementario (2), con la compensacion xdd_est/g de los encoders. ' ...
     'Corre cada Ts. Salidas: thetaP [rad], thetaPDot [rad/s], angulo del acel [rad], sesgo [rad/s], ' ...
     'xdd_est [m/s2]. Control/estimacion.'], ...
    {'kal', 'Parametros del firmware (struct kal de variables.m)', 'kal';
     'Ts', 'Periodo del lazo [s]', 'Ts_imu'; 'N_red', 'Reduccion total N', 'N';
     'r_rueda', 'Radio de rueda [m]', 'r_w'; 'cuentas_rev', 'Cuentas por vuelta del motor', 'enc.cuentas_rev'});
set_param(s, 'BackgroundColor', col.control);
end

function lib_observador(lib, col)
% Observador de estado completo (D8): Kalman de regimen sobre el modelo lineal
% (disenar_D8_observador.m), estimacion actual (sensores/observador_paso.m).
% Mediciones: alpha del encoder (promedio L, R, desde el arranque), giro y
% theta_acc = -atan2(a_z, a_x) - offTilt. Entrada: tension media [V].
s = [lib '/Observador de estado completo'];
add_block('built-in/Subsystem', s);
nom_in = {'V', 'ax_g', 'az_g', 'gy_dps', 'cuentas L', 'cuentas R'};
for k = 1:6, B(s, 'simulink/Sources/In1', nom_in{k}); end
B(s, 'simulink/Discrete/Zero-Order Hold', 'Lectura V', 'SampleTime', 'Ts');
B(s, 'simulink/Discrete/Zero-Order Hold', 'Lectura L', 'SampleTime', 'Ts');
B(s, 'simulink/Discrete/Zero-Order Hold', 'Lectura R', 'SampleTime', 'Ts');
codigo = strjoin({
    'function z = fcn(V, ax_g, az_g, gy_dps, pL, pR, obs, signo, offTilt, th0)'
    '% z = [x; x_d; theta; theta_d; b]: estimacion actual (sensores/observador_paso.m)'
    'persistent xp c0'
    'if isempty(xp), xp = [obs.r_w*th0; 0; th0; 0; 0]; c0 = (pL + pR)/2; end'
    'alpha = signo*((pL + pR)/2 - c0)*obs.q_alpha;'
    'y = [alpha; gy_dps*pi/180; -atan2(az_g, ax_g) - offTilt];'
    '[xp, z] = observador_paso(xp, signo*V, y, obs);'
    'end'}, newline);
mfun(s, 'Observador', codigo, {'obs', 'signo', 'offTilt', 'th0'}, 'Ts');
B(s, 'simulink/Sinks/Out1', 'z');
L(s, 'V/1', 'Lectura V/1', 'V'); L(s, 'Lectura V/1', 'Observador/1', '');
L(s, 'ax_g/1', 'Observador/2', 'ax_g'); L(s, 'az_g/1', 'Observador/3', 'az_g');
L(s, 'gy_dps/1', 'Observador/4', 'gy_dps');
L(s, 'cuentas L/1', 'Lectura L/1', 'pL'); L(s, 'Lectura L/1', 'Observador/5', '');
L(s, 'cuentas R/1', 'Lectura R/1', 'pR'); L(s, 'Lectura R/1', 'Observador/6', '');
L(s, 'Observador/1', 'z/1', 'z');
ordenar(s);
mascara(s, 'Observador de estado completo', ...
    ['Kalman de regimen sobre el modelo lineal (seccion 4 de variables.m) con el sesgo del giro ' ...
     'como estado; usa el acelerometro como lo que mide (theta - (x_dd + h theta_dd)/g). ' ...
     'Salida z = [x; x_d; theta; theta_d; b]. No esta en el firmware (F3). Control/estimacion.'], ...
    {'obs', 'Observador (disenar_D8_observador.m)', 'obs'; 'Ts', 'Periodo [s]', 'Ts_imu';
     'signo', 'Sentido encoder/tension respecto de alpha', 'kappa_bal';
     'offTilt', 'Cero del acelerometro [rad]', 'kal.offTilt'; 'th0', 'theta inicial supuesto [rad]', 'kal.ang0'});
set_param(s, 'BackgroundColor', col.control);
end

function mfun(sys, nombre, codigo, params, Ts)
% Bloque MATLAB Function con el codigo dado; params pasan a ser parametros
% (los toma de la mascara del subsistema) y corre cada Ts.
blk = [sys '/' nombre];
add_block('simulink/User-Defined Functions/MATLAB Function', blk);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = codigo;
for k = 1:numel(params)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', params{k});
    d.Scope = 'Parameter';
end
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = Ts;
end

function lib_juego(lib, col)
% Contacto entre la salida de la transmision (beta) y la rueda (alpha):
%   Delta = alpha - beta;  e = zona muerta(Delta, +-juego/2)
%   e = 0 (en el hueco): tau_c = 0
%   e ~= 0 (en contacto): tau_c = -(k_c e + c_c dDelta/dt), solo si empuja
% tau_c: par que la transmision le hace a la rueda (sentido de alpha).
% k_c y c_c NO son parametros del robot: implementan un contacto rigido y sin
% rebote (choque plastico). Se eligen altos y se verifica que el resultado no
% depende de ellos (validar_D7_balancin.m). El unico parametro fisico es el juego.
s = [lib '/Juego (backlash)'];
add_block('built-in/Subsystem', s);
B(s, 'simulink/Sources/In1', 'Delta');
B(s, 'simulink/Sources/In1', 'dDelta');
B(s, 'simulink/Discontinuities/Dead Zone', 'Hueco del juego', ...
    'LowerValue', '-juego/2', 'UpperValue', 'juego/2');
B(s, 'simulink/Signal Routing/Mux', 'Mux', 'Inputs', '2');
% (x + |x|)/2 = max(x, 0): el contacto solo empuja, no tira
B(s, 'simulink/User-Defined Functions/Fcn', 'Contacto', 'Expr', ...
    ['-((u(1)>0)*((k_c*u(1)+c_c*u(2)) + abs(k_c*u(1)+c_c*u(2)))/2' ...
     ' + (u(1)<0)*((k_c*u(1)+c_c*u(2)) - abs(k_c*u(1)+c_c*u(2)))/2)']);
B(s, 'simulink/Sinks/Out1', 'tau_c');
L(s, 'Delta/1', 'Hueco del juego/1', 'Delta');
L(s, 'Hueco del juego/1', 'Mux/1', 'e');
L(s, 'dDelta/1', 'Mux/2', 'dDelta');
L(s, 'Mux/1', 'Contacto/1', '');
L(s, 'Contacto/1', 'tau_c/1', 'tau_c');
ordenar(s);
mascara(s, 'Juego (backlash)', ...
    ['Juego de la transmision, a la rueda: en el hueco no se transmite par; ' ...
     'en contacto, contacto rigido sin rebote (k_c, c_c numericos, no del robot). ' ...
     'Entradas: Delta = alpha - beta y su derivada. Salida: par sobre la rueda. Mecanica.'], ...
    {'juego', 'Juego total a la rueda [rad] (M4)', 'juego_L';
     'k_c', 'Rigidez numerica del contacto [N m/rad]', 'k_c';
     'c_c', 'Amortiguamiento numerico del contacto [N m s/rad]', 'c_c'});
set_param(s, 'BackgroundColor', col.mecanica);
end

function lib_cuerpo(lib, col)
% Cuerpo (pendulo, J_p de T1) + ruedas (J_w las dos). Lagrange con phi, theta:
%   [Jff Jft; Jft J_O] [phi_dd; theta_dd] = [R1; R2]
%   Jff = J_w + s M r_w^2 ; Jft = s M_p l_p r_w cos(theta) ; J_O = J_p + M_p l_p^2
%   R1 = tau_r + s M_p l_p r_w sin(theta) theta_d^2
%   R2 = M_p g l_p sin(theta) - tau_r + tau_b - (1-s) b_piv theta_d
% s = 1: en el piso (x = r_w phi); s = 0: colgado del eje (eje fijo).
% tau_r: par de la transmision sobre las ruedas (suma L + R).
% tau_b: par del rotor sobre el cuerpo, -rho sum(tau_m - tau_in).
s = [lib '/Cuerpo y ruedas'];
add_block('built-in/Subsystem', s);
B(s, 'simulink/Sources/In1', 'tau_r');
B(s, 'simulink/Sources/In1', 'tau_b');
B(s, 'simulink/Signal Routing/Mux', 'Mux', 'Inputs', '4');
R1 = '(u(3) + s*M_p*l_p*r_w*sin(u(1))*u(2)^2)';
R2 = '(M_p*g*l_p*sin(u(1)) - u(3) + u(4) - (1-s)*b_piv*u(2))';
a  = '(J_w + s*M*r_w^2)';
b  = '(s*M_p*l_p*r_w*cos(u(1)))';
c  = '(J_p + M_p*l_p^2)';
det = sprintf('(%s*%s - %s^2)', a, c, b);
B(s, 'simulink/User-Defined Functions/Fcn', 'phi_dd', 'Expr', sprintf('(%s*%s - %s*%s)/%s', c, R1, b, R2, det));
B(s, 'simulink/User-Defined Functions/Fcn', 'theta_dd', 'Expr', sprintf('(%s*%s - %s*%s)/%s', a, R2, b, R1, det));
B(s, 'simulink/Continuous/Integrator', 'Integrador theta_d', 'InitialCondition', 'thd0');
B(s, 'simulink/Continuous/Integrator', 'Integrador theta', 'InitialCondition', 'th0');
B(s, 'simulink/Continuous/Integrator', 'Integrador phi_d', 'InitialCondition', 'thd0');
B(s, 'simulink/Continuous/Integrator', 'Integrador phi', 'InitialCondition', 'th0 + alpha0');
B(s, 'simulink/Math Operations/Sum', 'alpha', 'Inputs', '+-');
B(s, 'simulink/Math Operations/Sum', 'alpha_d', 'Inputs', '+-');
B(s, 'simulink/Sinks/Out1', 'theta');
B(s, 'simulink/Sinks/Out1', 'theta_d');
B(s, 'simulink/Sinks/Out1', 'theta_dd out');
B(s, 'simulink/Sinks/Out1', 'alpha out');
B(s, 'simulink/Sinks/Out1', 'alpha_d out');
L(s, 'Integrador theta/1', 'Mux/1', 'theta');
L(s, 'Integrador theta_d/1', 'Mux/2', 'theta_d');
L(s, 'tau_r/1', 'Mux/3', 'tau_r');
L(s, 'tau_b/1', 'Mux/4', 'tau_b');
L(s, 'Mux/1', 'phi_dd/1', ''); L(s, 'Mux/1', 'theta_dd/1', '');
L(s, 'theta_dd/1', 'Integrador theta_d/1', 'theta_dd');
L(s, 'Integrador theta_d/1', 'Integrador theta/1', '');
L(s, 'phi_dd/1', 'Integrador phi_d/1', 'phi_dd');
L(s, 'Integrador phi_d/1', 'Integrador phi/1', 'phi_d');
L(s, 'Integrador phi/1', 'alpha/1', 'phi'); L(s, 'Integrador theta/1', 'alpha/2', '');
L(s, 'Integrador phi_d/1', 'alpha_d/1', ''); L(s, 'Integrador theta_d/1', 'alpha_d/2', '');
L(s, 'Integrador theta/1', 'theta/1', '');
L(s, 'Integrador theta_d/1', 'theta_d/1', '');
L(s, 'theta_dd/1', 'theta_dd out/1', '');
L(s, 'alpha/1', 'alpha out/1', 'alpha');
L(s, 'alpha_d/1', 'alpha_d out/1', 'alpha_d');
ordenar(s);
mascara(s, 'Cuerpo y ruedas', ...
    ['Cuerpo rigido (pitch theta) y ruedas (angulo absoluto phi). s = 1: en el ' ...
     'piso, rodando sin deslizar; s = 0: colgado del eje. Entradas: par de la ' ...
     'transmision sobre las ruedas y par del rotor sobre el cuerpo. Mecanica.'], ...
    {'M', 'Masa total [kg]', 'M_tot'; 'M_p', 'Masa del cuerpo [kg]', 'M_p';
     'l_p', 'Eje - CM del cuerpo [m]', 'l_p'; 'J_p', 'Inercia del cuerpo en su CM [kg m2]', 'J_p';
     'J_w', 'Inercia de las dos ruedas [kg m2]', 'J_w'; 'r_w', 'Radio de rueda [m]', 'r_w';
     'g', 'Gravedad [m/s2]', 'g'; 's', 'Apoyo: 1 piso, 0 colgado', 'apoyo';
     'b_piv', 'Viscoso del eje colgado [N m s/rad]', 'b_piv';
     'th0', 'theta inicial [rad]', 'th0'; 'thd0', 'theta_d inicial [rad/s]', 'thd0';
     'alpha0', 'alpha inicial (posicion en el juego) [rad]', 'alpha0'});
set_param(s, 'BackgroundColor', col.mecanica);
end

%% ================= modelo =================
function armar_balancin(mdl, dirMod)
archivo = fullfile(dirMod, [mdl '.slx']);
if isfile(archivo), delete(archivo); end
new_system(mdl); load_system(mdl);
set_param(mdl, 'Solver', 'ode15s', 'StopTime', 't_fin', 'MaxStep', '1e-3', ...
    'RelTol', '1e-6', 'AbsTol', '1e-8', 'ReturnWorkspaceOutputs', 'on', ...
    'AlgebraicLoopMsg', 'error', ...
    'ZeroCrossAlgorithm', 'Adaptive', 'IgnoredZcDiagnostic', 'none');
% D9: con control, el contacto del juego entra y sale miles de veces seguidas
% (el par se invierte alrededor de theta = 0) y el algoritmo no adaptativo de
% cruces por cero se detiene con error. El adaptativo deja de acotar los cruces
% que se repiten. D7 y D8 se volvieron a validar con este ajuste (D9_control.md).
col = colores_balancin();
lb = 'lib_balancin';
B(mdl, 'simulink/Sources/From Workspace', 'PWM medido', 'VariableName', 'ent_pwm', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
set_param([mdl '/PWM medido'], 'BackgroundColor', col.entrada);
B(mdl, 'simulink/Signal Routing/Demux', 'PWM L y R', 'Outputs', '2');
L(mdl, 'PWM medido/1', 'PWM L y R/1', 'PWM [L R]');
add_block([lb '/Cuerpo y ruedas'], [mdl '/Cuerpo y ruedas']);
B(mdl, 'simulink/Math Operations/Sum', 'Par en las ruedas', 'Inputs', '+++');
B(mdl, 'simulink/Math Operations/Sum', 'Rotores', 'Inputs', '++');
B(mdl, 'simulink/Math Operations/Gain', 'menos rho', 'Gain', '-rho_bal');
B(mdl, 'simulink/Math Operations/Sum', 'Par sobre el cuerpo', 'Inputs', '++');
L(mdl, 'Par en las ruedas/1', 'Cuerpo y ruedas/1', 'tau_r');
L(mdl, 'Rotores/1', 'menos rho/1', '');
L(mdl, 'menos rho/1', 'Par sobre el cuerpo/1', '');
L(mdl, 'Par sobre el cuerpo/1', 'Cuerpo y ruedas/2', 'tau_b');
% F4 5/12: rumbo (yaw): diferencia de pares de las ruedas
B(mdl, 'simulink/Math Operations/Sum', 'Par de giro R - L', 'Inputs', '-+');
L(mdl, 'Par de giro R - L/1', 'Cuerpo y ruedas/3', 'tau_R - tau_L');
registrar(mdl, 'Cuerpo y ruedas/11', 'sim_psi');
% D9: empujon, fuerza horizontal F en el CM (trabajo virtual con x_cm = s r_w phi + l_p sin(theta))
B(mdl, 'simulink/Sources/From Workspace', 'Empujon', 'VariableName', 'ent_emp', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
set_param([mdl '/Empujon'], 'BackgroundColor', col.entrada);
% 2/12: con bloques elementales (antes, dos Fcn):
%   par en las ruedas = s r_w F;  par en el cuerpo = F (s r_w + l_p cos(theta))
B(mdl, 'simulink/Math Operations/Gain', 'Empujon a ruedas', 'Gain', 'apoyo*r_w');
B(mdl, 'simulink/Math Operations/Trigonometric Function', 'cos theta (empujon)', 'Operator', 'cos');
B(mdl, 'simulink/Math Operations/Gain', 'l_p cos theta', 'Gain', 'l_p');
B(mdl, 'simulink/Math Operations/Bias', 'brazo del empujon', 'Bias', 'apoyo*r_w');
B(mdl, 'simulink/Math Operations/Product', 'Empujon al cuerpo');
L(mdl, 'Empujon/1', 'Empujon a ruedas/1', 'F');
L(mdl, 'Cuerpo y ruedas/1', 'cos theta (empujon)/1', '');
L(mdl, 'cos theta (empujon)/1', 'l_p cos theta/1', '');
L(mdl, 'l_p cos theta/1', 'brazo del empujon/1', '');
L(mdl, 'Empujon/1', 'Empujon al cuerpo/1', '');
L(mdl, 'brazo del empujon/1', 'Empujon al cuerpo/2', 'brazo');
L(mdl, 'Empujon a ruedas/1', 'Par en las ruedas/3', '');
L(mdl, 'Empujon al cuerpo/1', 'Par sobre el cuerpo/2', '');
% D9: control (su PWM se suma al de ent_pwm; con ctrl.modo = 0 es 0)
add_block([lb '/Control del balancin (firmware)'], [mdl '/Control del balancin (firmware)']);
lados = {'L', 'R'};
for k = 1:2
    X = lados{k};
    drv = ['Driver ' X]; mot = ['Motor ' X]; c20 = ['Caja 1:20 ' X];
    et = ['Etapa 1:2 ' X]; jg = ['Juego ' X]; enc = ['Encoder ' X];
    add_block([lb '/Driver DRV8833'], [mdl '/' drv]);
    add_block([lb '/Motor CC'], [mdl '/' mot], 'R_ext', 'R_ext_bal', 'J_extra', 'J_extra_bal');
    add_block([lb '/Caja reductora'], [mdl '/' c20]);
    add_block([lb '/Caja reductora'], [mdl '/' et]);
    de_struct([mdl '/' et], 'etapa_bal');   % etapa, o puenteada (N = 1) sin etapa
    add_block([lb '/Juego (backlash)'], [mdl '/' jg], 'juego', ['juego_' X]);
    add_block([lb '/Encoder'], [mdl '/' enc], 'Ts', 'Ts_banco');
    B(mdl, 'simulink/Math Operations/Gain', ['kappa theta ' X], 'Gain', 'kappa_bal');
    B(mdl, 'simulink/Math Operations/Gain', ['kappa omega ' X], 'Gain', 'kappa_bal');
    B(mdl, 'simulink/Math Operations/Gain', ['kappa tau ' X], 'Gain', 'kappa_bal');
    B(mdl, 'simulink/Math Operations/Sum', ['Delta ' X], 'Inputs', '+-');
    B(mdl, 'simulink/Math Operations/Sum', ['dDelta ' X], 'Inputs', '+-');
    B(mdl, 'simulink/Math Operations/Gain', ['rho J ' X], 'Gain', 'rho_bal*(mot.J + J_extra_bal)');
    B(mdl, 'simulink/Math Operations/Sum', ['Carga motor ' X], 'Inputs', '++');
    B(mdl, 'simulink/Math Operations/Sum', ['Rotor ' X], 'Inputs', '+-');
    B(mdl, 'simulink/Math Operations/Sum', ['PWM total ' X], 'Inputs', '++');
    L(mdl, ['PWM L y R/' num2str(k)], ['PWM total ' X '/1'], ['PWM ' X]);
    L(mdl, ['Control del balancin (firmware)/' num2str(k)], ['PWM total ' X '/2'], ['PWM control ' X]);
    L(mdl, ['PWM total ' X '/1'], [drv '/1'], '');
    L(mdl, [drv '/1'], [mot '/1'], ['V ' X]);
    L(mdl, [mot '/1'], [c20 '/1'], ['theta_m ' X]);
    L(mdl, [mot '/2'], [c20 '/2'], ['omega_m ' X]);
    L(mdl, [mot '/1'], [enc '/1'], '');
    L(mdl, [c20 '/1'], [et '/1'], '');
    L(mdl, [c20 '/2'], [et '/2'], '');
    L(mdl, [et '/3'], [c20 '/3'], '');
    L(mdl, [et '/1'], ['kappa theta ' X '/1'], '');
    L(mdl, [et '/2'], ['kappa omega ' X '/1'], '');
    % F4 5/12: cada rueda con su angulo (alpha_L,R = alpha -+ k psi; salidas 7-10)
    L(mdl, ['Cuerpo y ruedas/' num2str(6 + k)], ['Delta ' X '/1'], ['alpha_' X]);
    L(mdl, ['kappa theta ' X '/1'], ['Delta ' X '/2'], ['beta ' X]);
    L(mdl, ['Cuerpo y ruedas/' num2str(8 + k)], ['dDelta ' X '/1'], ['alpha_d_' X]);
    L(mdl, ['kappa omega ' X '/1'], ['dDelta ' X '/2'], ['beta_d ' X]);
    L(mdl, ['Delta ' X '/1'], [jg '/1'], ['Delta ' X]);
    L(mdl, ['dDelta ' X '/1'], [jg '/2'], '');
    L(mdl, [jg '/1'], ['Par en las ruedas/' num2str(k)], ['tau_c ' X]);
    L(mdl, [jg '/1'], ['Par de giro R - L/' num2str(k)], '');
    L(mdl, [jg '/1'], ['kappa tau ' X '/1'], '');
    L(mdl, ['kappa tau ' X '/1'], [et '/3'], '');
    L(mdl, [c20 '/3'], ['Carga motor ' X '/1'], ['tau_in ' X]);
    L(mdl, 'Cuerpo y ruedas/3', ['rho J ' X '/1'], 'theta_dd');
    L(mdl, ['rho J ' X '/1'], ['Carga motor ' X '/2'], '');
    L(mdl, ['Carga motor ' X '/1'], [mot '/2'], '');
    L(mdl, [mot '/4'], ['Rotor ' X '/1'], ['tau_m ' X]);
    L(mdl, [c20 '/3'], ['Rotor ' X '/2'], '');
    L(mdl, ['Rotor ' X '/1'], ['Rotores/' num2str(k)], '');
    registrar(mdl, [mot '/1'], ['sim_theta_m_' X]);
    registrar(mdl, [enc '/1'], ['sim_cuentas_' X]);
    registrar(mdl, [jg '/1'], ['sim_tau_c_' X]);
    registrar(mdl, ['Delta ' X '/1'], ['sim_Delta_' X]);
end
% D8: sensores y estimadores. Solo leen senales de la planta (no la realimentan).
add_block([lb '/IMU MPU6050'], [mdl '/IMU MPU6050']);
add_block([lb '/Estimador (firmware)'], [mdl '/Estimador (firmware)']);
add_block([lb '/Observador de estado completo'], [mdl '/Observador de estado completo']);
L(mdl, 'Cuerpo y ruedas/1', 'IMU MPU6050/1', '');
L(mdl, 'Cuerpo y ruedas/2', 'IMU MPU6050/2', '');
L(mdl, 'Cuerpo y ruedas/3', 'IMU MPU6050/3', '');
L(mdl, 'Cuerpo y ruedas/6', 'IMU MPU6050/4', 'x_dd');
B(mdl, 'simulink/Math Operations/Sum', 'Tension L + R', 'Inputs', '++');
B(mdl, 'simulink/Math Operations/Gain', 'Tension media', 'Gain', '0.5');
L(mdl, 'Driver L/1', 'Tension L + R/1', ''); L(mdl, 'Driver R/1', 'Tension L + R/2', '');
L(mdl, 'Tension L + R/1', 'Tension media/1', '');
L(mdl, 'Tension media/1', 'Observador de estado completo/1', 'V media');
nom = {'ax_g', 'az_g', 'gy_dps'};
for k = 1:3
    L(mdl, ['IMU MPU6050/' num2str(k)], ['Estimador (firmware)/' num2str(k)], nom{k});
    L(mdl, ['IMU MPU6050/' num2str(k)], ['Observador de estado completo/' num2str(k+1)], '');
end
L(mdl, 'Encoder L/1', 'Estimador (firmware)/4', ''); L(mdl, 'Encoder R/1', 'Estimador (firmware)/5', '');
L(mdl, 'Encoder L/1', 'Observador de estado completo/5', ''); L(mdl, 'Encoder R/1', 'Observador de estado completo/6', '');
% D9: entradas del control
L(mdl, 'Estimador (firmware)/1', 'Control del balancin (firmware)/1', 'thetaP');
L(mdl, 'Estimador (firmware)/2', 'Control del balancin (firmware)/2', 'thetaPDot');
for k = 1:3, L(mdl, ['IMU MPU6050/' num2str(k)], ['Control del balancin (firmware)/' num2str(k+2)], ''); end
L(mdl, 'Encoder L/1', 'Control del balancin (firmware)/6', ''); L(mdl, 'Encoder R/1', 'Control del balancin (firmware)/7', '');
B(mdl, 'simulink/Signal Routing/Mux', 'PWM L R', 'Inputs', '2');
L(mdl, 'PWM total L/1', 'PWM L R/1', ''); L(mdl, 'PWM total R/1', 'PWM L R/2', '');
registrar(mdl, 'PWM L R/1', 'sim_pwm');
registrar(mdl, 'Control del balancin (firmware)/3', 'sim_ctrl');
registrar(mdl, 'IMU MPU6050/1', 'sim_ax');
registrar(mdl, 'IMU MPU6050/2', 'sim_az');
registrar(mdl, 'IMU MPU6050/3', 'sim_gy');
registrar(mdl, 'Estimador (firmware)/1', 'sim_est_theta');
registrar(mdl, 'Estimador (firmware)/2', 'sim_est_theta_d');
registrar(mdl, 'Estimador (firmware)/3', 'sim_est_acc');
registrar(mdl, 'Estimador (firmware)/4', 'sim_est_bias');
registrar(mdl, 'Observador de estado completo/1', 'sim_obs');
registrar(mdl, 'Cuerpo y ruedas/6', 'sim_x_dd');
registrar(mdl, 'Cuerpo y ruedas/3', 'sim_theta_dd');
registrar(mdl, 'Cuerpo y ruedas/1', 'sim_theta');
registrar(mdl, 'Cuerpo y ruedas/2', 'sim_theta_d');
registrar(mdl, 'Cuerpo y ruedas/4', 'sim_alpha');
ordenar(mdl);
save_system(mdl, fullfile(dirMod, [mdl '.slx']));
close_system(mdl, 0);
end

%% ================= utilidades (las mismas de construir_banco_motor) =================
function mascara(blk, titulo, desc, params)
mk = Simulink.Mask.create(blk);
for k = 1:size(params, 1)
    mk.addParameter('Type', 'edit', 'Name', params{k,1}, 'Prompt', params{k,2}, ...
        'Value', params{k,3}, 'Evaluate', 'on', 'Tunable', 'on');
end
mk.Description = desc;
mk.Type = titulo;
mk.Display = sprintf('disp(''%s'')', titulo);
end

function de_struct(blk, st)
mk = Simulink.Mask.get(blk);
for p = mk.Parameters
    if contains(p.Value, '.'), set_param(blk, p.Name, [st '.' p.Name]); end
end
end

function B(sys, lib, nombre, varargin)
add_block(lib, [sys '/' nombre], varargin{:});
end

function L(sys, src, dst, nombre)
h = add_line(sys, src, dst, 'autorouting', 'on');
if ~isempty(nombre), set_param(h, 'Name', nombre); end
end

function registrar(mdl, src, var)
nb = ['log ' var];
B(mdl, 'simulink/Sinks/To Workspace', nb, 'VariableName', var, 'SaveFormat', 'Timeseries');
add_line(mdl, src, [nb '/1'], 'autorouting', 'on');
end

function ordenar(s)
try, Simulink.BlockDiagram.arrangeSystem(s); catch, end
end

function desagregar_lib(dirMod)
% DESAGREGAR_LIB  Reemplaza en lib_balancin.slx las expresiones escritas en
% bloques Fcn por bloques elementales de Simulink (seno, coseno, ganancias,
% productos, sumadores, saturaciones, conmutadores, retardos), para que cada
% ecuacion del informe se lea en el diagrama. Modifica la biblioteca EN EL
% LUGAR: conserva el acomodo hecho a mano del resto de los bloques. Es
% idempotente: si un bloque ya esta desagregado, no lo toca.
%
%   Cuerpo y ruedas : Mux + Fcn phi_dd, theta_dd -> "Dinamica (matriz de masas)"
%   Juego (backlash): Mux + Fcn Contacto        -> "Contacto unilateral"
%   IMU MPU6050     : Mux + Fcn f_x, f_z         -> "Fuerza especifica"
%   PI de velocidad : MATLAB Function PI firmware -> "PI (firmware)"
% y aplica los colores de colores_balancin.m (pastel) a los bloques.
%
% Paso de la cadena de construccion: construir_balancin lo llama despues de
% actualizar_lib y antes de armar balancin.slx.
% Uso suelto, desde la raiz del repo:
%   addpath('simulacion/scripts'); desagregar_lib('simulacion/modelos')

if nargin < 1
    dirMod = fullfile(fileparts(mfilename('fullpath')), '..', 'modelos');
end
lib = 'lib_balancin';
if bdIsLoaded(lib), close_system(lib, 0); end
load_system(fullfile(dirMod, [lib '.slx']));
set_param(lib, 'Lock', 'off');
col = colores_balancin();
cambio = false;
cambio = cuerpo(lib, col) || cambio;
cambio = juego(lib, col) || cambio;
cambio = imu(lib, col) || cambio;
cambio = pi_vel(lib, col) || cambio;
cambio = caja_coulomb(lib, col) || cambio;
cambio = estimador(lib, col) || cambio;
cambio = observador(lib, col) || cambio;
cambio = control(lib, col) || cambio;
cambio = parches(lib) || cambio;
cambio = colores(lib, col) || cambio;
if cambio
    save_system(lib);
    fprintf('desagregar_lib: lib_balancin.slx actualizada\n');
else
    fprintf('desagregar_lib: nada que cambiar\n');
end
close_system(lib, 0);
end

%% ---------------- Cuerpo y ruedas ----------------
function c = cuerpo(lib, col)
% [a b; b c] [phi_dd; theta_dd] = [R1; R2]  (Lagrange en phi, theta)
%   a = J_w + s M r_w^2,  b = s M_p l_p r_w cos(theta),  c = J_p + M_p l_p^2
%   R1 = tau_r + s M_p l_p r_w sin(theta) theta_d^2
%   R2 = M_p g l_p sin(theta) - tau_r + tau_b - (1 - s) b_piv theta_d
%   phi_dd = (c R1 - b R2)/det,  theta_dd = (a R2 - b R1)/det,  det = a c - b^2
p = [lib '/Cuerpo y ruedas'];
c = getSimulinkBlockHandle([p '/phi_dd']) > 0 && strcmp(get_param([p '/phi_dd'], 'BlockType'), 'Fcn');
if ~c, return, end
pos = get_param([p '/theta_dd'], 'Position');
borrar(p, {'Mux', 'phi_dd', 'theta_dd'});
d = [p '/Dinamica (matriz de masas)'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+130 pos(2)+110]);
nom = {'theta', 'theta_d', 'tau_r', 'tau_b'};
fila = [1 5 7 9];
for k = 1:4, A(d, 'simulink/Sources/In1', nom{k}, P(0, fila(k), 'puerto')); end
A(d, 'simulink/Math Operations/Trigonometric Function', 'sin', P(1, 0), 'Operator', 'sin');
A(d, 'simulink/Math Operations/Trigonometric Function', 'cos', P(1, 2), 'Operator', 'cos');
A(d, 'simulink/Math Operations/Math Function', 'theta_d^2', P(1, 4), 'Operator', 'square');
A(d, 'simulink/Math Operations/Product', 'sin x theta_d^2', P(2, 0));
A(d, 'simulink/Math Operations/Gain', 'M_p g l_p', P(2, 1), 'Gain', 'M_p*g*l_p');
A(d, 'simulink/Math Operations/Gain', 'b(theta)', P(2, 2), 'Gain', 's*M_p*l_p*r_w');
A(d, 'simulink/Math Operations/Gain', '(1-s) b_piv', P(2, 6), 'Gain', '(1-s)*b_piv');
A(d, 'simulink/Math Operations/Gain', 's M_p l_p r_w', P(3, 0), 'Gain', 's*M_p*l_p*r_w');
A(d, 'simulink/Math Operations/Math Function', 'b^2', P(3, 3), 'Operator', 'square');
A(d, 'simulink/Sources/Constant', 'a c', P(3, 4), 'Value', '(J_w + s*M*r_w^2)*(J_p + M_p*l_p^2)');
A(d, 'simulink/Math Operations/Sum', 'R1', P(4, 0), 'Inputs', '++');
A(d, 'simulink/Math Operations/Sum', 'R2', P(4, 7), 'Inputs', '+-+-');
A(d, 'simulink/Math Operations/Sum', 'det', P(4, 4), 'Inputs', '-+');
A(d, 'simulink/Math Operations/Gain', 'c', P(5, 0), 'Gain', 'J_p + M_p*l_p^2');
A(d, 'simulink/Math Operations/Product', 'b R2', P(5, 2));
A(d, 'simulink/Math Operations/Product', 'b R1', P(5, 5));
A(d, 'simulink/Math Operations/Gain', 'a', P(5, 7), 'Gain', 'J_w + s*M*r_w^2');
A(d, 'simulink/Math Operations/Sum', 'num phi', P(6, 1), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Sum', 'num theta', P(6, 6), 'Inputs', '-+');
A(d, 'simulink/Math Operations/Divide', 'phi_dd =', P(7, 1));
A(d, 'simulink/Math Operations/Divide', 'theta_dd =', P(7, 6));
A(d, 'simulink/Sinks/Out1', 'phi_dd', P(8, 1, 'puerto'));
A(d, 'simulink/Sinks/Out1', 'theta_dd', P(8, 6, 'puerto'));
W(d, 'theta/1', 'sin/1'); W(d, 'theta/1', 'cos/1');
W(d, 'theta_d/1', 'theta_d^2/1'); W(d, 'theta_d/1', '(1-s) b_piv/1');
W(d, 'sin/1', 'sin x theta_d^2/1'); W(d, 'theta_d^2/1', 'sin x theta_d^2/2');
W(d, 'sin/1', 'M_p g l_p/1'); W(d, 'cos/1', 'b(theta)/1');
W(d, 'sin x theta_d^2/1', 's M_p l_p r_w/1');
W(d, 'tau_r/1', 'R1/1'); W(d, 's M_p l_p r_w/1', 'R1/2');
W(d, 'M_p g l_p/1', 'R2/1'); W(d, 'tau_r/1', 'R2/2'); W(d, 'tau_b/1', 'R2/3'); W(d, '(1-s) b_piv/1', 'R2/4');
W(d, 'b(theta)/1', 'b^2/1'); W(d, 'b^2/1', 'det/1'); W(d, 'a c/1', 'det/2');
W(d, 'R1/1', 'c/1'); W(d, 'b(theta)/1', 'b R2/1'); W(d, 'R2/1', 'b R2/2');
W(d, 'b(theta)/1', 'b R1/1'); W(d, 'R1/1', 'b R1/2'); W(d, 'R2/1', 'a/1');
W(d, 'c/1', 'num phi/1'); W(d, 'b R2/1', 'num phi/2');
W(d, 'b R1/1', 'num theta/1'); W(d, 'a/1', 'num theta/2');
W(d, 'num phi/1', 'phi_dd =/1'); W(d, 'det/1', 'phi_dd =/2');
W(d, 'num theta/1', 'theta_dd =/1'); W(d, 'det/1', 'theta_dd =/2');
W(d, 'phi_dd =/1', 'phi_dd/1'); W(d, 'theta_dd =/1', 'theta_dd/1');
nombrar(d, 'R1/1', 'R1'); nombrar(d, 'R2/1', 'R2'); nombrar(d, 'det/1', 'det'); nombrar(d, 'b(theta)/1', 'b');
% conexiones con el resto del bloque (por nombre, no por orden)
W(p, 'Integrador theta/1', 'Dinamica (matriz de masas)/1');
W(p, 'Integrador theta_d/1', 'Dinamica (matriz de masas)/2');
W(p, 'tau_r/1', 'Dinamica (matriz de masas)/3');
W(p, 'tau_b/1', 'Dinamica (matriz de masas)/4');
W(p, 'Dinamica (matriz de masas)/1', 'Integrador phi_d/1', 'phi_dd');
W(p, 'Dinamica (matriz de masas)/1', 'x_dd/1');
W(p, 'Dinamica (matriz de masas)/2', 'Integrador theta_d/1', 'theta_dd');
W(p, 'Dinamica (matriz de masas)/2', 'theta_dd out/1');
set_param(d, 'BackgroundColor', col.mecanica);
end

%% ---------------- Juego: contacto ----------------
function c = juego(lib, col)
% tau_c = -[ (e>0) max(F, 0) + (e<0) min(F, 0) ],  F = k_c e + c_c dDelta
% (penalizacion: resorte y amortiguador de contacto que solo empujan)
p = [lib '/Juego (backlash)'];
c = getSimulinkBlockHandle([p '/Contacto']) > 0 && strcmp(get_param([p '/Contacto'], 'BlockType'), 'Fcn');
if ~c, return, end
pos = get_param([p '/Contacto'], 'Position');
borrar(p, {'Mux', 'Contacto'});
d = [p '/Contacto unilateral'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+110 pos(2)+70]);
A(d, 'simulink/Sources/In1', 'e', P(0, 0, 'puerto'));
A(d, 'simulink/Sources/In1', 'dDelta', P(0, 2, 'puerto'));
A(d, 'simulink/Math Operations/Gain', 'k_c', P(1, 0), 'Gain', 'k_c');
A(d, 'simulink/Math Operations/Gain', 'c_c', P(1, 2), 'Gain', 'c_c');
A(d, 'simulink/Math Operations/Sum', 'F', P(2, 1), 'Inputs', '++');
A(d, 'simulink/Discontinuities/Saturation', 'solo empuja (+)', P(3, 0), 'UpperLimit', 'inf', 'LowerLimit', '0');
A(d, 'simulink/Discontinuities/Saturation', 'solo empuja (-)', P(3, 2), 'UpperLimit', '0', 'LowerLimit', '-inf');
A(d, 'simulink/Math Operations/Gain', 'menos e', P(3, 4), 'Gain', '-1');
A(d, 'simulink/Sources/Constant', 'cero', P(3, 3), 'Value', '0');
A(d, 'simulink/Signal Routing/Switch', 'contacto lado -', P(4, 3), 'Criteria', 'u2 > Threshold', 'Threshold', '0');
A(d, 'simulink/Signal Routing/Switch', 'contacto lado +', P(5, 1), 'Criteria', 'u2 > Threshold', 'Threshold', '0');
A(d, 'simulink/Math Operations/Gain', 'reaccion', P(6, 1), 'Gain', '-1');
A(d, 'simulink/Sinks/Out1', 'tau_c', P(7, 1, 'puerto'));
W(d, 'e/1', 'k_c/1'); W(d, 'dDelta/1', 'c_c/1');
W(d, 'k_c/1', 'F/1'); W(d, 'c_c/1', 'F/2');
W(d, 'F/1', 'solo empuja (+)/1'); W(d, 'F/1', 'solo empuja (-)/1');
W(d, 'e/1', 'menos e/1');
W(d, 'solo empuja (-)/1', 'contacto lado -/1'); W(d, 'menos e/1', 'contacto lado -/2'); W(d, 'cero/1', 'contacto lado -/3');
W(d, 'solo empuja (+)/1', 'contacto lado +/1'); W(d, 'e/1', 'contacto lado +/2'); W(d, 'contacto lado -/1', 'contacto lado +/3');
W(d, 'contacto lado +/1', 'reaccion/1'); W(d, 'reaccion/1', 'tau_c/1');
nombrar(d, 'F/1', 'F');
sin_cruces_por_cero(d);
W(p, 'Hueco del juego/1', 'Contacto unilateral/1', 'e');
W(p, 'dDelta/1', 'Contacto unilateral/2');
W(p, 'Contacto unilateral/1', 'tau_c/1', 'tau_c');
set_param(d, 'BackgroundColor', col.mecanica);
end

%% ---------------- IMU: fuerza especifica ----------------
function c = imu(lib, col)
% Fuerza especifica en el punto de montaje, en g, en los ejes del sensor:
%   a_x (a lo largo del cuerpo) = (x_dd sin(theta) - h theta_d^2 + g cos(theta))/g
%   a_z (hacia adelante)        = (x_dd cos(theta) + h theta_dd - g sin(theta))/g
% (en el informe: a_x del sensor = f_z, a_z del sensor = f_x)
p = [lib '/IMU MPU6050'];
c = getSimulinkBlockHandle([p '/f_x']) > 0 && strcmp(get_param([p '/f_x'], 'BlockType'), 'Fcn');
if ~c, return, end
dx = destinos([p '/f_x']); dz = destinos([p '/f_z']);
pos = get_param([p '/f_x'], 'Position');
borrar(p, {'Mux', 'f_x', 'f_z'});
d = [p '/Fuerza especifica'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+120 pos(2)+100]);
nom = {'theta', 'theta_d', 'theta_dd', 'x_dd'};
fila = [1 3 6 8];
for k = 1:4, A(d, 'simulink/Sources/In1', nom{k}, P(0, fila(k), 'puerto')); end
A(d, 'simulink/Math Operations/Trigonometric Function', 'sin', P(1, 0), 'Operator', 'sin');
A(d, 'simulink/Math Operations/Trigonometric Function', 'cos', P(1, 2), 'Operator', 'cos');
A(d, 'simulink/Math Operations/Math Function', 'theta_d^2', P(1, 3), 'Operator', 'square');
A(d, 'simulink/Math Operations/Product', 'x_dd sin', P(2, 0));
A(d, 'simulink/Math Operations/Gain', 'h (centripeta)', P(2, 3), 'Gain', 'h');
A(d, 'simulink/Math Operations/Gain', 'g cos', P(2, 2), 'Gain', 'g');
A(d, 'simulink/Math Operations/Product', 'x_dd cos', P(2, 5));
A(d, 'simulink/Math Operations/Gain', 'h (tangencial)', P(2, 6), 'Gain', 'h');
A(d, 'simulink/Math Operations/Gain', 'g sin', P(2, 7), 'Gain', 'g');
A(d, 'simulink/Math Operations/Sum', 'a lo largo', P(3, 1), 'Inputs', '+-+');
A(d, 'simulink/Math Operations/Sum', 'hacia adelante', P(3, 6), 'Inputs', '++-');
A(d, 'simulink/Math Operations/Gain', 'en g (x)', P(4, 1), 'Gain', '1/g');
A(d, 'simulink/Math Operations/Gain', 'en g (z)', P(4, 6), 'Gain', '1/g');
A(d, 'simulink/Sinks/Out1', 'a_x (a lo largo del cuerpo)', P(5, 1, 'puerto'));
A(d, 'simulink/Sinks/Out1', 'a_z (hacia adelante)', P(5, 6, 'puerto'));
W(d, 'theta/1', 'sin/1'); W(d, 'theta/1', 'cos/1'); W(d, 'theta_d/1', 'theta_d^2/1');
W(d, 'x_dd/1', 'x_dd sin/1'); W(d, 'sin/1', 'x_dd sin/2');
W(d, 'theta_d^2/1', 'h (centripeta)/1'); W(d, 'cos/1', 'g cos/1');
W(d, 'x_dd/1', 'x_dd cos/1'); W(d, 'cos/1', 'x_dd cos/2');
W(d, 'theta_dd/1', 'h (tangencial)/1'); W(d, 'sin/1', 'g sin/1');
W(d, 'x_dd sin/1', 'a lo largo/1'); W(d, 'h (centripeta)/1', 'a lo largo/2'); W(d, 'g cos/1', 'a lo largo/3');
W(d, 'x_dd cos/1', 'hacia adelante/1'); W(d, 'h (tangencial)/1', 'hacia adelante/2'); W(d, 'g sin/1', 'hacia adelante/3');
W(d, 'a lo largo/1', 'en g (x)/1'); W(d, 'hacia adelante/1', 'en g (z)/1');
W(d, 'en g (x)/1', 'a_x (a lo largo del cuerpo)/1'); W(d, 'en g (z)/1', 'a_z (hacia adelante)/1');
for k = 1:4, W(p, [nom{k} '/1'], ['Fuerza especifica/' num2str(k)]); end
for k = 1:numel(dx), W(p, 'Fuerza especifica/1', dx{k}, 'a_x'); end
for k = 1:numel(dz), W(p, 'Fuerza especifica/2', dz{k}, 'a_z'); end
set_param(d, 'BackgroundColor', col.sensor);
end

%% ---------------- PI de velocidad ----------------
function c = pi_vel(lib, col)
% Igual al codigo del firmware (F2):
%   e = r - w;  v = Kp e + I;  pwm_c = v pwm_max/V_bat
%   si no (|pwm_c| > pwm_max y sign(e) = sign(pwm_c)): I = I + Ki Ts e
%   pwm = fix(sat(pwm_c))   (setMotor trunca hacia cero)
p = [lib '/PI de velocidad'];
c = getSimulinkBlockHandle([p '/PI firmware']) > 0 && ...
    strcmp(get_param([p '/PI firmware'], 'SFBlockType'), 'MATLAB Function');
if ~c, return, end
o1 = destinos([p '/PI firmware'], 1); o2 = destinos([p '/PI firmware'], 2);
pos = get_param([p '/PI firmware'], 'Position');
borrar(p, {'PI firmware'});
d = [p '/PI (firmware)'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+110 pos(2)+70]);
A(d, 'simulink/Sources/In1', 'r', P(0, 0, 'puerto'));
A(d, 'simulink/Sources/In1', 'w', P(0, 1, 'puerto'));
A(d, 'simulink/Math Operations/Sum', 'error', P(1, 0), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Gain', 'Kp', P(2, 0), 'Gain', 'Kp');
A(d, 'simulink/Math Operations/Sum', 'v', P(3, 0), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'a PWM', P(4, 0), 'Gain', 'pwm_max/V_bat');
A(d, 'simulink/Discontinuities/Saturation', 'saturacion', P(5, 0), 'UpperLimit', 'pwm_max', 'LowerLimit', '-pwm_max');
A(d, 'simulink/Math Operations/Rounding Function', 'entero (fix)', P(6, 0), 'Operator', 'fix');
A(d, 'simulink/Sinks/Out1', 'pwm', P(7, 0, 'puerto'));
A(d, 'simulink/Math Operations/Gain', 'Ki Ts', P(2, 3), 'Gain', 'Ki*Ts');
A(d, 'simulink/Sources/Constant', 'sin integrar', P(2, 4), 'Value', '0');
A(d, 'simulink/Signal Routing/Switch', 'anti-windup', P(3, 3), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Math Operations/Sum', 'I + paso', P(4, 3), 'Inputs', '++');
A(d, 'simulink/Discrete/Unit Delay', 'I', P(3, 2), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Math Operations/Abs', '|pwm|', P(5, 1));
A(d, 'simulink/Logic and Bit Operations/Compare To Constant', 'saturado', P(6, 1), 'relop', '>', 'const', 'pwm_max');
A(d, 'simulink/Math Operations/Sign', 'signo e', P(5, 2));
A(d, 'simulink/Math Operations/Sign', 'signo pwm', P(5, 3));
A(d, 'simulink/Logic and Bit Operations/Relational Operator', 'mismo signo', P(6, 2), 'Operator', '==');
A(d, 'simulink/Logic and Bit Operations/Logical Operator', 'empuja hacia la saturacion', P(7, 2), 'Operator', 'AND');
A(d, 'simulink/Sinks/Out1', 'I out', P(7, 4, 'puerto'));
W(d, 'r/1', 'error/1'); W(d, 'w/1', 'error/2');
W(d, 'error/1', 'Kp/1'); W(d, 'Kp/1', 'v/1'); W(d, 'I/1', 'v/2');
W(d, 'v/1', 'a PWM/1'); W(d, 'a PWM/1', 'saturacion/1'); W(d, 'saturacion/1', 'entero (fix)/1');
W(d, 'entero (fix)/1', 'pwm/1');
W(d, 'error/1', 'Ki Ts/1');
W(d, 'sin integrar/1', 'anti-windup/1'); W(d, 'empuja hacia la saturacion/1', 'anti-windup/2'); W(d, 'Ki Ts/1', 'anti-windup/3');
W(d, 'I/1', 'I + paso/1'); W(d, 'anti-windup/1', 'I + paso/2'); W(d, 'I + paso/1', 'I/1');
W(d, 'I + paso/1', 'I out/1');
W(d, 'a PWM/1', '|pwm|/1'); W(d, '|pwm|/1', 'saturado/1');
W(d, 'error/1', 'signo e/1'); W(d, 'a PWM/1', 'signo pwm/1');
W(d, 'signo e/1', 'mismo signo/1'); W(d, 'signo pwm/1', 'mismo signo/2');
W(d, 'saturado/1', 'empuja hacia la saturacion/1'); W(d, 'mismo signo/1', 'empuja hacia la saturacion/2');
nombrar(d, 'error/1', 'e'); nombrar(d, 'v/1', 'v [V]'); nombrar(d, 'I/1', 'I_k');
W(p, 'Muestreo r/1', 'PI (firmware)/1', 'r_k');
W(p, 'w_hat/1', 'PI (firmware)/2', 'w_hat');
for k = 1:numel(o1), W(p, 'PI (firmware)/1', o1{k}); end
for k = 1:numel(o2), W(p, 'PI (firmware)/2', o2{k}); end
set_param(d, 'BackgroundColor', col.control);
end

%% ---------------- Parches (2/12, verificacion de bloques) ----------------
function c = parches(lib)
% Correcciones sobre bloques ya desagregados (idempotentes):
% 1) Contacto unilateral sin deteccion de cruces por cero: la Fcn original
%    no la tenia, y agregarla cambia los pasos de ode15s (D7-D9 y F4 cambiaban
%    cifras). El cambio de rama lo resuelve la zona muerta, que si la tiene.
% 2) biasK del estimador: con filtro 1 o 2 el firmware no corre el Kalman y
%    el sesgo queda en su valor inicial (kal.bias0).
c = false;
d = [lib '/Juego (backlash)/Contacto unilateral'];
if getSimulinkBlockHandle(d) > 0
    c = sin_cruces_por_cero(d) || c;
end
d = [lib '/Control del balancin (firmware)/Ciclo de control (D9)/Ley de control'];
if getSimulinkBlockHandle(d) > 0 && getSimulinkBlockHandle([d '/Filtro fv']) < 0
    filtro_fv(d);
    c = true;
end
d = [lib '/Control del balancin (firmware)/Ciclo de control (D9)'];
if getSimulinkBlockHandle(d) > 0 && getSimulinkBlockHandle([d '/Referencia de posicion']) < 0
    referencia_posicion(d);
    c = true;
end
d = [lib '/Control del balancin (firmware)/Ciclo de control (D9)'];
if getSimulinkBlockHandle(d) > 0 && getSimulinkBlockHandle([d '/Rumbo (yaw)']) < 0
    yaw_cascada(d);
    c = true;
end
% 9/12: secuencia de comandos irx y girar (vectores ctrl.xr_D/xr_T/xr_t0 y
% ctrl.yr_D/yr_T/yr_t0): cada elemento es un segmento cicloidal y se suman.
d = [lib '/Control del balancin (firmware)/Ciclo de control (D9)'];
if getSimulinkBlockHandle([d '/Referencia de posicion']) > 0 && ...
        getSimulinkBlockHandle([d '/Referencia de posicion/suma x_r']) < 0
    referencia_secuencia(d);
    c = true;
end
% 9/12: modo 3, PD + PI (D9 P17): el PD de angulo pide aceleracion de
% rueda y la consigna r es su integral, saturada en ctrl.r_acc_max.
d = [lib '/Control del balancin (firmware)/Ciclo de control (D9)/Ley de control'];
if getSimulinkBlockHandle(d) > 0 && getSimulinkBlockHandle([d '/r integrada (modo 3)']) < 0
    modo3_pd(d);
    c = true;
end
d = [lib '/Cuerpo y ruedas'];
if getSimulinkBlockHandle(d) > 0 && getSimulinkBlockHandle([d '/Integrador psi']) < 0
    yaw_planta(d);
    c = true;
end
% 6/12: J_z medido (bifilar) es el del robot completo, con las ruedas
J_zef = '1/(J_w*(d_w/(2*r_w))^2 + s*J_z)';
if getSimulinkBlockHandle([d '/1 sobre J_zef']) > 0 && ~strcmp(get_param([d '/1 sobre J_zef'], 'Gain'), J_zef)
    set_param([d '/1 sobre J_zef'], 'Gain', J_zef);
    c = true;
end
d = [lib '/Estimador (firmware)/Ciclo del estimador'];
if getSimulinkBlockHandle(d) > 0 && getSimulinkBlockHandle([d '/biasK segun filtro']) < 0
    ln = get_param([d '/biasK'], 'PortHandles');
    ln = get_param(ln.Inport(1), 'Line');
    if ln > 0, delete_line(ln); end
    sesgo_segun_filtro(d);
    c = true;
end
end

function yaw_planta(p)
% Rumbo (yaw) en la planta (F4, 5/12; yaw_dcl). Cada rueda tiene su angulo:
%   phi_L = phi - k psi,  phi_R = phi + k psi,  k = d_w/(2 r_w)
% (psi > 0: gira a la izquierda visto desde atras; la rueda R avanza mas).
% Como alpha = phi - theta: alpha_L = alpha - k psi, alpha_R = alpha + k psi.
% Lagrange en psi (desacoplado del cabeceo en lineal; sin derrape lateral):
%   J_zef psi_dd = k (tau_R - tau_L)
%   J_zef = J_w k^2 + s J_z   (J_z: robot completo, bifilar; incluye m_w d_w^2/4)
% (s = 0, colgado: las ruedas giran libres y psi es solo su diferencia).
% Los rotores y la caja estan en la cadena de cada motor (acoplados por el
% juego), por eso no entran en J_zef. Con pares iguales psi queda en 0 exacto.
mk = Simulink.Mask.get(p);
nuevos = {'d_w', 'Distancia entre ruedas [m]', 'd_w'; 'm_w', 'Masa de las dos ruedas [kg]', 'm_w';
          'J_z', 'Inercia del robot en la vertical [kg m2] (bifilar)', 'J_z'};
for k = 1:size(nuevos, 1)
    if isempty(mk.getParameter(nuevos{k, 1}))
        mk.addParameter('Type', 'edit', 'Name', nuevos{k, 1}, 'Prompt', nuevos{k, 2}, ...
            'Value', nuevos{k, 3}, 'Evaluate', 'on', 'Tunable', 'on');
    end
end
A(p, 'simulink/Sources/In1', 'tau_R - tau_L', P(0, 12, 'puerto'));
A(p, 'simulink/Math Operations/Gain', 'par de yaw (k)', P(1, 12), 'Gain', 'd_w/(2*r_w)');
A(p, 'simulink/Math Operations/Gain', '1 sobre J_zef', P(2, 12), 'Gain', '1/(J_w*(d_w/(2*r_w))^2 + s*J_z)');
A(p, 'simulink/Continuous/Integrator', 'Integrador psi_d', P(3, 12), 'InitialCondition', '0');
A(p, 'simulink/Continuous/Integrator', 'Integrador psi', P(4, 12), 'InitialCondition', '0');
A(p, 'simulink/Math Operations/Gain', 'k psi', P(5, 12), 'Gain', 'd_w/(2*r_w)');
A(p, 'simulink/Math Operations/Gain', 'k psi_d', P(5, 13), 'Gain', 'd_w/(2*r_w)');
A(p, 'simulink/Math Operations/Sum', 'alpha_L', P(6, 11), 'Inputs', '+-');
A(p, 'simulink/Math Operations/Sum', 'alpha_R', P(6, 12), 'Inputs', '++');
A(p, 'simulink/Math Operations/Sum', 'alpha_d_L', P(6, 13), 'Inputs', '+-');
A(p, 'simulink/Math Operations/Sum', 'alpha_d_R', P(6, 14), 'Inputs', '++');
nom = {'alpha_L out', 'alpha_R out', 'alpha_d_L out', 'alpha_d_R out', 'psi out', 'psi_d out'};
fil = [11 12 13 14 15 16];
for k = 1:6, A(p, 'simulink/Sinks/Out1', nom{k}, P(7, fil(k), 'puerto')); end
W(p, 'tau_R - tau_L/1', 'par de yaw (k)/1', 'tau_R - tau_L');
W(p, 'par de yaw (k)/1', '1 sobre J_zef/1', 'par de yaw');
W(p, '1 sobre J_zef/1', 'Integrador psi_d/1', 'psi_dd');
W(p, 'Integrador psi_d/1', 'Integrador psi/1', 'psi_d');
W(p, 'Integrador psi/1', 'k psi/1', 'psi');
W(p, 'Integrador psi_d/1', 'k psi_d/1');
W(p, 'alpha/1', 'alpha_L/1'); W(p, 'k psi/1', 'alpha_L/2');
W(p, 'alpha/1', 'alpha_R/1'); W(p, 'k psi/1', 'alpha_R/2');
W(p, 'alpha_d/1', 'alpha_d_L/1'); W(p, 'k psi_d/1', 'alpha_d_L/2');
W(p, 'alpha_d/1', 'alpha_d_R/1'); W(p, 'k psi_d/1', 'alpha_d_R/2');
W(p, 'alpha_L/1', 'alpha_L out/1', 'alpha_L'); W(p, 'alpha_R/1', 'alpha_R out/1', 'alpha_R');
W(p, 'alpha_d_L/1', 'alpha_d_L out/1', 'alpha_d_L'); W(p, 'alpha_d_R/1', 'alpha_d_R out/1', 'alpha_d_R');
W(p, 'Integrador psi/1', 'psi out/1'); W(p, 'Integrador psi_d/1', 'psi_d out/1');
end

function referencia_posicion(cc)
% Referencia de posicion del firmware ('irx', balance_F3.h balRef/balIrx;
% control_D9_paso.m): avance de xr_D [m] en xr_T [s] desde t = xr_t0, perfil
% cicloidal, tau = sat(t - xr_t0, 0, xr_T):
%   x_r = D (tau/T - sin(2 pi tau/T)/(2 pi)),  v_r = D/T (1 - cos(2 pi tau/T))
%   xr_ff >= 1: theta_r = a_r/g, thetad_r = j_r/g (solo mientras avanza)
%   xr_ff >= 2: tension de prealimentacion u_ff = xr_kv v_r + xr_v0 tanh(v_r/0,01)
% La ley ve s - r; u_ff se suma a la tension en el modo directo, antes de fv.
% ctrl.xr_D = 0: apagada (s sin cambio, u_ff = 0).
f = [cc '/Referencia de posicion'];
pos = get_param([cc '/Ley de control'], 'Position');
add_block('built-in/Subsystem', f, 'Position', [pos(1)-160 pos(2) pos(1)-50 pos(2)+60]);
A(f, 'simulink/Sources/In1', 's', P(0, 6, 'puerto'));
% tiempo desde el armado (como el del freno y la rampa)
A(f, 'simulink/Discrete/Unit Delay', 't anterior', P(0, 0), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(f, 'simulink/Math Operations/Bias', 't', P(1, 0), 'Bias', 'Ts');
A(f, 'simulink/Math Operations/Bias', 't - t0', P(2, 0), 'Bias', '-ctrl.xr_t0');
A(f, 'simulink/Discontinuities/Saturation', 'tau', P(3, 0), 'UpperLimit', 'ctrl.xr_T', 'LowerLimit', '0');
A(f, 'simulink/Sources/Constant', 'T', P(3, 1), 'Value', 'ctrl.xr_T');
A(f, 'simulink/Sources/Constant', '2 pi', P(3, 2), 'Value', '2*pi');
% x_r
A(f, 'simulink/Math Operations/Divide', 'tau sobre T', P(4, 0));
A(f, 'simulink/Math Operations/Gain', '2 pi tau', P(4, 1), 'Gain', '2*pi');
A(f, 'simulink/Math Operations/Divide', 'fase', P(5, 1));
A(f, 'simulink/Math Operations/Trigonometric Function', 'sin', P(6, 1), 'Operator', 'sin');
A(f, 'simulink/Math Operations/Divide', 'sin sobre 2 pi', P(7, 1));
A(f, 'simulink/Math Operations/Sum', 'perfil', P(8, 0), 'Inputs', '+-');
A(f, 'simulink/Math Operations/Gain', 'x_r', P(9, 0), 'Gain', 'ctrl.xr_D');
% v_r
A(f, 'simulink/Math Operations/Trigonometric Function', 'cos', P(6, 2), 'Operator', 'cos');
A(f, 'simulink/Math Operations/Bias', '1 - cos (menos)', P(7, 2), 'Bias', '-1');
A(f, 'simulink/Math Operations/Gain', 'v_r', P(8, 2), 'Gain', '-ctrl.xr_D/ctrl.xr_T');
% theta_r = a_r/g y su derivada, solo con 0 < t - t0 < T
A(f, 'simulink/Math Operations/Gain', 'w tau', P(5, 3), 'Gain', '2*pi/ctrl.xr_T');
A(f, 'simulink/Math Operations/Trigonometric Function', 'sin w tau', P(6, 3), 'Operator', 'sin');
A(f, 'simulink/Math Operations/Trigonometric Function', 'cos w tau', P(6, 4), 'Operator', 'cos');
A(f, 'simulink/Math Operations/Gain', 'a_r', P(7, 3), 'Gain', 'ctrl.xr_D/ctrl.xr_T*(2*pi/ctrl.xr_T)');
A(f, 'simulink/Math Operations/Gain', 'j_r', P(7, 4), 'Gain', 'ctrl.xr_D/ctrl.xr_T*(2*pi/ctrl.xr_T)^2');
A(f, 'simulink/Logic and Bit Operations/Compare To Constant', 'empezo', P(3, 4), 'relop', '>', 'const', '0');
A(f, 'simulink/Logic and Bit Operations/Compare To Constant', 'no termino', P(3, 5), 'relop', '<', 'const', 'ctrl.xr_T');
A(f, 'simulink/Logic and Bit Operations/Logical Operator', 'avanzando', P(4, 5), 'Operator', 'AND');
A(f, 'simulink/Sources/Constant', 'cero', P(7, 6), 'Value', '0');
A(f, 'simulink/Signal Routing/Switch', 'a_r (avanzando)', P(8, 3), 'Criteria', 'u2 ~= 0');
A(f, 'simulink/Signal Routing/Switch', 'j_r (avanzando)', P(8, 4), 'Criteria', 'u2 ~= 0');
A(f, 'simulink/Sources/Constant', 'g', P(8, 5), 'Value', '9.81');
A(f, 'simulink/Math Operations/Divide', 'theta_r', P(9, 3));
A(f, 'simulink/Math Operations/Divide', 'thetad_r', P(9, 4));
A(f, 'simulink/Sources/Constant', 'con inclinacion', P(9, 5), 'Value', 'double(ctrl.xr_ff >= 1)');
A(f, 'simulink/Signal Routing/Switch', 'theta_r usado', P(10, 3), 'Criteria', 'u2 ~= 0');
A(f, 'simulink/Signal Routing/Switch', 'thetad_r usado', P(10, 4), 'Criteria', 'u2 ~= 0');
% prealimentacion
A(f, 'simulink/Math Operations/Gain', 'fem (xr_kv v_r)', P(9, 1), 'Gain', 'ctrl.xr_kv');
A(f, 'simulink/Sources/Constant', '0,01 m por s', P(8, 6), 'Value', '0.01');
A(f, 'simulink/Math Operations/Divide', 'v_r sobre 0,01', P(9, 2));
A(f, 'simulink/Math Operations/Trigonometric Function', 'tanh', P(10, 2), 'Operator', 'tanh');
A(f, 'simulink/Math Operations/Gain', 'Coulomb (xr_v0)', P(11, 2), 'Gain', 'ctrl.xr_v0');
A(f, 'simulink/Math Operations/Sum', 'u_ff', P(12, 1), 'Inputs', '++');
A(f, 'simulink/Sources/Constant', 'con tension', P(12, 3), 'Value', 'double(ctrl.xr_ff >= 2)');
A(f, 'simulink/Signal Routing/Switch', 'u_ff usada', P(13, 1), 'Criteria', 'u2 ~= 0');
% referencia completa, encendido y error
A(f, 'simulink/Signal Routing/Mux', 'r', P(11, 4), 'Inputs', '4');
A(f, 'simulink/Sources/Constant', 'encendida', P(12, 5), 'Value', 'double(ctrl.xr_D ~= 0)');
A(f, 'simulink/Sources/Constant', 'r nula', P(12, 6), 'Value', 'zeros(4,1)');
A(f, 'simulink/Signal Routing/Switch', 'r usada', P(13, 4), 'Criteria', 'u2 ~= 0');
A(f, 'simulink/Signal Routing/Switch', 'u_ff final', P(14, 1), 'Criteria', 'u2 ~= 0');
A(f, 'simulink/Math Operations/Sum', 's - r', P(14, 5), 'Inputs', '+-');
A(f, 'simulink/Sinks/Out1', 'error de estado', P(15, 5, 'puerto'));
A(f, 'simulink/Sinks/Out1', 'u_ff out', P(15, 1, 'puerto'));
W(f, 't anterior/1', 't/1'); W(f, 't/1', 't anterior/1'); W(f, 't/1', 't - t0/1');
W(f, 't - t0/1', 'tau/1');
W(f, 'tau/1', 'tau sobre T/1'); W(f, 'T/1', 'tau sobre T/2');
W(f, 'tau/1', '2 pi tau/1'); W(f, '2 pi tau/1', 'fase/1'); W(f, 'T/1', 'fase/2');
W(f, 'fase/1', 'sin/1'); W(f, 'sin/1', 'sin sobre 2 pi/1'); W(f, '2 pi/1', 'sin sobre 2 pi/2');
W(f, 'tau sobre T/1', 'perfil/1'); W(f, 'sin sobre 2 pi/1', 'perfil/2'); W(f, 'perfil/1', 'x_r/1');
W(f, 'fase/1', 'cos/1'); W(f, 'cos/1', '1 - cos (menos)/1'); W(f, '1 - cos (menos)/1', 'v_r/1');
W(f, 'tau/1', 'w tau/1'); W(f, 'w tau/1', 'sin w tau/1'); W(f, 'w tau/1', 'cos w tau/1');
W(f, 'sin w tau/1', 'a_r/1'); W(f, 'cos w tau/1', 'j_r/1');
W(f, 't - t0/1', 'empezo/1'); W(f, 't - t0/1', 'no termino/1');
W(f, 'empezo/1', 'avanzando/1'); W(f, 'no termino/1', 'avanzando/2');
W(f, 'a_r/1', 'a_r (avanzando)/1'); W(f, 'avanzando/1', 'a_r (avanzando)/2'); W(f, 'cero/1', 'a_r (avanzando)/3');
W(f, 'j_r/1', 'j_r (avanzando)/1'); W(f, 'avanzando/1', 'j_r (avanzando)/2'); W(f, 'cero/1', 'j_r (avanzando)/3');
W(f, 'a_r (avanzando)/1', 'theta_r/1'); W(f, 'g/1', 'theta_r/2');
W(f, 'j_r (avanzando)/1', 'thetad_r/1'); W(f, 'g/1', 'thetad_r/2');
W(f, 'theta_r/1', 'theta_r usado/1'); W(f, 'con inclinacion/1', 'theta_r usado/2'); W(f, 'cero/1', 'theta_r usado/3');
W(f, 'thetad_r/1', 'thetad_r usado/1'); W(f, 'con inclinacion/1', 'thetad_r usado/2'); W(f, 'cero/1', 'thetad_r usado/3');
W(f, 'v_r/1', 'fem (xr_kv v_r)/1'); W(f, 'v_r/1', 'v_r sobre 0,01/1'); W(f, '0,01 m por s/1', 'v_r sobre 0,01/2');
W(f, 'v_r sobre 0,01/1', 'tanh/1');
W(f, 'tanh/1', 'Coulomb (xr_v0)/1');
W(f, 'fem (xr_kv v_r)/1', 'u_ff/1'); W(f, 'Coulomb (xr_v0)/1', 'u_ff/2');
W(f, 'u_ff/1', 'u_ff usada/1'); W(f, 'con tension/1', 'u_ff usada/2'); W(f, 'cero/1', 'u_ff usada/3');
W(f, 'x_r/1', 'r/1'); W(f, 'v_r/1', 'r/2'); W(f, 'theta_r usado/1', 'r/3'); W(f, 'thetad_r usado/1', 'r/4');
W(f, 'r/1', 'r usada/1'); W(f, 'encendida/1', 'r usada/2'); W(f, 'r nula/1', 'r usada/3');
W(f, 'u_ff usada/1', 'u_ff final/1'); W(f, 'encendida/1', 'u_ff final/2'); W(f, 'cero/1', 'u_ff final/3');
W(f, 's/1', 's - r/1'); W(f, 'r usada/1', 's - r/2');
W(f, 's - r/1', 'error de estado/1'); W(f, 'u_ff final/1', 'u_ff out/1');
nombrar(f, 'x_r/1', 'x_r'); nombrar(f, 'v_r/1', 'v_r'); nombrar(f, 'tau/1', 'tau');
% en el ciclo de control: la ley ve s - r; u_ff entra a la ley
delete_line(cc, 'Estimacion del estado/1', 'Ley de control/1');
W(cc, 'Estimacion del estado/1', 'Referencia de posicion/1');
W(cc, 'Referencia de posicion/1', 'Ley de control/1', 's - r');
d = [cc '/Ley de control'];
A(d, 'simulink/Sources/In1', 'u_ff', P(0, 11, 'puerto'));   % entrada 6
delete_line(d, 'por la rampa/1', 'Filtro fv/1');
A(d, 'simulink/Math Operations/Sum', 'v + u_ff', P(2, 2), 'Inputs', '++');
W(d, 'por la rampa/1', 'v + u_ff/1'); W(d, 'u_ff/1', 'v + u_ff/2');
W(d, 'v + u_ff/1', 'Filtro fv/1');
W(cc, 'Referencia de posicion/2', 'Ley de control/6', 'u_ff');
end

function yaw_cascada(cc)
% Cascada (modo 2) como el firmware del 5/12 (balance_F3.h, control_D9_paso.m):
% (1) prealimentacion de la referencia de posicion en velocidad de rueda,
%     r_ff = v_r/r_w - thetad_r (con xr_ff >= 2), sumada a r fuera de la rampa;
% (2) yaw: psi = r_w signo q ((pR - c0R) - (pL - c0L))/d_w; referencia de giro
%     cicloidal psi_r (0 a yr_D en yr_T desde yr_t0); e = psi_r - psi;
%     dW = sat(Kp e + Ki int(e) + d_w psi_r_d/r_w, dWMax), anti-windup condicional;
% (3) consignas por rueda r_L = r - dW/2, r_R = r + dW/2 al PI de cada motor.
% Con kpYawW = kiYawW = 0 y sin irx queda igual que antes.
% --- (1) r_ff en la referencia de posicion ---
f = [cc '/Referencia de posicion'];
A(f, 'simulink/Sources/Constant', 'r_w', P(9, 9), 'Value', 'ctrl.r_w');
A(f, 'simulink/Math Operations/Divide', 'v_r sobre r_w', P(10, 9));
A(f, 'simulink/Math Operations/Sum', 'r_ff', P(11, 9), 'Inputs', '+-');
A(f, 'simulink/Signal Routing/Switch', 'r_ff usada', P(12, 9), 'Criteria', 'u2 ~= 0');
A(f, 'simulink/Signal Routing/Switch', 'r_ff final', P(14, 9), 'Criteria', 'u2 ~= 0');
A(f, 'simulink/Sinks/Out1', 'r_ff out', P(15, 9, 'puerto'));
W(f, 'v_r/1', 'v_r sobre r_w/1'); W(f, 'r_w/1', 'v_r sobre r_w/2');
W(f, 'v_r sobre r_w/1', 'r_ff/1'); W(f, 'thetad_r/1', 'r_ff/2');
W(f, 'r_ff/1', 'r_ff usada/1'); W(f, 'con tension/1', 'r_ff usada/2'); W(f, 'cero/1', 'r_ff usada/3');
W(f, 'r_ff usada/1', 'r_ff final/1'); W(f, 'encendida/1', 'r_ff final/2'); W(f, 'cero/1', 'r_ff final/3');
W(f, 'r_ff final/1', 'r_ff out/1');
% --- (2) rumbo ---
y = [cc '/Rumbo (yaw)'];
pos = get_param([cc '/Ley de control'], 'Position');
add_block('built-in/Subsystem', y, 'Position', [pos(1) pos(4)+40 pos(1)+120 pos(4)+110]);
A(y, 'simulink/Sources/In1', 'pL', P(0, 0, 'puerto'));
A(y, 'simulink/Sources/In1', 'pR', P(0, 2, 'puerto'));
primer_ciclo(y, P(1, 4));
for X = {'L', 'R'}
    k = 1 + strcmp(X{1}, 'R');
    A(y, 'simulink/Discrete/Unit Delay', ['c0' X{1} ' anterior'], P(1, 2*k - 1), 'SampleTime', 'Ts', 'InitialCondition', '0');
    A(y, 'simulink/Signal Routing/Switch', ['c0' X{1}], P(2, 2*k - 2), 'Criteria', 'u2 ~= 0');
    A(y, 'simulink/Math Operations/Sum', ['p' X{1} ' - c0' X{1}], P(3, 2*k - 2), 'Inputs', '+-');
    W(y, ['p' X{1} '/1'], ['c0' X{1} '/1']); W(y, 'primer ciclo/1', ['c0' X{1} '/2']);
    W(y, ['c0' X{1} ' anterior/1'], ['c0' X{1} '/3']); W(y, ['c0' X{1} '/1'], ['c0' X{1} ' anterior/1']);
    W(y, ['p' X{1} '/1'], ['p' X{1} ' - c0' X{1} '/1']); W(y, ['c0' X{1} '/1'], ['p' X{1} ' - c0' X{1} '/2']);
end
A(y, 'simulink/Math Operations/Sum', 'R - L', P(4, 1), 'Inputs', '+-');
A(y, 'simulink/Math Operations/Gain', 'r_w signo q', P(5, 1), 'Gain', 'ctrl.r_w*ctrl.signo*ctrl.q');
A(y, 'simulink/Sources/Constant', 'd_w', P(5, 2), 'Value', 'ctrl.dw');
A(y, 'simulink/Math Operations/Divide', 'psi', P(6, 1));
W(y, 'pR - c0R/1', 'R - L/1'); W(y, 'pL - c0L/1', 'R - L/2');
W(y, 'R - L/1', 'r_w signo q/1'); W(y, 'r_w signo q/1', 'psi/1'); W(y, 'd_w/1', 'psi/2');
% referencia de giro
A(y, 'simulink/Discrete/Unit Delay', 't anterior', P(1, 6), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(y, 'simulink/Math Operations/Bias', 't', P(2, 6), 'Bias', 'Ts');
A(y, 'simulink/Math Operations/Bias', 'tau', P(3, 6), 'Bias', '-ctrl.yr_t0');
A(y, 'simulink/Discontinuities/Saturation', 'tau en [0, T]', P(4, 6), 'UpperLimit', 'ctrl.yr_T', 'LowerLimit', '0');
A(y, 'simulink/Sources/Constant', 'T', P(4, 7), 'Value', 'ctrl.yr_T');
A(y, 'simulink/Sources/Constant', '2 pi', P(4, 8), 'Value', '2*pi');
A(y, 'simulink/Math Operations/Divide', 'tau sobre T', P(5, 6));
A(y, 'simulink/Math Operations/Gain', 'w tau', P(5, 7), 'Gain', '2*pi/ctrl.yr_T');
A(y, 'simulink/Math Operations/Trigonometric Function', 'sin', P(6, 7), 'Operator', 'sin');
A(y, 'simulink/Math Operations/Divide', 'sin sobre 2 pi', P(7, 7));
A(y, 'simulink/Math Operations/Sum', 'perfil', P(8, 6), 'Inputs', '+-');
A(y, 'simulink/Math Operations/Gain', 'psi_r (giro)', P(9, 6), 'Gain', 'ctrl.yr_D');
A(y, 'simulink/Math Operations/Trigonometric Function', 'cos', P(6, 8), 'Operator', 'cos');
A(y, 'simulink/Math Operations/Bias', 'cos - 1', P(7, 8), 'Bias', '-1');
A(y, 'simulink/Math Operations/Gain', 'psi_r_d (giro)', P(8, 8), 'Gain', '-ctrl.yr_D/ctrl.yr_T');
A(y, 'simulink/Logic and Bit Operations/Compare To Constant', 'termino', P(3, 9), 'relop', '>=', 'const', 'ctrl.yr_T');
A(y, 'simulink/Logic and Bit Operations/Compare To Constant', 'empezo', P(3, 10), 'relop', '>', 'const', '0');
A(y, 'simulink/Sources/Constant', 'yr_D', P(9, 9), 'Value', 'ctrl.yr_D');
A(y, 'simulink/Sources/Constant', 'cero', P(9, 10), 'Value', '0');
A(y, 'simulink/Signal Routing/Switch', 'psi_r antes', P(10, 7), 'Criteria', 'u2 ~= 0');
A(y, 'simulink/Signal Routing/Switch', 'psi_r', P(11, 7), 'Criteria', 'u2 ~= 0');
A(y, 'simulink/Signal Routing/Switch', 'psi_r_d antes', P(10, 9), 'Criteria', 'u2 ~= 0');
A(y, 'simulink/Signal Routing/Switch', 'psi_r_d', P(11, 9), 'Criteria', 'u2 ~= 0');
W(y, 't anterior/1', 't/1'); W(y, 't/1', 't anterior/1'); W(y, 't/1', 'tau/1'); W(y, 'tau/1', 'tau en [0, T]/1');
W(y, 'tau en [0, T]/1', 'tau sobre T/1'); W(y, 'T/1', 'tau sobre T/2');
W(y, 'tau en [0, T]/1', 'w tau/1'); W(y, 'w tau/1', 'sin/1'); W(y, 'sin/1', 'sin sobre 2 pi/1'); W(y, '2 pi/1', 'sin sobre 2 pi/2');
W(y, 'tau sobre T/1', 'perfil/1'); W(y, 'sin sobre 2 pi/1', 'perfil/2'); W(y, 'perfil/1', 'psi_r (giro)/1');
W(y, 'w tau/1', 'cos/1'); W(y, 'cos/1', 'cos - 1/1'); W(y, 'cos - 1/1', 'psi_r_d (giro)/1');
W(y, 'tau/1', 'termino/1'); W(y, 'tau/1', 'empezo/1');
% psi_r = tau >= T ? D : (tau > 0 ? perfil : 0);  psi_r_d = tau >= T ? 0 : (tau > 0 ? perfil_d : 0)
W(y, 'psi_r (giro)/1', 'psi_r antes/1'); W(y, 'empezo/1', 'psi_r antes/2'); W(y, 'cero/1', 'psi_r antes/3');
W(y, 'yr_D/1', 'psi_r/1'); W(y, 'termino/1', 'psi_r/2'); W(y, 'psi_r antes/1', 'psi_r/3');
W(y, 'psi_r_d (giro)/1', 'psi_r_d antes/1'); W(y, 'empezo/1', 'psi_r_d antes/2'); W(y, 'cero/1', 'psi_r_d antes/3');
W(y, 'cero/1', 'psi_r_d/1'); W(y, 'termino/1', 'psi_r_d/2'); W(y, 'psi_r_d antes/1', 'psi_r_d/3');
% PI de rumbo con prealimentacion, saturacion y anti-windup condicional
A(y, 'simulink/Math Operations/Sum', 'e', P(8, 1), 'Inputs', '+-');
A(y, 'simulink/Math Operations/Gain', 'Kp', P(9, 1), 'Gain', 'ctrl.kpYawW');
A(y, 'simulink/Discrete/Unit Delay', 'integral', P(9, 3), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(y, 'simulink/Math Operations/Gain', 'Ki', P(10, 3), 'Gain', 'ctrl.kiYawW');
A(y, 'simulink/Math Operations/Gain', 'd_w psi_r_d', P(12, 9), 'Gain', 'ctrl.dw');
A(y, 'simulink/Sources/Constant', 'r_w', P(12, 10), 'Value', 'ctrl.r_w');
A(y, 'simulink/Math Operations/Divide', 'prealimentacion', P(13, 9));
A(y, 'simulink/Math Operations/Sum', 'dW pedido', P(14, 2), 'Inputs', '+++');
A(y, 'simulink/Discontinuities/Saturation', 'dW', P(15, 2), 'UpperLimit', 'ctrl.dWMax', 'LowerLimit', '-ctrl.dWMax');
A(y, 'simulink/Math Operations/Abs', '|dW pedido|', P(15, 3));
A(y, 'simulink/Logic and Bit Operations/Compare To Constant', 'satura', P(16, 3), 'relop', '>', 'const', 'ctrl.dWMax');
A(y, 'simulink/Math Operations/Product', 'e dW', P(15, 4));
A(y, 'simulink/Logic and Bit Operations/Compare To Constant', 'empuja', P(16, 4), 'relop', '>', 'const', '0');
A(y, 'simulink/Logic and Bit Operations/Logical Operator', 'no integrar', P(17, 3), 'Operator', 'AND');
A(y, 'simulink/Math Operations/Gain', 'e Ts', P(10, 4), 'Gain', 'Ts');
A(y, 'simulink/Sources/Constant', 'cero (integral)', P(11, 5), 'Value', '0');
A(y, 'simulink/Signal Routing/Switch', 'anti-windup', P(18, 4), 'Criteria', 'u2 ~= 0');
A(y, 'simulink/Math Operations/Sum', 'integral + paso', P(19, 3), 'Inputs', '++');
A(y, 'simulink/Sources/Constant', 'yaw encendido', P(16, 1), 'Value', 'double(ctrl.kpYawW ~= 0 || ctrl.kiYawW ~= 0)');
A(y, 'simulink/Signal Routing/Switch', 'dW final', P(17, 1), 'Criteria', 'u2 ~= 0');
A(y, 'simulink/Sinks/Out1', 'dW out', P(18, 1, 'puerto'));
A(y, 'simulink/Sinks/Out1', 'psi out', P(18, 0, 'puerto'));
W(y, 'psi_r/1', 'e/1'); W(y, 'psi/1', 'e/2');
W(y, 'e/1', 'Kp/1'); W(y, 'integral/1', 'Ki/1');
W(y, 'psi_r_d/1', 'd_w psi_r_d/1'); W(y, 'd_w psi_r_d/1', 'prealimentacion/1'); W(y, 'r_w/1', 'prealimentacion/2');
W(y, 'Kp/1', 'dW pedido/1'); W(y, 'Ki/1', 'dW pedido/2'); W(y, 'prealimentacion/1', 'dW pedido/3');
W(y, 'dW pedido/1', 'dW/1');
W(y, 'dW pedido/1', '|dW pedido|/1'); W(y, '|dW pedido|/1', 'satura/1');
W(y, 'e/1', 'e dW/1'); W(y, 'dW pedido/1', 'e dW/2'); W(y, 'e dW/1', 'empuja/1');
W(y, 'satura/1', 'no integrar/1'); W(y, 'empuja/1', 'no integrar/2');
W(y, 'e/1', 'e Ts/1');
W(y, 'cero (integral)/1', 'anti-windup/1'); W(y, 'no integrar/1', 'anti-windup/2'); W(y, 'e Ts/1', 'anti-windup/3');
W(y, 'integral/1', 'integral + paso/1'); W(y, 'anti-windup/1', 'integral + paso/2'); W(y, 'integral + paso/1', 'integral/1');
W(y, 'dW/1', 'dW final/1'); W(y, 'yaw encendido/1', 'dW final/2'); W(y, 'cero/1', 'dW final/3');
W(y, 'dW final/1', 'dW out/1'); W(y, 'psi/1', 'psi out/1');
set_param([y '/psi out'], 'Port', '2');
nombrar(y, 'psi/1', 'psi'); nombrar(y, 'e/1', 'e'); nombrar(y, 'psi_r/1', 'psi_r');
% --- (3) consignas por rueda en la ley de control ---
d = [cc '/Ley de control'];
A(d, 'simulink/Sources/In1', 'dW', P(0, 12, 'puerto'));     % entrada 7
A(d, 'simulink/Sources/In1', 'r_ff', P(0, 13, 'puerto'));   % entrada 8
borrar(d, {'r (signo de las cuentas)'});
A(d, 'simulink/Math Operations/Sum', 'r + r_ff', P(3, 4), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'dW medio', P(3, 7), 'Gain', '0.5');
A(d, 'simulink/Math Operations/Sum', 'r_L', P(4, 3), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Sum', 'r_R', P(4, 5), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'signo L', P(4, 2), 'Gain', 'ctrl.signo');
A(d, 'simulink/Math Operations/Gain', 'signo R', P(4, 6), 'Gain', 'ctrl.signo');
delete_line(d, 'por la rampa/1', 'r modo/1');
W(d, 'por la rampa/1', 'r + r_ff/1'); W(d, 'r_ff/1', 'r + r_ff/2');
W(d, 'dW/1', 'dW medio/1');
W(d, 'r + r_ff/1', 'r_L/1'); W(d, 'dW medio/1', 'r_L/2');
W(d, 'r + r_ff/1', 'r_R/1'); W(d, 'dW medio/1', 'r_R/2');
W(d, 'r_L/1', 'signo L/1'); W(d, 'r_R/1', 'signo R/1');
W(d, 'signo L/1', 'eL/1'); W(d, 'signo R/1', 'eR/1');
W(d, 'r + r_ff/1', 'r modo/1');
% --- conexiones en el ciclo de control ---
W(cc, 'pL/1', 'Rumbo (yaw)/1'); W(cc, 'pR/1', 'Rumbo (yaw)/2');
W(cc, 'Rumbo (yaw)/1', 'Ley de control/7', 'dW');
W(cc, 'Referencia de posicion/3', 'Ley de control/8', 'r_ff');
end

function referencia_secuencia(cc)
% Varios comandos por simulacion, como el firmware (irx y girar sucesivos):
% ctrl.xr_D, xr_T, xr_t0 (y yr_*) pasan a ser vectores, un elemento por
% comando. Cada bloque del perfil opera elemento a elemento (ganancias con
% ./ y .*) y una suma de elementos junta los segmentos antes de armar la
% referencia: x_r = sum D_i f((t - t0_i)/T_i), y lo mismo con v_r, a_r, j_r,
% psi_r y psi_r_d. Con un solo comando (escalares) da lo mismo que antes.
f = [cc '/Referencia de posicion'];
set_param([f '/v_r'], 'Gain', '-ctrl.xr_D./ctrl.xr_T');
set_param([f '/w tau'], 'Gain', '2*pi./ctrl.xr_T');
set_param([f '/a_r'], 'Gain', 'ctrl.xr_D./ctrl.xr_T.*(2*pi./ctrl.xr_T)');
set_param([f '/j_r'], 'Gain', 'ctrl.xr_D./ctrl.xr_T.*(2*pi./ctrl.xr_T).^2');
set_param([f '/encendida'], 'Value', 'double(any(ctrl.xr_D ~= 0))');
for b = {'x_r', 'v_r', 'a_r (avanzando)', 'j_r (avanzando)'}, sumar_segmentos(f, b{1}); end
y = [cc '/Rumbo (yaw)'];
set_param([y '/w tau'], 'Gain', '2*pi./ctrl.yr_T');
set_param([y '/psi_r_d (giro)'], 'Gain', '-ctrl.yr_D./ctrl.yr_T');
for b = {'psi_r', 'psi_r_d'}, sumar_segmentos(y, b{1}); end
end

function sumar_segmentos(sys, b)
% Inserta una suma de elementos a la salida de b (un solo puerto '+': suma
% las componentes del vector) y le pasa todos los destinos de b.
dd = destinos([sys '/' b]);
for k = 1:numel(dd), delete_line(sys, [b '/1'], dd{k}); end
pos = get_param([sys '/' b], 'Position');
n = ['suma ' b];
A(sys, 'simulink/Math Operations/Sum', n, pos + [95 0 55 0], 'Inputs', '+', 'IconShape', 'rectangular');
W(sys, [b '/1'], [n '/1']);
for k = 1:numel(dd), W(sys, [n '/1'], dd{k}); end
end

function modo3_pd(d)
% Modo 3 (PD + PI): la salida de "por la rampa" es la aceleracion de rueda
% pedida, u = -(K_theta theta + K_omega theta_d) (ctrl.Ko con ceros en x y
% x_d), y "r integrada" la integra (Euler hacia atras, r_k = r_{k-1} + Ts u_k),
% saturada en +-ctrl.r_acc_max. En los modos 1 y 2 el conmutador deja pasar
% la salida sin integrar. Igual que P17/parche_modo3_copia.m de D9.
pos = get_param([d '/r + r_ff'], 'Position');
delete_line(d, 'por la rampa/1', 'r + r_ff/1');
A(d, 'simulink/Discrete/Discrete-Time Integrator', 'r integrada (modo 3)', pos + [-260 60 -220 70], ...
    'IntegratorMethod', 'Integration: Backward Euler', 'gainval', '1', 'SampleTime', '-1', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'ctrl.r_acc_max', 'LowerSaturationLimit', '-ctrl.r_acc_max');
A(d, 'simulink/Sources/Constant', 'modo 3', pos + [-200 120 -170 120], 'Value', 'double(ctrl.modo == 3)');
A(d, 'simulink/Signal Routing/Switch', 'r segun modo', pos + [-110 0 -90 30], 'Criteria', 'u2 ~= 0');
W(d, 'por la rampa/1', 'r integrada (modo 3)/1');
W(d, 'r integrada (modo 3)/1', 'r segun modo/1');
W(d, 'modo 3/1', 'r segun modo/2');
W(d, 'por la rampa/1', 'r segun modo/3');
W(d, 'r segun modo/1', 'r + r_ff/1');
set_param([d '/cascada'], 'Value', 'double(ctrl.modo >= 2)');
end

function filtro_fv(d)
% Pasabajos de la tension en el modo directo (firmware 'fv', balance_F3.h,
% control_D9_paso.m): vf = af vf(k-1) + (1 - af) v, af = exp(-2 pi fv Ts);
% ctrl.af = 0: apagado (vf = v). Va entre "por la rampa" y la rama directa;
% la cascada usa r sin filtrar.
delete_line(d, 'por la rampa/1', 'vo directo/1');
delete_line(d, 'por la rampa/1', 'Zona muerta directo/1');
pos = get_param([d '/vo directo'], 'Position');
f = [d '/Filtro fv'];
add_block('built-in/Subsystem', f, 'Position', [pos(1)-140 pos(2) pos(1)-40 pos(2)+50]);
A(f, 'simulink/Sources/In1', 'v', P(0, 1, 'puerto'));
A(f, 'simulink/Discrete/Unit Delay', 'vf anterior', P(1, 0), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(f, 'simulink/Math Operations/Gain', 'af', P(2, 0), 'Gain', 'ctrl.af');
A(f, 'simulink/Math Operations/Gain', '1 - af', P(2, 1), 'Gain', '1 - ctrl.af');
A(f, 'simulink/Math Operations/Sum', 'vf', P(3, 0), 'Inputs', '++');
A(f, 'simulink/Sinks/Out1', 'vf out', P(4, 0, 'puerto'));
W(f, 'vf anterior/1', 'af/1'); W(f, 'v/1', '1 - af/1');
W(f, 'af/1', 'vf/1'); W(f, '1 - af/1', 'vf/2');
W(f, 'vf/1', 'vf anterior/1'); W(f, 'vf/1', 'vf out/1');
W(d, 'por la rampa/1', 'Filtro fv/1');
W(d, 'Filtro fv/1', 'vo directo/1', 'v filtrada');
W(d, 'Filtro fv/1', 'Zona muerta directo/1');
end

function c = sin_cruces_por_cero(d)
c = false;
for b = {'solo empuja (+)', 'solo empuja (-)', 'contacto lado -', 'contacto lado +'}
    blk = [d '/' b{1}];
    if strcmp(get_param(blk, 'ZeroCross'), 'on')
        set_param(blk, 'ZeroCross', 'off');
        c = true;
    end
end
end

function sesgo_segun_filtro(d)
pos = get_param([d '/biasK'], 'Position');
A(d, 'simulink/Sources/Constant', 'sesgo inicial', [pos(1)-200 pos(2)+40 pos(1)-130 pos(2)+74], 'Value', 'kal.bias0');
A(d, 'simulink/Signal Routing/Multiport Switch', 'biasK segun filtro', [pos(1)-100 pos(2)-10 pos(1)-50 pos(2)+50], ...
    'DataPortOrder', 'Zero-based contiguous', 'Inputs', '3');
W(d, 'filtro/1', 'biasK segun filtro/1');
W(d, 'Kalman (2 estados)/2', 'biasK segun filtro/2');
W(d, 'sesgo inicial/1', 'biasK segun filtro/3');
W(d, 'sesgo inicial/1', 'biasK segun filtro/4');
W(d, 'biasK segun filtro/1', 'biasK/1');
end

%% ---------------- Caja: friccion de Coulomb sola ----------------
function c = caja_coulomb(lib, col)
% La caja no tiene friccion estatica propia medible (tau_s = tau_c) ni
% viscosa (b = 0, lsqnonlin -> 0): su friccion es Coulomb con el signo
% suavizado, tau_f1 = tau_c tanh(omega/w_s). Mismo resultado numerico que la
% forma de Stribeck con tau_s = tau_c y b = 0, con menos parametros.
p = [lib '/Caja reductora'];
c = getSimulinkBlockHandle([p '/Friccion/exp']) > 0;
if ~c, return, end
[src, dst] = puertos([p '/Friccion']);
pos = get_param([p '/Friccion'], 'Position');
borrar(p, {'Friccion'});
d = [p '/Friccion de Coulomb'];
add_block('built-in/Subsystem', d, 'Position', pos);
A(d, 'simulink/Sources/In1', 'omega', P(0, 0, 'puerto'));
A(d, 'simulink/Math Operations/Gain', '1 sobre w_s', P(1, 0), 'Gain', '1/w_s');
A(d, 'simulink/Math Operations/Trigonometric Function', 'signo suave (tanh)', P(2, 0), 'Operator', 'tanh');
A(d, 'simulink/Math Operations/Gain', 'tau_c', P(3, 0), 'Gain', 'tau_c');
A(d, 'simulink/Sinks/Out1', 'tau_f', P(4, 0, 'puerto'));
W(d, 'omega/1', '1 sobre w_s/1'); W(d, '1 sobre w_s/1', 'signo suave (tanh)/1');
W(d, 'signo suave (tanh)/1', 'tau_c/1'); W(d, 'tau_c/1', 'tau_f/1');
reconectar(p, 'Friccion de Coulomb', src, dst);
mk = Simulink.Mask.get(p);
for n = {'tau_s', 'w_st', 'b'}
    if ~isempty(mk.getParameter(n{1})), mk.removeParameter(n{1}); end
end
mk.Description = ['Engrane rigido de relacion N (sin juego ni elasticidad) con friccion de ' ...
    'Coulomb referida a la entrada, tau_c tanh(omega/w_s). Las inercias de la salida se ' ...
    'reflejan al eje de entrada como J/N^2 (mascara J_extra del Motor CC). Mecanica.'];
set_param(d, 'BackgroundColor', col.mecanica);
end

%% ---------------- Estimador del firmware (etapa 2) ----------------
function c = estimador(lib, col)
% Un ciclo de TaskControl (sensores/estimador_firmware.m), con bloques:
%   tiltAccel = -atan2(a_z, a_x) + comp xddEst(k-1)/9,81;  rate = giro en rad/s
%   filtro 0: Kalman de 2 estados;  1: solo giro con fuga;  2: complementario
%   velX = (velL + velR)/2 r_w;  xddEst = xddEst + 0,3 ((velX - velXant)/dt - xddEst)
p = [lib '/Estimador (firmware)'];
c = es_mfun([p '/TaskControl']);
if ~c, return, end
[src, dst] = puertos([p '/TaskControl']);
pos = get_param([p '/TaskControl'], 'Position');
borrar(p, {'TaskControl'});
d = [p '/Ciclo del estimador'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+130 pos(2)+130]);
dt = 'max(Ts,0.001)';
ent = {'ax_g', 'az_g', 'gy_dps', 'pL', 'pR'};
filas = [0 1 4 8 10];
for k = 1:5, A(d, 'simulink/Sources/In1', ent{k}, P(0, filas(k), 'puerto')); end
% angulo del acelerometro, compensado con la aceleracion de la base
A(d, 'simulink/Math Operations/Trigonometric Function', 'atan2(a_z, a_x)', P(1, 0), 'Operator', 'atan2');
A(d, 'simulink/Math Operations/Gain', 'menos', P(2, 0), 'Gain', '-1');
A(d, 'simulink/Discrete/Unit Delay', 'xddEst anterior', P(1, 2), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Math Operations/Gain', 'comp sobre g', P(2, 2), 'Gain', 'kal.comp/9.81');
A(d, 'simulink/Math Operations/Sum', 'tiltAccel', P(3, 1), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'invAng', P(4, 0), 'Gain', 'kal.invAng');
A(d, 'simulink/Math Operations/Gain', 'a rad por s', P(1, 4), 'Gain', 'kal.invGiro*pi/180');
% filtros
kalman2(d, P(4, 2));
A(d, 'simulink/Math Operations/Bias', 'menos offTilt', P(5, 2), 'Bias', '-kal.offTilt');
A(d, 'simulink/Math Operations/Gain', 'invAng (Kalman)', P(6, 2), 'Gain', 'kal.invAng');
A(d, 'simulink/Math Operations/Sum', 'rate - sesgo', P(6, 3), 'Inputs', '+-');
A(d, 'simulink/Discrete/Unit Delay', 'angGiro anterior', P(2, 5), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Math Operations/Gain', 'rate dt', P(2, 4), 'Gain', dt);
A(d, 'simulink/Math Operations/Sum', 'angGiro + rate dt', P(3, 5), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'fuga (tau 10 s)', P(4, 5), 'Gain', ['1 - ' dt '/10']);
A(d, 'simulink/Discrete/Unit Delay', 'thetaP anterior', P(2, 7), 'SampleTime', 'Ts', 'InitialCondition', 'kal.ang0');
A(d, 'simulink/Math Operations/Sum', 'thetaP + rate dt', P(3, 7), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'alphaF', P(4, 7), 'Gain', 'kal.alphaF');
A(d, 'simulink/Math Operations/Gain', '1 - alphaF', P(5, 1), 'Gain', '1 - kal.alphaF');
A(d, 'simulink/Math Operations/Sum', 'complementario', P(5, 7), 'Inputs', '++');
A(d, 'simulink/Sources/Constant', 'filtro', P(6, 5), 'Value', 'kal.filtro');
A(d, 'simulink/Signal Routing/Multiport Switch', 'thetaP segun filtro', P(7, 4), ...
    'DataPortOrder', 'Zero-based contiguous', 'Inputs', '3');
A(d, 'simulink/Signal Routing/Multiport Switch', 'thetaPDot segun filtro', P(7, 6), ...
    'DataPortOrder', 'Zero-based contiguous', 'Inputs', '3');
A(d, 'simulink/Math Operations/Bias', 'trim', P(8, 4), 'Bias', 'kal.trim*pi/180');
% encoders -> velocidad de la base -> aceleracion estimada
primer_ciclo(d, P(1, 12));
A(d, 'simulink/Discrete/Unit Delay', 'pL anterior', P(1, 9), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Discrete/Unit Delay', 'pR anterior', P(1, 11), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Math Operations/Sum', 'dL', P(2, 8), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Sum', 'dR', P(2, 10), 'Inputs', '+-');
A(d, 'simulink/Sources/Constant', 'cero', P(2, 12), 'Value', '0');
A(d, 'simulink/Signal Routing/Switch', 'dL (0 al arrancar)', P(3, 8), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Signal Routing/Switch', 'dR (0 al arrancar)', P(3, 10), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Math Operations/Sum', 'dL + dR', P(4, 9), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'velX', P(5, 9), 'Gain', ...
    ['kal.dir*2*pi/(' dt '*cuentas_rev)/2/N_red*r_rueda']);
A(d, 'simulink/Discrete/Unit Delay', 'velX anterior', P(5, 11), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Math Operations/Sum', 'dvelX', P(6, 10), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Gain', 'xdd', P(7, 10), 'Gain', ['1/' dt]);
A(d, 'simulink/Math Operations/Sum', 'xdd - xddEst', P(8, 10), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Gain', '0,3', P(9, 10), 'Gain', '0.3');
A(d, 'simulink/Math Operations/Sum', 'xddEst', P(10, 10), 'Inputs', '++');
sal = {'thetaP', 'thetaPDot', 'angAccel', 'biasK', 'xddEst out'};
filas = [4 6 0 3 10];
for k = 1:5, A(d, 'simulink/Sinks/Out1', sal{k}, P(11, filas(k), 'puerto')); end
W(d, 'az_g/1', 'atan2(a_z, a_x)/1'); W(d, 'ax_g/1', 'atan2(a_z, a_x)/2');
W(d, 'atan2(a_z, a_x)/1', 'menos/1');
W(d, 'xddEst/1', 'xddEst anterior/1'); W(d, 'xddEst anterior/1', 'comp sobre g/1');
W(d, 'menos/1', 'tiltAccel/1'); W(d, 'comp sobre g/1', 'tiltAccel/2');
W(d, 'tiltAccel/1', 'invAng/1'); W(d, 'invAng/1', 'angAccel/1');
W(d, 'gy_dps/1', 'a rad por s/1');
W(d, 'tiltAccel/1', 'Kalman (2 estados)/1'); W(d, 'a rad por s/1', 'Kalman (2 estados)/2');
W(d, 'Kalman (2 estados)/1', 'menos offTilt/1'); W(d, 'menos offTilt/1', 'invAng (Kalman)/1');
W(d, 'a rad por s/1', 'rate - sesgo/1'); W(d, 'Kalman (2 estados)/2', 'rate - sesgo/2');
sesgo_segun_filtro(d);
W(d, 'a rad por s/1', 'rate dt/1');
W(d, 'angGiro anterior/1', 'angGiro + rate dt/1'); W(d, 'rate dt/1', 'angGiro + rate dt/2');
W(d, 'angGiro + rate dt/1', 'fuga (tau 10 s)/1'); W(d, 'fuga (tau 10 s)/1', 'angGiro anterior/1');
W(d, 'thetaP anterior/1', 'thetaP + rate dt/1'); W(d, 'rate dt/1', 'thetaP + rate dt/2');
W(d, 'thetaP + rate dt/1', 'alphaF/1'); W(d, 'invAng/1', '1 - alphaF/1');
W(d, 'alphaF/1', 'complementario/1'); W(d, '1 - alphaF/1', 'complementario/2');
W(d, 'filtro/1', 'thetaP segun filtro/1');
W(d, 'invAng (Kalman)/1', 'thetaP segun filtro/2'); W(d, 'fuga (tau 10 s)/1', 'thetaP segun filtro/3');
W(d, 'complementario/1', 'thetaP segun filtro/4');
W(d, 'filtro/1', 'thetaPDot segun filtro/1');
W(d, 'rate - sesgo/1', 'thetaPDot segun filtro/2'); W(d, 'a rad por s/1', 'thetaPDot segun filtro/3');
W(d, 'a rad por s/1', 'thetaPDot segun filtro/4');
W(d, 'thetaP segun filtro/1', 'trim/1'); W(d, 'trim/1', 'thetaP/1'); W(d, 'trim/1', 'thetaP anterior/1');
W(d, 'thetaPDot segun filtro/1', 'thetaPDot/1');
W(d, 'pL/1', 'pL anterior/1'); W(d, 'pR/1', 'pR anterior/1');
W(d, 'pL/1', 'dL/1'); W(d, 'pL anterior/1', 'dL/2'); W(d, 'pR/1', 'dR/1'); W(d, 'pR anterior/1', 'dR/2');
W(d, 'cero/1', 'dL (0 al arrancar)/1'); W(d, 'primer ciclo/1', 'dL (0 al arrancar)/2'); W(d, 'dL/1', 'dL (0 al arrancar)/3');
W(d, 'cero/1', 'dR (0 al arrancar)/1'); W(d, 'primer ciclo/1', 'dR (0 al arrancar)/2'); W(d, 'dR/1', 'dR (0 al arrancar)/3');
W(d, 'dL (0 al arrancar)/1', 'dL + dR/1'); W(d, 'dR (0 al arrancar)/1', 'dL + dR/2');
W(d, 'dL + dR/1', 'velX/1'); W(d, 'velX/1', 'velX anterior/1');
W(d, 'velX/1', 'dvelX/1'); W(d, 'velX anterior/1', 'dvelX/2'); W(d, 'dvelX/1', 'xdd/1');
W(d, 'xdd/1', 'xdd - xddEst/1'); W(d, 'xddEst anterior/1', 'xdd - xddEst/2');
W(d, 'xdd - xddEst/1', '0,3/1'); W(d, 'xddEst anterior/1', 'xddEst/1'); W(d, '0,3/1', 'xddEst/2');
W(d, 'xddEst/1', 'xddEst out/1');
nombrar(d, 'tiltAccel/1', 'tiltAccel'); nombrar(d, 'a rad por s/1', 'rate'); nombrar(d, 'velX/1', 'velX');
reconectar(p, 'Ciclo del estimador', src, dst);
set_param(d, 'BackgroundColor', col.control);
end

function kalman2(sys, pos)
% Kalman_GetAngle del firmware (sensores/kalman_firmware.m) con bloques.
% P es simetrica (P01 = P10): tres retardos para P00, P01 y P11.
d = [sys '/Kalman (2 estados)'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+90 pos(2)+60]);
dt = 'max(Ts,0.001)';
A(d, 'simulink/Sources/In1', 'newAngle', P(0, 0, 'puerto'));
A(d, 'simulink/Sources/In1', 'newRate', P(0, 2, 'puerto'));
A(d, 'simulink/Discrete/Unit Delay', 'angulo', P(1, 0), 'SampleTime', 'Ts', ...
    'InitialCondition', 'kal.invAng*kal.ang0 + kal.offTilt');
A(d, 'simulink/Discrete/Unit Delay', 'sesgo', P(1, 3), 'SampleTime', 'Ts', 'InitialCondition', 'kal.bias0');
A(d, 'simulink/Discrete/Unit Delay', 'P00', P(1, 5), 'SampleTime', 'Ts', ...
    'InitialCondition', 'kalman_P0(Ts, kal.qang, kal.qbias, kal.rk, 1)');
A(d, 'simulink/Discrete/Unit Delay', 'P01', P(1, 7), 'SampleTime', 'Ts', ...
    'InitialCondition', 'kalman_P0(Ts, kal.qang, kal.qbias, kal.rk, 2)');
A(d, 'simulink/Discrete/Unit Delay', 'P11', P(1, 9), 'SampleTime', 'Ts', ...
    'InitialCondition', 'kalman_P0(Ts, kal.qang, kal.qbias, kal.rk, 3)');
% prediccion
A(d, 'simulink/Math Operations/Sum', 'rate', P(2, 2), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Gain', 'dt rate', P(3, 2), 'Gain', dt);
A(d, 'simulink/Math Operations/Sum', 'angulo predicho', P(4, 1), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'dt P11', P(2, 9), 'Gain', dt);
A(d, 'simulink/Math Operations/Gain', '2 P01', P(2, 7), 'Gain', '2');
A(d, 'simulink/Math Operations/Sum', 'dt P11 - 2 P01 + qang', P(3, 6), 'Inputs', '+-+');
A(d, 'simulink/Sources/Constant', 'qang', P(2, 6), 'Value', 'kal.qang');
A(d, 'simulink/Math Operations/Gain', 'por dt', P(4, 6), 'Gain', dt);
A(d, 'simulink/Math Operations/Sum', 'P00 predicho', P(5, 5), 'Inputs', '++');
A(d, 'simulink/Math Operations/Sum', 'P01 predicho', P(3, 8), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Bias', 'P11 predicho', P(2, 10), 'Bias', ['kal.qbias*' dt]);
% ganancias
A(d, 'simulink/Math Operations/Bias', 'S = P00 + rk', P(6, 6), 'Bias', 'kal.rk');
A(d, 'simulink/Discontinuities/Saturation', 'S >= 1e-4', P(7, 6), 'UpperLimit', 'inf', 'LowerLimit', '1e-4');
A(d, 'simulink/Math Operations/Divide', 'K0', P(8, 5));
A(d, 'simulink/Math Operations/Divide', 'K1', P(8, 8));
% correccion
A(d, 'simulink/Math Operations/Sum', 'innovacion', P(5, 0), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Product', 'K0 y', P(9, 1));
A(d, 'simulink/Math Operations/Product', 'K1 y', P(9, 3));
A(d, 'simulink/Math Operations/Sum', 'angulo corregido', P(10, 1), 'Inputs', '++');
A(d, 'simulink/Math Operations/Sum', 'sesgo corregido', P(10, 3), 'Inputs', '++');
A(d, 'simulink/Math Operations/Product', 'K0 P00', P(9, 5));
A(d, 'simulink/Math Operations/Product', 'K0 P01', P(9, 7));
A(d, 'simulink/Math Operations/Product', 'K1 P01', P(9, 9));
A(d, 'simulink/Math Operations/Sum', 'P00 nuevo', P(10, 5), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Sum', 'P01 nuevo', P(10, 7), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Sum', 'P11 nuevo', P(10, 9), 'Inputs', '+-');
A(d, 'simulink/Sinks/Out1', 'angle', P(11, 1, 'puerto'));
A(d, 'simulink/Sinks/Out1', 'bias', P(11, 3, 'puerto'));
W(d, 'newRate/1', 'rate/1'); W(d, 'sesgo/1', 'rate/2'); W(d, 'rate/1', 'dt rate/1');
W(d, 'angulo/1', 'angulo predicho/1'); W(d, 'dt rate/1', 'angulo predicho/2');
W(d, 'P11/1', 'dt P11/1'); W(d, 'P01/1', '2 P01/1');
W(d, 'dt P11/1', 'dt P11 - 2 P01 + qang/1'); W(d, '2 P01/1', 'dt P11 - 2 P01 + qang/2'); W(d, 'qang/1', 'dt P11 - 2 P01 + qang/3');
W(d, 'dt P11 - 2 P01 + qang/1', 'por dt/1');
W(d, 'P00/1', 'P00 predicho/1'); W(d, 'por dt/1', 'P00 predicho/2');
W(d, 'P01/1', 'P01 predicho/1'); W(d, 'dt P11/1', 'P01 predicho/2');
W(d, 'P11/1', 'P11 predicho/1');
W(d, 'P00 predicho/1', 'S = P00 + rk/1'); W(d, 'S = P00 + rk/1', 'S >= 1e-4/1');
W(d, 'P00 predicho/1', 'K0/1'); W(d, 'S >= 1e-4/1', 'K0/2');
W(d, 'P01 predicho/1', 'K1/1'); W(d, 'S >= 1e-4/1', 'K1/2');
W(d, 'newAngle/1', 'innovacion/1'); W(d, 'angulo predicho/1', 'innovacion/2');
W(d, 'K0/1', 'K0 y/1'); W(d, 'innovacion/1', 'K0 y/2');
W(d, 'K1/1', 'K1 y/1'); W(d, 'innovacion/1', 'K1 y/2');
W(d, 'angulo predicho/1', 'angulo corregido/1'); W(d, 'K0 y/1', 'angulo corregido/2');
W(d, 'sesgo/1', 'sesgo corregido/1'); W(d, 'K1 y/1', 'sesgo corregido/2');
W(d, 'K0/1', 'K0 P00/1'); W(d, 'P00 predicho/1', 'K0 P00/2');
W(d, 'K0/1', 'K0 P01/1'); W(d, 'P01 predicho/1', 'K0 P01/2');
W(d, 'K1/1', 'K1 P01/1'); W(d, 'P01 predicho/1', 'K1 P01/2');
W(d, 'P00 predicho/1', 'P00 nuevo/1'); W(d, 'K0 P00/1', 'P00 nuevo/2');
W(d, 'P01 predicho/1', 'P01 nuevo/1'); W(d, 'K0 P01/1', 'P01 nuevo/2');
W(d, 'P11 predicho/1', 'P11 nuevo/1'); W(d, 'K1 P01/1', 'P11 nuevo/2');
W(d, 'angulo corregido/1', 'angulo/1'); W(d, 'sesgo corregido/1', 'sesgo/1');
W(d, 'P00 nuevo/1', 'P00/1'); W(d, 'P01 nuevo/1', 'P01/1'); W(d, 'P11 nuevo/1', 'P11/1');
W(d, 'angulo corregido/1', 'angle/1'); W(d, 'sesgo corregido/1', 'bias/1');
nombrar(d, 'innovacion/1', 'y'); nombrar(d, 'K0/1', 'K0'); nombrar(d, 'K1/1', 'K1');
end

%% ---------------- Observador de estado completo (etapa 2) ----------------
function c = observador(lib, col)
% sensores/observador_paso.m con bloques: xa = xp + M (y - C xp - D u);  xp+ = Ad xa + Bd u
% y = [alpha (encoders); giro [rad/s]; -atan2(a_z, a_x) - offTilt]
p = [lib '/Observador de estado completo'];
c = es_mfun([p '/Observador']);
if ~c, return, end
[src, dst] = puertos([p '/Observador']);
pos = get_param([p '/Observador'], 'Position');
borrar(p, {'Observador'});
d = [p '/Ciclo del observador'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+130 pos(2)+110]);
ent = {'V', 'ax_g', 'az_g', 'gy_dps', 'pL', 'pR'};
filas = [8 4 3 2 0 1];
for k = 1:6, A(d, 'simulink/Sources/In1', ent{k}, P(0, filas(k), 'puerto')); end
alfa_encoders(d, 'obs.q_alpha', 'signo', 1);
mediciones(d, 'offTilt', 'obs.C');
A(d, 'simulink/Math Operations/Gain', 'signo V', P(1, 8), 'Gain', 'signo');
nucleo_observador(d, 'obs', '[obs.r_w*th0; 0; th0; 0; 0]', P(4, 6));
A(d, 'simulink/Sinks/Out1', 'z', P(6, 6, 'puerto'));
W(d, 'pL/1', 'Encoders a alpha/1'); W(d, 'pR/1', 'Encoders a alpha/2');
W(d, 'Encoders a alpha/1', 'Mediciones y/1');
W(d, 'gy_dps/1', 'Mediciones y/2'); W(d, 'az_g/1', 'Mediciones y/3'); W(d, 'ax_g/1', 'Mediciones y/4');
W(d, 'V/1', 'signo V/1');
W(d, 'Mediciones y/1', 'Nucleo del observador/1', 'y');
W(d, 'signo V/1', 'Nucleo del observador/2', 'u');
W(d, 'signo V/1', 'Nucleo del observador/3');
W(d, 'Nucleo del observador/1', 'z/1', 'x estimado');
reconectar(p, 'Ciclo del observador', src, dst);
set_param(d, 'BackgroundColor', col.control);
end

function nucleo_observador(sys, O, ini, pos)
% Entradas: y (mediciones), u_c (la tension que ve D en la correccion),
% u_p (la tension de la prediccion). Salida: xa (estimacion actual).
d = [sys '/Nucleo del observador'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+110 pos(2)+70]);
A(d, 'simulink/Sources/In1', 'y', P(0, 0, 'puerto'));
A(d, 'simulink/Sources/In1', 'u correccion', P(0, 2, 'puerto'));
A(d, 'simulink/Sources/In1', 'u prediccion', P(0, 4, 'puerto'));
A(d, 'simulink/Discrete/Unit Delay', 'x predicho', P(1, 3), 'SampleTime', 'Ts', 'InitialCondition', ini);
A(d, 'simulink/Math Operations/Gain', 'C', P(2, 1), 'Gain', [O '.C'], 'Multiplication', 'Matrix(K*u)');
A(d, 'simulink/Math Operations/Gain', 'D', P(2, 2), 'Gain', [O '.D'], 'Multiplication', 'Matrix(K*u)');
A(d, 'simulink/Math Operations/Sum', 'innovacion', P(3, 0), 'Inputs', '+--');
A(d, 'simulink/Math Operations/Gain', 'M', P(4, 0), 'Gain', [O '.M'], 'Multiplication', 'Matrix(K*u)');
A(d, 'simulink/Math Operations/Sum', 'x corregido', P(5, 1), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'Ad', P(6, 3), 'Gain', [O '.Ad'], 'Multiplication', 'Matrix(K*u)');
A(d, 'simulink/Math Operations/Gain', 'Bd', P(6, 4), 'Gain', [O '.Bd'], 'Multiplication', 'Matrix(K*u)');
A(d, 'simulink/Math Operations/Sum', 'prediccion', P(7, 3), 'Inputs', '++');
A(d, 'simulink/Sinks/Out1', 'xa', P(7, 1, 'puerto'));
W(d, 'x predicho/1', 'C/1'); W(d, 'u correccion/1', 'D/1');
W(d, 'y/1', 'innovacion/1'); W(d, 'C/1', 'innovacion/2'); W(d, 'D/1', 'innovacion/3');
W(d, 'innovacion/1', 'M/1');
W(d, 'x predicho/1', 'x corregido/1'); W(d, 'M/1', 'x corregido/2');
W(d, 'x corregido/1', 'Ad/1'); W(d, 'u prediccion/1', 'Bd/1');
W(d, 'Ad/1', 'prediccion/1'); W(d, 'Bd/1', 'prediccion/2'); W(d, 'prediccion/1', 'x predicho/1');
W(d, 'x corregido/1', 'xa/1');
nombrar(d, 'x predicho/1', 'x_p'); nombrar(d, 'x corregido/1', 'x_a');
end

function alfa_encoders(sys, q, signo, conVel)
% Subsistema "Encoders a alpha": alpha = signo ((pL + pR)/2 - c0) q, con c0 la
% cuenta media del primer ciclo; con conVel tambien la diferencia de cuentas
% (0 en el primer ciclo, como el firmware al armar).
d = [sys '/Encoders a alpha'];
add_block('built-in/Subsystem', d, 'Position', [180 30 290 120]);
A(d, 'simulink/Sources/In1', 'pL', P(0, 0, 'puerto'));
A(d, 'simulink/Sources/In1', 'pR', P(0, 2, 'puerto'));
A(d, 'simulink/Math Operations/Sum', 'pL + pR', P(1, 1), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'media', P(2, 1), 'Gain', '0.5');
primer_ciclo(d, P(2, 4));
A(d, 'simulink/Discrete/Unit Delay', 'c0 anterior', P(3, 3), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Signal Routing/Switch', 'c0', P(4, 2), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Math Operations/Sum', 'desde el arranque', P(5, 1), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Gain', 'a rad de rueda', P(6, 1), 'Gain', [signo '*' q]);
A(d, 'simulink/Sinks/Out1', 'alpha', P(7, 1, 'puerto'));
W(d, 'pL/1', 'pL + pR/1'); W(d, 'pR/1', 'pL + pR/2'); W(d, 'pL + pR/1', 'media/1');
W(d, 'media/1', 'c0/1'); W(d, 'primer ciclo/1', 'c0/2'); W(d, 'c0 anterior/1', 'c0/3');
W(d, 'c0/1', 'c0 anterior/1');
W(d, 'media/1', 'desde el arranque/1'); W(d, 'c0/1', 'desde el arranque/2');
W(d, 'desde el arranque/1', 'a rad de rueda/1'); W(d, 'a rad de rueda/1', 'alpha/1');
if conVel
    A(d, 'simulink/Sources/Constant', 'cero', P(2, 6), 'Value', '0');
    lados = {'L', 'R'};
    for k = 1:2
        X = lados{k};
        A(d, 'simulink/Discrete/Unit Delay', ['p' X ' anterior'], P(1, 5 + 2*k), 'SampleTime', 'Ts', 'InitialCondition', '0');
        A(d, 'simulink/Math Operations/Sum', ['d' X], P(2, 5 + 2*k), 'Inputs', '+-');
        A(d, 'simulink/Signal Routing/Switch', ['d' X ' (0 al arrancar)'], P(3, 5 + 2*k), 'Criteria', 'u2 ~= 0');
        A(d, 'simulink/Math Operations/Gain', ['w' X], P(6, 5 + 2*k), 'Gain', [q '/Ts']);
        A(d, 'simulink/Sinks/Out1', ['w' X ' out'], P(7, 5 + 2*k, 'puerto'));
        W(d, ['p' X '/1'], ['p' X ' anterior/1']);
        W(d, ['p' X '/1'], ['d' X '/1']); W(d, ['p' X ' anterior/1'], ['d' X '/2']);
        W(d, 'cero/1', ['d' X ' (0 al arrancar)/1']); W(d, 'primer ciclo/1', ['d' X ' (0 al arrancar)/2']);
        W(d, ['d' X '/1'], ['d' X ' (0 al arrancar)/3']);
        W(d, ['d' X ' (0 al arrancar)/1'], ['w' X '/1']); W(d, ['w' X '/1'], ['w' X ' out/1']);
    end
    A(d, 'simulink/Math Operations/Sum', 'dL + dR', P(4, 6), 'Inputs', '++');
    A(d, 'simulink/Math Operations/Gain', 'dalpha', P(6, 6), 'Gain', [signo '*' q '/Ts/2']);
    A(d, 'simulink/Sinks/Out1', 'dalpha out', P(7, 6, 'puerto'));
    W(d, 'dL (0 al arrancar)/1', 'dL + dR/1'); W(d, 'dR (0 al arrancar)/1', 'dL + dR/2');
    W(d, 'dL + dR/1', 'dalpha/1'); W(d, 'dalpha/1', 'dalpha out/1');
    % orden de las salidas: alpha, dalpha, wL, wR
    set_param([d '/dalpha out'], 'Port', '2');
    set_param([d '/wL out'], 'Port', '3');
end
end

function mediciones(sys, offTilt, C)
% y = [alpha; giro en rad/s; -atan2(a_z, a_x) - offTilt], las primeras size(C,1)
d = [sys '/Mediciones y'];
add_block('built-in/Subsystem', d, 'Position', [180 160 290 250]);
A(d, 'simulink/Sources/In1', 'alpha', P(0, 0, 'puerto'));
A(d, 'simulink/Sources/In1', 'gy_dps', P(0, 1, 'puerto'));
A(d, 'simulink/Sources/In1', 'az_g', P(0, 2, 'puerto'));
A(d, 'simulink/Sources/In1', 'ax_g', P(0, 3, 'puerto'));
A(d, 'simulink/Math Operations/Gain', 'a rad por s', P(1, 1), 'Gain', 'pi/180');
A(d, 'simulink/Math Operations/Trigonometric Function', 'atan2(a_z, a_x)', P(1, 2), 'Operator', 'atan2');
A(d, 'simulink/Math Operations/Gain', 'menos', P(2, 2), 'Gain', '-1');
A(d, 'simulink/Math Operations/Bias', 'menos offTilt', P(3, 2), 'Bias', ['-' offTilt]);
A(d, 'simulink/Signal Routing/Mux', 'y completo', P(4, 1), 'Inputs', '3');
A(d, 'simulink/Signal Routing/Selector', 'sensores usados', P(5, 1));
set_param([d '/sensores usados'], 'NumberOfDimensions', '1', 'IndexOptionArray', {'Index vector (dialog)'}, ...
    'IndexParamArray', {['1:size(' C ',1)']}, 'InputPortWidth', '3');
A(d, 'simulink/Sinks/Out1', 'y', P(6, 1, 'puerto'));
W(d, 'gy_dps/1', 'a rad por s/1');
W(d, 'az_g/1', 'atan2(a_z, a_x)/1'); W(d, 'ax_g/1', 'atan2(a_z, a_x)/2');
W(d, 'atan2(a_z, a_x)/1', 'menos/1'); W(d, 'menos/1', 'menos offTilt/1');
W(d, 'alpha/1', 'y completo/1'); W(d, 'a rad por s/1', 'y completo/2'); W(d, 'menos offTilt/1', 'y completo/3');
W(d, 'y completo/1', 'sensores usados/1'); W(d, 'sensores usados/1', 'y/1');
end

function primer_ciclo(sys, pos)
% 1 en el primer ciclo, 0 despues (retardo unitario con condicion inicial 1)
A(sys, 'simulink/Sources/Constant', 'despues: 0', [pos(1)-90 pos(2) pos(1)-40 pos(4)], 'Value', '0');
A(sys, 'simulink/Discrete/Unit Delay', 'primer ciclo', pos, 'SampleTime', 'Ts', 'InitialCondition', '1');
W(sys, 'despues: 0/1', 'primer ciclo/1');
end

%% ---------------- Control del balancin (etapa 2) ----------------
function c = control(lib, col)
% control/control_D9_paso.m con bloques: encoders -> estimacion (Kalman del
% firmware u observador) -> freno y rampa -> ley (directa o cascada) -> PWM
p = [lib '/Control del balancin (firmware)'];
c = es_mfun([p '/TaskControl D9']);
if ~c, return, end
[src, dst] = puertos([p '/TaskControl D9']);
pos = get_param([p '/TaskControl D9'], 'Position');
borrar(p, {'TaskControl D9'});
d = [p '/Ciclo de control (D9)'];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+130 pos(2)+130]);
ent = {'thetaP', 'thetaPDot', 'ax_g', 'az_g', 'gy_dps', 'pL', 'pR'};
filas = [4 5 3 2 1 0 0.5];
for k = 1:7, A(d, 'simulink/Sources/In1', ent{k}, P(0, filas(k)*2, 'puerto')); end
alfa_encoders(d, 'ctrl.q', 'ctrl.signo', 1);
mediciones(d, 'ctrl.offTilt', 'ctrl.obs.C');
estimacion_control(d);
freno_rampa(d);
ley_control(d);
% tension aplicada (la que cree el firmware) y la del ciclo anterior
A(d, 'simulink/Math Operations/Sum', 'pwmL + pwmR', P(8, 7), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'PWM a V', P(9, 7), 'Gain', 'ctrl.signo/2/255*ctrl.V_bat');
A(d, 'simulink/Sources/Constant', 'con compensacion', P(9, 8), 'Value', 'double(ctrl.dz > 0)');
A(d, 'simulink/Signal Routing/Switch', 'ua', P(10, 7), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Discrete/Unit Delay', 'ua anterior', P(10, 9), 'SampleTime', 'Ts', 'InitialCondition', '0');
% apagado (modo 0) y diagnostico
A(d, 'simulink/Sources/Constant', 'encendido', P(11, 9), 'Value', 'double(ctrl.modo ~= 0)');
A(d, 'simulink/Sources/Constant', 'cero', P(11, 10), 'Value', '0');
A(d, 'simulink/Signal Routing/Switch', 'pwmL final', P(12, 4), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Signal Routing/Switch', 'pwmR final', P(12, 5), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Signal Routing/Mux', 'diagnostico', P(11, 7), 'Inputs', '5');
A(d, 'simulink/Signal Routing/Switch', 'dbg final', P(12, 7), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Sinks/Out1', 'pwmL', P(13, 4, 'puerto'));
A(d, 'simulink/Sinks/Out1', 'pwmR', P(13, 5, 'puerto'));
A(d, 'simulink/Sinks/Out1', 'dbg', P(13, 7, 'puerto'));
W(d, 'pL/1', 'Encoders a alpha/1'); W(d, 'pR/1', 'Encoders a alpha/2');
W(d, 'Encoders a alpha/1', 'Mediciones y/1');
W(d, 'gy_dps/1', 'Mediciones y/2'); W(d, 'az_g/1', 'Mediciones y/3'); W(d, 'ax_g/1', 'Mediciones y/4');
W(d, 'thetaP/1', 'Estimacion del estado/1'); W(d, 'thetaPDot/1', 'Estimacion del estado/2');
W(d, 'Encoders a alpha/1', 'Estimacion del estado/3'); W(d, 'Encoders a alpha/2', 'Estimacion del estado/4');
W(d, 'Mediciones y/1', 'Estimacion del estado/5');
W(d, 'ua anterior/1', 'Estimacion del estado/6'); W(d, 'ua/1', 'Estimacion del estado/7');
W(d, 'Estimacion del estado/1', 'Freno y rampa/1', 's');
W(d, 'Estimacion del estado/1', 'Ley de control/1');
W(d, 'Freno y rampa/1', 'Ley de control/2', 'freno'); W(d, 'Freno y rampa/2', 'Ley de control/3', 'fr');
W(d, 'Encoders a alpha/3', 'Ley de control/4', 'wL'); W(d, 'Encoders a alpha/4', 'Ley de control/5', 'wR');
W(d, 'Ley de control/1', 'pwmL + pwmR/1'); W(d, 'Ley de control/2', 'pwmL + pwmR/2');
W(d, 'pwmL + pwmR/1', 'PWM a V/1');
W(d, 'Ley de control/3', 'ua/1', 'vo'); W(d, 'con compensacion/1', 'ua/2'); W(d, 'PWM a V/1', 'ua/3');
W(d, 'ua/1', 'ua anterior/1');
W(d, 'Ley de control/1', 'pwmL final/1'); W(d, 'encendido/1', 'pwmL final/2'); W(d, 'cero/1', 'pwmL final/3');
W(d, 'Ley de control/2', 'pwmR final/1'); W(d, 'encendido/1', 'pwmR final/2'); W(d, 'cero/1', 'pwmR final/3');
W(d, 'ua/1', 'diagnostico/1'); W(d, 'Estimacion del estado/1', 'diagnostico/2');
W(d, 'Ley de control/4', 'diagnostico/3'); W(d, 'Freno y rampa/1', 'diagnostico/4'); W(d, 'Freno y rampa/2', 'diagnostico/5');
W(d, 'diagnostico/1', 'dbg final/1'); W(d, 'encendido/1', 'dbg final/2'); W(d, 'cero/1', 'dbg final/3');
W(d, 'pwmL final/1', 'pwmL/1'); W(d, 'pwmR final/1', 'pwmR/1'); W(d, 'dbg final/1', 'dbg/1');
nombrar(d, 'ua/1', 'ua');
reconectar(p, 'Ciclo de control (D9)', src, dst);
set_param(d, 'BackgroundColor', col.control);
end

function estimacion_control(sys)
% s = [x; x_d; theta; theta_d]: con el Kalman del firmware (est = 0) o con el
% observador (est = 1). Con el Kalman, x = r_w alpha (x_fw = 1, como el
% firmware) o x = r_w (alpha + theta).
d = [sys '/Estimacion del estado'];
add_block('built-in/Subsystem', d, 'Position', [380 30 500 160]);
ent = {'thetaP', 'thetaPDot', 'alpha', 'dalpha', 'y', 'ua anterior', 'ua'};
for k = 1:7, A(d, 'simulink/Sources/In1', ent{k}, P(0, k-1, 'puerto')); end
% Kalman del firmware
A(d, 'simulink/Math Operations/Gain', 'velX = r_w dalpha', P(1, 3), 'Gain', 'ctrl.r_w');
A(d, 'simulink/Math Operations/Gain', 'velX Ts', P(2, 3), 'Gain', 'Ts');
A(d, 'simulink/Discrete/Unit Delay', 'posX anterior', P(2, 1), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Math Operations/Sum', 'posX', P(3, 2), 'Inputs', '++');
A(d, 'simulink/Signal Routing/Mux', 's (x = r_w alpha)', P(4, 1), 'Inputs', '4');
A(d, 'simulink/Math Operations/Sum', 'alpha + theta', P(2, 5), 'Inputs', '++');
A(d, 'simulink/Math Operations/Sum', 'dalpha + theta_d', P(2, 6), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'x = r_w (alpha + theta)', P(3, 5), 'Gain', 'ctrl.r_w');
A(d, 'simulink/Math Operations/Gain', 'x_d', P(3, 6), 'Gain', 'ctrl.r_w');
A(d, 'simulink/Signal Routing/Mux', 's (x = r_w (alpha + theta))', P(4, 5), 'Inputs', '4');
A(d, 'simulink/Sources/Constant', 'x_fw', P(4, 3), 'Value', 'ctrl.x_fw');
A(d, 'simulink/Signal Routing/Switch', 's con el Kalman', P(5, 3), 'Criteria', 'u2 ~= 0');
% observador
nucleo_observador(d, 'ctrl.obs', '[ctrl.r_w*ctrl.th_ini; 0; ctrl.th_ini; 0; 0]', P(2, 8));
A(d, 'simulink/Signal Routing/Selector', 'x, x_d, theta, theta_d', P(4, 8));
set_param([d '/x, x_d, theta, theta_d'], 'NumberOfDimensions', '1', 'IndexOptionArray', {'Index vector (dialog)'}, ...
    'IndexParamArray', {'[1 2 3 4]'}, 'InputPortWidth', '5');
A(d, 'simulink/Sources/Constant', 'est', P(5, 7), 'Value', 'ctrl.est');
A(d, 'simulink/Signal Routing/Switch', 's estimado', P(6, 5), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Sinks/Out1', 's', P(7, 5, 'puerto'));
W(d, 'dalpha/1', 'velX = r_w dalpha/1'); W(d, 'velX = r_w dalpha/1', 'velX Ts/1');
W(d, 'posX anterior/1', 'posX/1'); W(d, 'velX Ts/1', 'posX/2'); W(d, 'posX/1', 'posX anterior/1');
W(d, 'posX/1', 's (x = r_w alpha)/1'); W(d, 'velX = r_w dalpha/1', 's (x = r_w alpha)/2');
W(d, 'thetaP/1', 's (x = r_w alpha)/3'); W(d, 'thetaPDot/1', 's (x = r_w alpha)/4');
W(d, 'alpha/1', 'alpha + theta/1'); W(d, 'thetaP/1', 'alpha + theta/2');
W(d, 'dalpha/1', 'dalpha + theta_d/1'); W(d, 'thetaPDot/1', 'dalpha + theta_d/2');
W(d, 'alpha + theta/1', 'x = r_w (alpha + theta)/1'); W(d, 'dalpha + theta_d/1', 'x_d/1');
W(d, 'x = r_w (alpha + theta)/1', 's (x = r_w (alpha + theta))/1'); W(d, 'x_d/1', 's (x = r_w (alpha + theta))/2');
W(d, 'thetaP/1', 's (x = r_w (alpha + theta))/3'); W(d, 'thetaPDot/1', 's (x = r_w (alpha + theta))/4');
W(d, 's (x = r_w alpha)/1', 's con el Kalman/1'); W(d, 'x_fw/1', 's con el Kalman/2');
W(d, 's (x = r_w (alpha + theta))/1', 's con el Kalman/3');
W(d, 'y/1', 'Nucleo del observador/1'); W(d, 'ua anterior/1', 'Nucleo del observador/2');
W(d, 'ua/1', 'Nucleo del observador/3');
W(d, 'Nucleo del observador/1', 'x, x_d, theta, theta_d/1');
W(d, 'x, x_d, theta, theta_d/1', 's estimado/1'); W(d, 'est/1', 's estimado/2'); W(d, 's con el Kalman/1', 's estimado/3');
W(d, 's estimado/1', 's/1');
end

function freno_rampa(sys)
% freno: se queda frenado desde que |theta estimado| > ang_max
% rampa: fr = min(t/rampa, 1) si rampa > 0; si no, 1 (t cuenta desde el armado)
d = [sys '/Freno y rampa'];
add_block('built-in/Subsystem', d, 'Position', [580 30 690 110]);
A(d, 'simulink/Sources/In1', 's', P(0, 0, 'puerto'));
A(d, 'simulink/Signal Routing/Selector', 'theta', P(1, 0));
set_param([d '/theta'], 'NumberOfDimensions', '1', 'IndexOptionArray', {'Index vector (dialog)'}, ...
    'IndexParamArray', {'3'}, 'InputPortWidth', '4');
A(d, 'simulink/Math Operations/Abs', '|theta|', P(2, 0));
A(d, 'simulink/Logic and Bit Operations/Compare To Constant', '> ang_max', P(3, 0), 'relop', '>', 'const', 'ctrl.ang_max');
A(d, 'simulink/Discrete/Unit Delay', 'frenado antes', P(3, 1), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Logic and Bit Operations/Logical Operator', 'frenado', P(4, 0), 'Operator', 'OR');
A(d, 'simulink/Signal Attributes/Data Type Conversion', 'a double', P(5, 0), 'OutDataTypeStr', 'double');
A(d, 'simulink/Sinks/Out1', 'freno', P(6, 0, 'puerto'));
A(d, 'simulink/Discrete/Unit Delay', 't anterior', P(1, 3), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Math Operations/Bias', 't', P(2, 3), 'Bias', 'Ts');
A(d, 'simulink/Math Operations/Gain', 't sobre rampa', P(3, 3), 'Gain', '1/max(ctrl.rampa, eps)');
A(d, 'simulink/Discontinuities/Saturation', 'hasta 1', P(4, 3), 'UpperLimit', '1', 'LowerLimit', '-inf');
A(d, 'simulink/Sources/Constant', 'con rampa', P(4, 4), 'Value', 'double(ctrl.rampa > 0)');
A(d, 'simulink/Sources/Constant', 'uno', P(4, 5), 'Value', '1');
A(d, 'simulink/Signal Routing/Switch', 'fr', P(5, 3), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Sinks/Out1', 'fr out', P(6, 3, 'puerto'));
W(d, 's/1', 'theta/1'); W(d, 'theta/1', '|theta|/1'); W(d, '|theta|/1', '> ang_max/1');
W(d, '> ang_max/1', 'frenado/1'); W(d, 'frenado antes/1', 'frenado/2'); W(d, 'frenado/1', 'frenado antes/1');
W(d, 'frenado/1', 'a double/1'); W(d, 'a double/1', 'freno/1');
W(d, 't anterior/1', 't/1'); W(d, 't/1', 't anterior/1'); W(d, 't/1', 't sobre rampa/1');
W(d, 't sobre rampa/1', 'hasta 1/1');
W(d, 'hasta 1/1', 'fr/1'); W(d, 'con rampa/1', 'fr/2'); W(d, 'uno/1', 'fr/3'); W(d, 'fr/1', 'fr out/1');
end

function ley_control(sys)
% modo 1 (directo): v = -K s fr; PWM = fix(sat(signo v/V_bat 255))
% modo 2 (cascada): r = -K s fr [rad/s de rueda]; PI de D6 en cada motor
% Salidas: pwmL, pwmR, vo (tension media sin la compensacion), r (diagnostico)
d = [sys '/Ley de control'];
add_block('built-in/Subsystem', d, 'Position', [580 160 700 280]);
ent = {'s', 'freno', 'fr', 'wL', 'wR'};
filas = [0 9 1 4 6];
for k = 1:5, A(d, 'simulink/Sources/In1', ent{k}, P(0, filas(k), 'puerto')); end
A(d, 'simulink/Math Operations/Gain', '-K', P(1, 0), 'Gain', '-ctrl.K', 'Multiplication', 'Matrix(K*u)');
A(d, 'simulink/Math Operations/Product', 'por la rampa', P(2, 0));
% directo
A(d, 'simulink/Discontinuities/Saturation', 'vo directo', P(3, 2), 'UpperLimit', 'ctrl.V_bat', 'LowerLimit', '-ctrl.V_bat');
zona_muerta(d, 'directo', P(3, 0));
A(d, 'simulink/Math Operations/Gain', 'a PWM', P(5, 0), 'Gain', 'ctrl.signo*255/ctrl.V_bat');
A(d, 'simulink/Discontinuities/Saturation', '+-255', P(6, 0), 'UpperLimit', '255', 'LowerLimit', '-255');
A(d, 'simulink/Math Operations/Rounding Function', 'entero', P(7, 0), 'Operator', 'fix');
% cascada
A(d, 'simulink/Math Operations/Gain', 'r (signo de las cuentas)', P(3, 4), 'Gain', 'ctrl.signo');
A(d, 'simulink/Math Operations/Sum', 'eL', P(4, 4), 'Inputs', '+-');
A(d, 'simulink/Math Operations/Sum', 'eR', P(4, 6), 'Inputs', '+-');
pi_cascada(d, 'PI motor L', P(5, 4));
pi_cascada(d, 'PI motor R', P(5, 6));
A(d, 'simulink/Math Operations/Sum', 'voL + voR', P(7, 5), 'Inputs', '++');
A(d, 'simulink/Math Operations/Gain', 'vo cascada', P(8, 5), 'Gain', 'ctrl.signo/2');
% eleccion del modo y freno
A(d, 'simulink/Sources/Constant', 'cascada', P(8, 2), 'Value', 'double(ctrl.modo == 2)');
A(d, 'simulink/Sources/Constant', 'cero', P(8, 9), 'Value', '0');
A(d, 'simulink/Signal Routing/Switch', 'pwmL modo', P(9, 3), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Signal Routing/Switch', 'pwmR modo', P(9, 5), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Signal Routing/Switch', 'vo modo', P(9, 7), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Signal Routing/Switch', 'r modo', P(9, 8), 'Criteria', 'u2 ~= 0');
nom = {'pwmL', 'pwmR', 'vo', 'r'};
fila = [3 5 7 8];
for k = 1:4
    A(d, 'simulink/Signal Routing/Switch', [nom{k} ' con freno'], P(10, fila(k)), 'Criteria', 'u2 ~= 0');
    A(d, 'simulink/Sinks/Out1', [nom{k} ' out'], P(11, fila(k), 'puerto'));
    W(d, 'cero/1', [nom{k} ' con freno/1']); W(d, 'freno/1', [nom{k} ' con freno/2']);
    W(d, [nom{k} ' modo/1'], [nom{k} ' con freno/3']);
    W(d, [nom{k} ' con freno/1'], [nom{k} ' out/1']);
end
W(d, 's/1', '-K/1'); W(d, '-K/1', 'por la rampa/1'); W(d, 'fr/1', 'por la rampa/2');
W(d, 'por la rampa/1', 'vo directo/1'); W(d, 'por la rampa/1', 'Zona muerta directo/1');
W(d, 'Zona muerta directo/1', 'a PWM/1'); W(d, 'a PWM/1', '+-255/1'); W(d, '+-255/1', 'entero/1');
W(d, 'por la rampa/1', 'r (signo de las cuentas)/1');
W(d, 'r (signo de las cuentas)/1', 'eL/1'); W(d, 'wL/1', 'eL/2');
W(d, 'r (signo de las cuentas)/1', 'eR/1'); W(d, 'wR/1', 'eR/2');
W(d, 'eL/1', 'PI motor L/1'); W(d, 'eR/1', 'PI motor R/1');
W(d, 'PI motor L/2', 'voL + voR/1'); W(d, 'PI motor R/2', 'voL + voR/2'); W(d, 'voL + voR/1', 'vo cascada/1');
W(d, 'PI motor L/1', 'pwmL modo/1'); W(d, 'cascada/1', 'pwmL modo/2'); W(d, 'entero/1', 'pwmL modo/3');
W(d, 'PI motor R/1', 'pwmR modo/1'); W(d, 'cascada/1', 'pwmR modo/2'); W(d, 'entero/1', 'pwmR modo/3');
W(d, 'vo cascada/1', 'vo modo/1'); W(d, 'cascada/1', 'vo modo/2'); W(d, 'vo directo/1', 'vo modo/3');
W(d, 'por la rampa/1', 'r modo/1'); W(d, 'cascada/1', 'r modo/2'); W(d, 'cero/1', 'r modo/3');
nombrar(d, 'por la rampa/1', 'v (o r)');
end

function zona_muerta(sys, nombre, pos)
% compensacion de zona muerta del firmware: v + sign(v) dz si |v| > 0,01
d = [sys '/Zona muerta ' nombre];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+90 pos(2)+40]);
A(d, 'simulink/Sources/In1', 'v', P(0, 0, 'puerto'));
A(d, 'simulink/Math Operations/Abs', '|v|', P(1, 1));
A(d, 'simulink/Logic and Bit Operations/Compare To Constant', '> 0,01', P(2, 1), 'relop', '>', 'const', '0.01');
A(d, 'simulink/Math Operations/Sign', 'signo', P(1, 2));
A(d, 'simulink/Math Operations/Gain', 'dz', P(2, 2), 'Gain', 'ctrl.dz');
A(d, 'simulink/Sources/Constant', 'cero', P(2, 3), 'Value', '0');
A(d, 'simulink/Signal Routing/Switch', 'compensacion', P(3, 2), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Math Operations/Sum', 'v compensada', P(4, 0), 'Inputs', '++');
A(d, 'simulink/Sinks/Out1', 'v out', P(5, 0, 'puerto'));
W(d, 'v/1', '|v|/1'); W(d, '|v|/1', '> 0,01/1'); W(d, 'v/1', 'signo/1'); W(d, 'signo/1', 'dz/1');
W(d, 'dz/1', 'compensacion/1'); W(d, '> 0,01/1', 'compensacion/2'); W(d, 'cero/1', 'compensacion/3');
W(d, 'v/1', 'v compensada/1'); W(d, 'compensacion/1', 'v compensada/2'); W(d, 'v compensada/1', 'v out/1');
end

function pi_cascada(sys, nombre, pos)
% PI de D6 / F2 de la cascada (pi_motor de control_D9_paso.m):
%   v = Kp e + I;  vo = sat(v, V_bat);  u = (v + zona muerta) 255/V_bat
%   si no (aw y |u| > pisat y sign(e) = sign(u)): I = I + Ki Ts e
%   PWM = fix(sat(u, pisat))
d = [sys '/' nombre];
add_block('built-in/Subsystem', d, 'Position', [pos(1) pos(2) pos(1)+90 pos(2)+50]);
A(d, 'simulink/Sources/In1', 'e', P(0, 0, 'puerto'));
A(d, 'simulink/Math Operations/Gain', 'Kp', P(1, 0), 'Gain', 'ctrl.Kp');
A(d, 'simulink/Discrete/Unit Delay', 'I', P(1, 2), 'SampleTime', 'Ts', 'InitialCondition', '0');
A(d, 'simulink/Math Operations/Sum', 'v', P(2, 0), 'Inputs', '++');
A(d, 'simulink/Discontinuities/Saturation', 'vo', P(3, 3), 'UpperLimit', 'ctrl.V_bat', 'LowerLimit', '-ctrl.V_bat');
zona_muerta(d, 'PI', P(3, 0));
A(d, 'simulink/Math Operations/Gain', 'u', P(4, 0), 'Gain', '255/ctrl.V_bat');
A(d, 'simulink/Discontinuities/Saturation', '+-pisat', P(5, 0), 'UpperLimit', 'ctrl.pisat', 'LowerLimit', '-ctrl.pisat');
A(d, 'simulink/Math Operations/Rounding Function', 'entero', P(6, 0), 'Operator', 'fix');
A(d, 'simulink/Math Operations/Abs', '|u|', P(5, 1));
A(d, 'simulink/Logic and Bit Operations/Compare To Constant', '> pisat', P(6, 1), 'relop', '>', 'const', 'ctrl.pisat');
A(d, 'simulink/Math Operations/Sign', 'signo e', P(5, 2));
A(d, 'simulink/Math Operations/Sign', 'signo u', P(5, 3));
A(d, 'simulink/Logic and Bit Operations/Relational Operator', 'mismo signo', P(6, 2), 'Operator', '==');
A(d, 'simulink/Sources/Constant', 'aw', P(6, 3), 'Value', 'ctrl.aw');
A(d, 'simulink/Logic and Bit Operations/Logical Operator', 'no integrar', P(7, 2), 'Operator', 'AND', 'Inputs', '3');
A(d, 'simulink/Math Operations/Gain', 'Ki Ts', P(2, 3), 'Gain', 'ctrl.Ki*Ts');
A(d, 'simulink/Sources/Constant', 'cero', P(2, 4), 'Value', '0');
A(d, 'simulink/Signal Routing/Switch', 'anti-windup', P(8, 3), 'Criteria', 'u2 ~= 0');
A(d, 'simulink/Math Operations/Sum', 'I + paso', P(9, 2), 'Inputs', '++');
A(d, 'simulink/Sinks/Out1', 'pwm', P(7, 0, 'puerto'));
A(d, 'simulink/Sinks/Out1', 'vo out', P(7, 4, 'puerto'));
W(d, 'e/1', 'Kp/1'); W(d, 'Kp/1', 'v/1'); W(d, 'I/1', 'v/2');
W(d, 'v/1', 'vo/1'); W(d, 'vo/1', 'vo out/1');
W(d, 'v/1', 'Zona muerta PI/1'); W(d, 'Zona muerta PI/1', 'u/1');
W(d, 'u/1', '+-pisat/1'); W(d, '+-pisat/1', 'entero/1'); W(d, 'entero/1', 'pwm/1');
W(d, 'u/1', '|u|/1'); W(d, '|u|/1', '> pisat/1');
W(d, 'e/1', 'signo e/1'); W(d, 'u/1', 'signo u/1');
W(d, 'signo e/1', 'mismo signo/1'); W(d, 'signo u/1', 'mismo signo/2');
W(d, 'aw/1', 'no integrar/1'); W(d, '> pisat/1', 'no integrar/2'); W(d, 'mismo signo/1', 'no integrar/3');
W(d, 'e/1', 'Ki Ts/1');
W(d, 'cero/1', 'anti-windup/1'); W(d, 'no integrar/1', 'anti-windup/2'); W(d, 'Ki Ts/1', 'anti-windup/3');
W(d, 'I/1', 'I + paso/1'); W(d, 'anti-windup/1', 'I + paso/2'); W(d, 'I + paso/1', 'I/1');
end

%% ---------------- utilidades de la etapa 2 ----------------
function c = es_mfun(blk)
c = getSimulinkBlockHandle(blk) > 0 && strcmp(get_param(blk, 'BlockType'), 'SubSystem') && ...
    strcmp(get_param(blk, 'SFBlockType'), 'MATLAB Function');
end

function [src, dst] = puertos(blk)
% fuentes de cada entrada y destinos de cada salida ('bloque/puerto')
ph = get_param(blk, 'PortHandles');
src = cell(1, numel(ph.Inport));
for k = 1:numel(ph.Inport)
    ln = get_param(ph.Inport(k), 'Line');
    sp = get_param(ln, 'SrcPortHandle');
    src{k} = [get_param(get_param(sp, 'Parent'), 'Name') '/' num2str(get_param(sp, 'PortNumber'))];
end
dst = cell(1, numel(ph.Outport));
for k = 1:numel(ph.Outport), dst{k} = destinos(blk, k); end
end

function reconectar(sys, nuevo, src, dst)
for k = 1:numel(src), W(sys, src{k}, [nuevo '/' num2str(k)]); end
for k = 1:numel(dst)
    for j = 1:numel(dst{k}), W(sys, [nuevo '/' num2str(k)], dst{k}{j}); end
end
end

%% ---------------- colores ----------------
function c = colores(lib, col)
% Pasa los colores con nombre de Simulink a la paleta de colores_balancin.m
mapa = {'lightBlue', col.actuador; 'orange', col.mecanica; 'green', col.sensor;
        'magenta', col.control; 'gray', col.entrada};
c = false;
bl = find_system(lib, 'LookUnderMasks', 'all', 'Type', 'block');
for k = 1:numel(bl)
    bg = get_param(bl{k}, 'BackgroundColor');
    j = find(strcmp(mapa(:, 1), bg), 1);
    if ~isempty(j)
        set_param(bl{k}, 'BackgroundColor', mapa{j, 2});
        c = true;
    end
end
end

%% ---------------- utilidades ----------------
function A(sys, fuente, nombre, pos, varargin)
add_block(fuente, [sys '/' nombre], 'Position', pos, varargin{:});
end

function h = W(sys, a, b, nombre)
h = add_line(sys, a, b, 'autorouting', 'smart');
if nargin > 3 && ~isempty(nombre), set_param(h, 'Name', nombre); end
end

function nombrar(sys, puerto, nombre)
ph = get_param([sys '/' fileparts_bloque(puerto)], 'PortHandles');
n = str2double(puerto(find(puerto == '/', 1, 'last')+1:end));
ln = get_param(ph.Outport(n), 'Line');
if ln > 0, set_param(ln, 'Name', nombre); end
end

function b = fileparts_bloque(puerto)
b = puerto(1:find(puerto == '/', 1, 'last')-1);
end

function pos = P(c, r, tipo)
% grilla: columnas de 130 px, filas de 55 px
x = 30 + 130*c; y = 30 + 55*r;
if nargin > 2 && strcmp(tipo, 'puerto')
    pos = [x y+8 x+30 y+22];
else
    pos = [x y x+70 y+34];
end
end

function d = destinos(blk, n)
% destinos ('bloque/puerto') de la salida n de blk
if nargin < 2, n = 1; end
ph = get_param(blk, 'PortHandles');
ln = get_param(ph.Outport(n), 'Line');
d = {};
if ln < 0, return, end
dp = get_param(ln, 'DstPortHandle');
for k = 1:numel(dp)
    if dp(k) < 0, continue, end
    d{end+1} = [get_param(get_param(dp(k), 'Parent'), 'Name') '/' num2str(get_param(dp(k), 'PortNumber'))]; %#ok<AGROW>
end
end

function borrar(sys, nombres)
% Borra los bloques y sus conexiones. En las entradas corta solo la rama que
% llega al bloque (delete_line con los dos puertos), para no llevarse las
% otras ramas de la misma senal. Las salidas se borran enteras.
for k = 1:numel(nombres)
    b = [sys '/' nombres{k}];
    ph = get_param(b, 'PortHandles');
    for h = ph.Inport
        ln = get_param(h, 'Line');
        if ln > 0, delete_line(sys, get_param(ln, 'SrcPortHandle'), h); end
    end
    for h = ph.Outport
        ln = get_param(h, 'Line');
        if ln > 0, delete_line(ln); end
    end
end
for k = 1:numel(nombres), delete_block([sys '/' nombres{k}]); end
end

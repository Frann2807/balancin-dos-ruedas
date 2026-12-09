%% construir_banco_motor.m - Biblioteca y bancos del accionamiento (plan v3, D0)
% Genera en simulacion/modelos/:
%   lib_balancin.slx     biblioteca de subsistemas con mascara:
%                          Driver DRV8833, Motor CC, Caja reductora, Encoder
%   banco_motor_N0.slx   motor sin caja (M9)
%   banco_motor_N20.slx  motor + caja 1:20 (rueda en el aire)
%   banco_motor_N40.slx  motor + caja 1:20 + etapa 1:2 (rueda en el aire)
% Los bancos usan ENLACES a la biblioteca: si se cambia un bloque de la
% biblioteca, cambia en todos los modelos (y despues en balancin.slx).
% Un solo motor, ruedas en el aire. Entrada: PWM medido del registro en RAM
% (ent_pwm = [t pwm]). Parametros: structs drv, mot, caja20, etapa, rueda,
% enc de variables.m. La mascara de cada bloque tiene un parametro por
% constante (L_a = mot.L_a, N = caja20.N, ...): adentro los bloques dicen
% 1/L_a, 1/N.
% Colores por tipo: colores_balancin.m.
%
% Caja RIGIDA (decision del 30/11, ver anexo):
%   theta_out = theta_in/N ; omega_out = omega_in/N
%   tau_in = tau_out/N + tau_f(omega_in)      (tau_out: carga en la salida)
% Las inercias de lo que esta aguas abajo se reflejan al motor (J/N^2) por
% la mascara "J_extra" del Motor CC. El juego (backlash) NO se simula en el
% banco: con la rueda en el aire no cambia nada medible (0 a 30 deg cambian
% el RMSE de la secuencia en < 0,03 puntos; validacion/sensibilidad_juego.m).
% Se agrega en el balancin (D7), como histeresis en el angulo, si alli se nota.
% Friccion (motor y cajas, referida a su eje de entrada):
%   tau_f(w) = [tau_c + (tau_s - tau_c) exp(-(w/w_st)^2)] tanh(w/w_s) + b w
%
% Carga (D5, anexo): la inercia de la carga en la rueda
% (carga.J: 0 en el aire, M r_w^2/2 con el carrito) se suma a rueda.J en
% J_extra, y el par externo en la rueda entra por la constante "Carga en la
% rueda" = carga.tau (puerto que en el balancin, D7, recibe el par del cuerpo).
%
% Abrir los bancos: la carpeta simulacion/modelos tiene que estar en el path
% (addpath o cd), para que Simulink encuentre la biblioteca.
% Correr desde la raiz del repo:  addpath('simulacion/scripts'); construir_banco_motor

aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..');
dirMod = fullfile(raiz, 'modelos');
addpath(dirMod);
for m = {'banco_motor_N0', 'banco_motor_N20', 'banco_motor_N40', 'lib_balancin'} %#ok<*FXUP>
    if bdIsLoaded(m{1}), close_system(m{1}, 0); end
end
% La biblioteca se acomodo a mano (Francisco, 30/11): desde entonces es la
% fuente de los bloques y NO se regenera, salvo pedido explicito con
%   rehacer_lib = true; construir_banco_motor
% (eso la arma de nuevo desde las funciones lib_* de abajo y pierde el acomodo).
if ~isfile(fullfile(dirMod, 'lib_balancin.slx')) || (exist('rehacer_lib', 'var') && rehacer_lib)
    construir_lib(dirMod);
elseif exist('rehacer_caja', 'var') && rehacer_caja
    actualizar_caja(dirMod);   % solo el bloque Caja reductora (conserva el resto)
end
% 2/12: expresiones -> bloques, caja con Coulomb sola, colores (no cambia lo ya desagregado)
if exist('desagregar_lib', 'file'), desagregar_lib(dirMod); end
for cfg = [0 20 40]
    armar(cfg, dirMod);
end
fprintf('Biblioteca y bancos generados en %s\n', dirMod);

%% ================= biblioteca =================
function construir_lib(dirMod)
lib = 'lib_balancin';
archivo = fullfile(dirMod, [lib '.slx']);
if isfile(archivo), delete(archivo); end
new_system(lib, 'Library'); load_system(lib);
col = colores_balancin();
lib_driver(lib, col);
lib_motor(lib, col);
lib_caja(lib, col);
lib_encoder(lib, col);
% ubicar los bloques en fila
nb = {'Driver DRV8833', 'Motor CC', 'Caja reductora', 'Encoder'};
for k = 1:numel(nb)
    set_param([lib '/' nb{k}], 'Position', [40 + 170*(k-1), 40, 160 + 170*(k-1), 140]);
end
save_system(lib, fullfile(dirMod, [lib '.slx']));
close_system(lib, 0);
end

function actualizar_caja(dirMod)
% reemplaza la Caja reductora de la biblioteca (y borra el Eje con inercia,
% que la caja rigida ya no usa) sin tocar el acomodo de los demas bloques
lib = 'lib_balancin';
load_system(fullfile(dirMod, [lib '.slx']));
set_param(lib, 'Lock', 'off');
pos = get_param([lib '/Caja reductora'], 'Position');
delete_block([lib '/Caja reductora']);
if getSimulinkBlockHandle([lib '/Eje con inercia']) > 0, delete_block([lib '/Eje con inercia']); end
lib_caja(lib, colores_balancin());
set_param([lib '/Caja reductora'], 'Position', pos);
save_system(lib); close_system(lib, 0);
end

function mascara(blk, titulo, desc, params)
% params: {nombre, prompt, valor por defecto; ...}
mk = Simulink.Mask.create(blk);
for k = 1:size(params, 1)
    mk.addParameter('Type', 'edit', 'Name', params{k,1}, 'Prompt', params{k,2}, ...
        'Value', params{k,3}, 'Evaluate', 'on', 'Tunable', 'on');
end
mk.Description = desc;
mk.Type = titulo;
mk.Display = sprintf('disp(''%s'')', titulo);
end

function L = param_friccion(st, propios, sufijo)
% lista {nombre, texto, valor por defecto} de la mascara: los parametros
% propios del bloque y los de la friccion, tomados del struct st
fr = {'tau_c', 'Friccion de Coulomb [N m]'; 'tau_s', 'Friccion estatica (Stribeck) [N m]';
      'w_st', 'Velocidad de Stribeck [rad/s]'; 'b', 'Friccion viscosa [N m s/rad]';
      'w_s', 'Suavizado del signo [rad/s]'};
fr(:,2) = strrep(fr(:,2), ' [', [sufijo ' [']);
L = [propios; fr];
L(:,3) = strcat(st, '.', L(:,1));
end

function lib_driver(lib, col)
% DRV8833 en decaimiento lento: tension media = PWM/255 * V_bat.
% (En decaimiento lento, PWM = 0 es freno: motor en corto por el puente.)
s = [lib '/Driver DRV8833'];
add_block('built-in/Subsystem', s);
B(s, 'simulink/Sources/In1', 'PWM');
B(s, 'simulink/Discontinuities/Saturation', 'PWM 8 bits', ...
    'UpperLimit', 'pwm_max', 'LowerLimit', '-pwm_max');
B(s, 'simulink/Math Operations/Gain', 'V_bat sobre 255', 'Gain', 'V_bat/pwm_max');
B(s, 'simulink/Sinks/Out1', 'V');
L(s, 'PWM/1', 'PWM 8 bits/1', ''); L(s, 'PWM 8 bits/1', 'V_bat sobre 255/1', 'PWM');
L(s, 'V_bat sobre 255/1', 'V/1', 'V');
ordenar(s);
mascara(s, 'Driver DRV8833', ...
    'Puente H en decaimiento lento: V = sat(PWM)/pwm_max * V_bat. Actuador.', ...
    {'V_bat', 'Tension de bateria [V]', 'drv.V_bat';
     'pwm_max', 'PWM maximo (8 bits)', 'drv.pwm_max'});
set_param(s, 'BackgroundColor', col.actuador);
end

function lib_motor(lib, col)
% L di/dt = V - (R_a + R_ext) i - k_e w
% (J + J_extra) dw/dt = k_t i - tau_f(w) - tau_carga
s = [lib '/Motor CC'];
add_block('built-in/Subsystem', s);
B(s, 'simulink/Sources/In1', 'V');
B(s, 'simulink/Sources/In1', 'tau_carga');
B(s, 'simulink/Math Operations/Sum', 'Malla', 'Inputs', '+--');
B(s, 'simulink/Math Operations/Gain', '1 sobre L_a', 'Gain', '1/L_a');
B(s, 'simulink/Continuous/Integrator', 'Integrador i', 'InitialCondition', '0');
B(s, 'simulink/Math Operations/Gain', 'R_a + R_ext', 'Gain', 'R_a + R_ext');
B(s, 'simulink/Math Operations/Gain', 'k_e', 'Gain', 'k_e');
B(s, 'simulink/Math Operations/Gain', 'k_t', 'Gain', 'k_t');
B(s, 'simulink/Math Operations/Sum', 'Torque neto', 'Inputs', '+--');
B(s, 'simulink/Math Operations/Gain', '1 sobre J', 'Gain', '1/(J + J_extra)');
B(s, 'simulink/Continuous/Integrator', 'Integrador w', 'InitialCondition', '0');
B(s, 'simulink/Continuous/Integrator', 'Integrador theta', 'InitialCondition', '0');
friccion(s);
B(s, 'simulink/Sinks/Out1', 'theta_m');
B(s, 'simulink/Sinks/Out1', 'omega_m');
B(s, 'simulink/Sinks/Out1', 'i');
L(s, 'V/1', 'Malla/1', 'V'); L(s, 'Malla/1', '1 sobre L_a/1', 'L di/dt');
L(s, '1 sobre L_a/1', 'Integrador i/1', 'di/dt');
L(s, 'Integrador i/1', 'R_a + R_ext/1', 'i'); L(s, 'R_a + R_ext/1', 'Malla/2', 'R i');
L(s, 'k_e/1', 'Malla/3', 'e_b');
L(s, 'Integrador i/1', 'k_t/1', ''); L(s, 'k_t/1', 'Torque neto/1', 'tau_em');
L(s, 'Integrador w/1', 'Friccion/1', '');
L(s, 'Friccion/1', 'Torque neto/2', 'tau_f');
L(s, 'tau_carga/1', 'Torque neto/3', 'tau_carga');
L(s, 'Torque neto/1', '1 sobre J/1', ''); L(s, '1 sobre J/1', 'Integrador w/1', 'dw/dt');
L(s, 'Integrador w/1', 'k_e/1', 'omega_m');
L(s, 'Integrador w/1', 'Integrador theta/1', '');
L(s, 'Integrador theta/1', 'theta_m/1', 'theta_m');
L(s, 'Integrador w/1', 'omega_m/1', '');
L(s, 'Integrador i/1', 'i/1', '');
ordenar(s);
mascara(s, 'Motor CC', ...
    ['Motor de CC con circuito de armadura y friccion en el eje (Coulomb + ' ...
     'Stribeck + viscoso). J_extra: inercia que agrega la transmision, ' ...
     'referida al eje del motor. Actuador.'], ...
    [param_friccion('mot', {'R_a', 'Resistencia de armadura [ohm]'; 'L_a', 'Inductancia de armadura [H]';
                            'k_e', 'Constante de fem [V s/rad]'; 'k_t', 'Constante de torque [N m/A]';
                            'J', 'Inercia del rotor [kg m2]'}, '');
     {'R_ext', 'Resistencia en serie: driver + bateria [ohm]', 'drv.R';
     'J_extra', 'Inercia adicional en el eje del motor [kg m2]', '0'}]);
set_param(s, 'BackgroundColor', col.actuador);
end

function friccion(s)
% Subsistema de friccion dentro de s: tau_f(w), con los parametros de la
% mascara del bloque que la contiene (tau_c, tau_s, w_st, b, w_s)
f = [s '/Friccion'];
add_block('built-in/Subsystem', f);
B(f, 'simulink/Sources/In1', 'omega');
B(f, 'simulink/Math Operations/Gain', '1 sobre w_st', 'Gain', '1/w_st');
B(f, 'simulink/Math Operations/Math Function', 'cuadrado', 'Operator', 'square');
B(f, 'simulink/Math Operations/Gain', 'menos', 'Gain', '-1');
B(f, 'simulink/Math Operations/Math Function', 'exp', 'Operator', 'exp');
B(f, 'simulink/Math Operations/Gain', 'tau_s - tau_c', 'Gain', 'tau_s - tau_c');
B(f, 'simulink/Sources/Constant', 'tau_c', 'Value', 'tau_c');
B(f, 'simulink/Math Operations/Sum', 'nivel', 'Inputs', '++');
B(f, 'simulink/Math Operations/Gain', '1 sobre w_s', 'Gain', '1/w_s');
B(f, 'simulink/Math Operations/Trigonometric Function', 'tanh', 'Operator', 'tanh');
B(f, 'simulink/Math Operations/Product', 'signo suave');
B(f, 'simulink/Math Operations/Gain', 'Viscoso b', 'Gain', 'b');
B(f, 'simulink/Math Operations/Sum', 'tau_f', 'Inputs', '++');
B(f, 'simulink/Sinks/Out1', 'tau_f out');
L(f, 'omega/1', '1 sobre w_st/1', ''); L(f, '1 sobre w_st/1', 'cuadrado/1', '');
L(f, 'cuadrado/1', 'menos/1', ''); L(f, 'menos/1', 'exp/1', '');
L(f, 'exp/1', 'tau_s - tau_c/1', 'Stribeck'); L(f, 'tau_s - tau_c/1', 'nivel/1', '');
L(f, 'tau_c/1', 'nivel/2', ''); L(f, 'nivel/1', 'signo suave/1', 'nivel');
L(f, 'omega/1', '1 sobre w_s/1', ''); L(f, '1 sobre w_s/1', 'tanh/1', '');
L(f, 'tanh/1', 'signo suave/2', 'sign(w)');
L(f, 'signo suave/1', 'tau_f/1', 'Coulomb + Stribeck');
L(f, 'omega/1', 'Viscoso b/1', ''); L(f, 'Viscoso b/1', 'tau_f/2', 'viscoso');
L(f, 'tau_f/1', 'tau_f out/1', 'tau_f');
ordenar(f);
end

function lib_caja(lib, col)
% Caja de relacion N, RIGIDA, con friccion referida a la entrada:
%   theta_out = theta_in/N ; omega_out = omega_in/N
%   tau_in = tau_out/N + tau_f(omega_in)
% Entradas: theta_in, omega_in (eje de entrada), tau_out (carga en la salida)
% Salidas:  theta_out, omega_out, tau_in (lo que la caja le pide al eje de entrada)
s = [lib '/Caja reductora'];
add_block('built-in/Subsystem', s);
B(s, 'simulink/Sources/In1', 'theta_in');
B(s, 'simulink/Sources/In1', 'omega_in');
B(s, 'simulink/Sources/In1', 'tau_out');
B(s, 'simulink/Math Operations/Gain', '1 sobre N (ang)', 'Gain', '1/N');
B(s, 'simulink/Math Operations/Gain', '1 sobre N (vel)', 'Gain', '1/N');
B(s, 'simulink/Math Operations/Gain', '1 sobre N (torque)', 'Gain', '1/N');
friccion(s);
B(s, 'simulink/Math Operations/Sum', 'tau entrada', 'Inputs', '++');
B(s, 'simulink/Sinks/Out1', 'theta_out');
B(s, 'simulink/Sinks/Out1', 'omega_out');
B(s, 'simulink/Sinks/Out1', 'tau_in');
L(s, 'theta_in/1', '1 sobre N (ang)/1', ''); L(s, '1 sobre N (ang)/1', 'theta_out/1', 'theta_out');
L(s, 'omega_in/1', '1 sobre N (vel)/1', ''); L(s, '1 sobre N (vel)/1', 'omega_out/1', 'omega_out');
L(s, 'tau_out/1', '1 sobre N (torque)/1', ''); L(s, '1 sobre N (torque)/1', 'tau entrada/1', 'tau_out/N');
L(s, 'omega_in/1', 'Friccion/1', '');
L(s, 'Friccion/1', 'tau entrada/2', 'tau_f');
L(s, 'tau entrada/1', 'tau_in/1', 'tau_in');
ordenar(s);
mascara(s, 'Caja reductora', ...
    ['Engrane rigido de relacion N (sin juego ni elasticidad) con friccion ' ...
     'referida a la entrada. Las inercias de la salida se reflejan al eje ' ...
     'de entrada como J/N^2 (mascara J_extra del Motor CC). Mecanica.'], ...
    param_friccion('caja20', {'N', 'Relacion de reduccion'}, ', a la entrada'));
set_param(s, 'BackgroundColor', col.mecanica);
end

function lib_encoder(lib, col)
% cuentas = floor(theta_m / q), muestreadas cada Ts; velocidad como el
% firmware: diferencia de cuentas / Ts
s = [lib '/Encoder'];
add_block('built-in/Subsystem', s);
B(s, 'simulink/Sources/In1', 'theta_m');
B(s, 'simulink/Math Operations/Gain', 'cuentas por rad', 'Gain', 'cuentas_rev/(2*pi)');
B(s, 'simulink/Math Operations/Rounding Function', 'floor', 'Operator', 'floor');
B(s, 'simulink/Discrete/Zero-Order Hold', 'Muestreo Ts', 'SampleTime', 'Ts');
B(s, 'simulink/Discrete/Unit Delay', 'Muestra anterior', 'SampleTime', 'Ts');
B(s, 'simulink/Math Operations/Sum', 'Diferencia', 'Inputs', '+-');
B(s, 'simulink/Math Operations/Gain', 'a rad por s', 'Gain', '2*pi/cuentas_rev/Ts');
B(s, 'simulink/Sinks/Out1', 'cuentas');
B(s, 'simulink/Sinks/Out1', 'omega_enc');
L(s, 'theta_m/1', 'cuentas por rad/1', ''); L(s, 'cuentas por rad/1', 'floor/1', '');
L(s, 'floor/1', 'Muestreo Ts/1', ''); L(s, 'Muestreo Ts/1', 'cuentas/1', 'cuentas');
L(s, 'Muestreo Ts/1', 'Muestra anterior/1', ''); L(s, 'Muestreo Ts/1', 'Diferencia/1', '');
L(s, 'Muestra anterior/1', 'Diferencia/2', ''); L(s, 'Diferencia/1', 'a rad por s/1', '');
L(s, 'a rad por s/1', 'omega_enc/1', 'omega_enc');
ordenar(s);
mascara(s, 'Encoder', ...
    'Encoder incremental en el eje del motor: cuantizacion y muestreo. Sensor. (D4 lo completa.)', ...
    {'cuentas_rev', 'Cuentas por vuelta del motor', 'enc.cuentas_rev';
     'Ts', 'Periodo de muestreo [s]', 'Ts_banco'});
set_param(s, 'BackgroundColor', col.sensor);
end

%% ================= bancos =================
function armar(cfg, dirMod)
mdl = sprintf('banco_motor_N%d', cfg);
archivo = fullfile(dirMod, [mdl '.slx']);
if isfile(archivo), delete(archivo); end   % se regenera desde cero
new_system(mdl); load_system(mdl);
set_param(mdl, 'Solver', 'ode23t', 'StopTime', 't_fin', 'MaxStep', '2e-4', ...
    'RelTol', '1e-6', 'AbsTol', '1e-9', 'ReturnWorkspaceOutputs', 'on', ...
    'AlgebraicLoopMsg', 'error');
col = colores_balancin();
lb = 'lib_balancin';
B(mdl, 'simulink/Sources/From Workspace', 'PWM medido', 'VariableName', 'ent_pwm', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
set_param([mdl '/PWM medido'], 'BackgroundColor', col.entrada);
add_block([lb '/Driver DRV8833'], [mdl '/Driver DRV8833']);
add_block([lb '/Motor CC'], [mdl '/Motor CC']);
add_block([lb '/Encoder'], [mdl '/Encoder'], 'Ts', 'Ts_banco');
L(mdl, 'PWM medido/1', 'Driver DRV8833/1', 'PWM');
L(mdl, 'Driver DRV8833/1', 'Motor CC/1', 'V');
L(mdl, 'Motor CC/1', 'Encoder/1', 'theta_m');
switch cfg
    case 0       % motor solo: sin carga
        B(mdl, 'simulink/Sources/Constant', 'Sin carga', 'Value', '0');
        L(mdl, 'Sin carga/1', 'Motor CC/2', 'tau_carga');
    case 20      % motor -> caja 1:20 -> rueda (en el aire)
        set_param([mdl '/Motor CC'], 'J_extra', 'caja20.J_in + (rueda.J + carga.J)/caja20.N^2');
        add_block([lb '/Caja reductora'], [mdl '/Caja 1:20']);   % valores por defecto: caja20.*
        conectar_caja(mdl, 'Motor CC', 'Caja 1:20');
        B(mdl, 'simulink/Sources/Constant', 'Carga en la rueda', 'Value', 'carga.tau');
        L(mdl, 'Carga en la rueda/1', 'Caja 1:20/3', 'tau_carga rueda');
        L(mdl, 'Caja 1:20/3', 'Motor CC/2', 'tau_carga');
        salida = 'Caja 1:20';
    case 40      % motor -> caja 1:20 -> etapa 1:2 -> rueda (en el aire)
        set_param([mdl '/Motor CC'], 'J_extra', ...
            'caja20.J_in + etapa.J_in/caja20.N^2 + (rueda.J + carga.J)/(caja20.N*etapa.N)^2');
        add_block([lb '/Caja reductora'], [mdl '/Caja 1:20']);   % valores por defecto: caja20.*
        add_block([lb '/Caja reductora'], [mdl '/Etapa 1:2']);
        de_struct([mdl '/Etapa 1:2'], 'etapa');   % cada parametro: etapa.*
        conectar_caja(mdl, 'Motor CC', 'Caja 1:20');
        L(mdl, 'Caja 1:20/1', 'Etapa 1:2/1', 'theta_intermedio');
        L(mdl, 'Caja 1:20/2', 'Etapa 1:2/2', 'omega_intermedio');
        B(mdl, 'simulink/Sources/Constant', 'Carga en la rueda', 'Value', 'carga.tau');
        L(mdl, 'Carga en la rueda/1', 'Etapa 1:2/3', 'tau_carga rueda');
        L(mdl, 'Etapa 1:2/3', 'Caja 1:20/3', 'tau_carga intermedio');
        L(mdl, 'Caja 1:20/3', 'Motor CC/2', 'tau_carga');
        salida = 'Etapa 1:2';
end
registrar(mdl, 'Motor CC/1', 'sim_theta_m');
registrar(mdl, 'Motor CC/2', 'sim_w_m');
registrar(mdl, 'Motor CC/3', 'sim_i');
registrar(mdl, 'Driver DRV8833/1', 'sim_V');
registrar(mdl, 'Encoder/1', 'sim_cuentas');
registrar(mdl, 'Encoder/2', 'sim_w_enc');
if cfg > 0
    registrar(mdl, [salida '/2'], 'sim_w_rueda');
end
ordenar(mdl);
save_system(mdl, fullfile(dirMod, [mdl '.slx']));
close_system(mdl, 0);
end

function conectar_caja(mdl, motor, caja)
% el motor entrega (theta, omega) a la caja
L(mdl, [motor '/1'], [caja '/1'], 'theta_m');
L(mdl, [motor '/2'], [caja '/2'], 'omega_m');
end

%% ================= utilidades =================
function de_struct(blk, st)
% apunta cada parametro de la mascara de blk al campo homonimo del struct st
% (p. ej. N = etapa.N, juego = etapa.juego, ...)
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

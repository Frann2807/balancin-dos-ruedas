%% construir_banco_pi.m - Banco del lazo PI de velocidad (D6)
% Agrega a lib_balancin.slx el bloque "PI de velocidad" (sin regenerar la
% biblioteca: conserva el acomodo a mano) y arma en simulacion/modelos/:
%   banco_pi_N20.slx   PI -> driver -> motor -> caja 1:20 -> rueda (+ carga) ; encoder
%   banco_pi_N40.slx   igual, con la etapa 1:2
% Todos los bloques de la planta son ENLACES a la biblioteca (los mismos de
% los bancos de validacion D1-D4). Parametros en el workspace / SimulationInput:
%   drv, mot, caja20, etapa, rueda, enc, carga (variables.m)
%   pi_vel (Kp, Ki, Ts, V_bat, pwm_max)  ganancias de variables.m (D6)
%   ent_ref = [t r]   referencia de velocidad de rueda [rad/s], escalera
%   t_fin
% El PI es el mismo codigo que se propone para el firmware (MATLAB Function):
%   e = r - w_hat ; v = Kp e + I ; pwm = v/V_bat*255 ; saturacion +-255 ;
%   integracion condicional (anti-windup): no integra si esta saturado y el
%   error empuja hacia la saturacion ; I += Ki Ts e ; pwm entero (trunca a 0)
% w_hat = (diferencia de cuentas)/Ts/N  (bloque Encoder, D4).
% Correr desde la raiz:  addpath('simulacion/scripts'); construir_banco_pi
aqui = fileparts(mfilename('fullpath'));
dirMod = fullfile(aqui, '..', 'modelos');
addpath(dirMod);
for m = {'banco_pi_N20', 'banco_pi_N40', 'lib_balancin'}
    if bdIsLoaded(m{1}), close_system(m{1}, 0); end
end
agregar_pi_lib(dirMod);
desagregar_lib(dirMod);   % 2/12: si el PI se acaba de crear, pasa a bloques
for cfg = [20 40]
    armar_pi(cfg, dirMod);
end
fprintf('Bloque PI de velocidad en la biblioteca y bancos banco_pi_N20/N40 en %s\n', dirMod);

function agregar_pi_lib(dirMod)
lib = 'lib_balancin';
load_system(fullfile(dirMod, [lib '.slx']));
set_param(lib, 'Lock', 'off');
s = [lib '/PI de velocidad'];
% 2/12: si el bloque ya existe se conserva (desagregado y acomodado a mano);
% solo se crea si falta, y desagregar_lib lo pasa a bloques.
if getSimulinkBlockHandle(s) > 0
    close_system(lib, 0);
    return
end
add_block('built-in/Subsystem', s);
B(s, 'simulink/Sources/In1', 'r');
B(s, 'simulink/Sources/In1', 'w_hat');
B(s, 'simulink/Discrete/Zero-Order Hold', 'Muestreo r', 'SampleTime', 'Ts');
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/PI firmware']);
B(s, 'simulink/Sinks/Out1', 'PWM');
B(s, 'simulink/Sinks/Out1', 'I');
codigo = {
'function [pwm, Iout] = pi_firmware(r, w, Kp, Ki, Ts, V_bat, pwm_max)'
'% PI de velocidad tal como se propone para balancin.ino (un motor)'
'persistent I'
'if isempty(I), I = 0; end'
'e = r - w;                      % [rad/s de rueda]'
'v = Kp*e + I;                   % [V]'
'pwm_c = v/V_bat*pwm_max;        % tension pedida -> PWM (vBat del firmware)'
'saturado = abs(pwm_c) > pwm_max;'
'% anti-windup por integracion condicional: si el PWM esta saturado y el'
'% error lo empuja mas hacia la saturacion, la integral no crece'
'if ~(saturado && sign(e) == sign(pwm_c))'
'    I = I + Ki*Ts*e;'
'end'
'pwm_c = min(max(pwm_c, -pwm_max), pwm_max);'
'pwm = fix(pwm_c);               % setMotor usa (int): trunca hacia cero'
'Iout = I;'
'end'};
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', [s '/PI firmware']);
ch.Script = strjoin(codigo, newline);
for p = {'Kp', 'Ki', 'Ts', 'V_bat', 'pwm_max'}
    d = ch.find('-isa', 'Stateflow.Data', 'Name', p{1});
    d.Scope = 'Parameter';
end
ch.SampleTime = 'Ts';
L(s, 'r/1', 'Muestreo r/1', 'r'); L(s, 'Muestreo r/1', 'PI firmware/1', 'r_k');
L(s, 'w_hat/1', 'PI firmware/2', 'w_hat');
L(s, 'PI firmware/1', 'PWM/1', 'PWM'); L(s, 'PI firmware/2', 'I/1', 'I');
try, Simulink.BlockDiagram.arrangeSystem(s); catch, end
mk = Simulink.Mask.create(s);
prm = {'Kp', 'Ganancia proporcional [V/(rad/s)]', 'pi_vel.Kp';
       'Ki', 'Ganancia integral [V/rad]', 'pi_vel.Ki';
       'Ts', 'Periodo del lazo [s]', 'pi_vel.Ts';
       'V_bat', 'Tension de bateria que usa el firmware (vBat) [V]', 'pi_vel.V_bat';
       'pwm_max', 'PWM maximo', 'drv.pwm_max'};
for k = 1:size(prm, 1)
    mk.addParameter('Type', 'edit', 'Name', prm{k,1}, 'Prompt', prm{k,2}, ...
        'Value', prm{k,3}, 'Evaluate', 'on', 'Tunable', 'on');
end
mk.Type = 'PI de velocidad';
mk.Description = ['PI discreto de velocidad de rueda, un motor (D6). Mismo codigo que el ' ...
    'firmware: integral por Euler, saturacion de PWM, anti-windup por integracion ' ...
    'condicional y PWM entero. Control.'];
mk.Display = 'disp(''PI de velocidad'')';
col = colores_balancin();
set_param(s, 'BackgroundColor', col.control);
% ubicarlo despues de los bloques existentes
pos = cellfun(@(b) get_param(b, 'Position'), find_system(lib, 'SearchDepth', 1, 'Type', 'Block'), 'UniformOutput', false);
pos = vertcat(pos{:});
x0 = max(pos(:, 3)) + 50;
set_param(s, 'Position', [x0, 40, x0 + 120, 140]);
save_system(lib); close_system(lib, 0);
end

function armar_pi(cfg, dirMod)
mdl = sprintf('banco_pi_N%d', cfg);
archivo = fullfile(dirMod, [mdl '.slx']);
if isfile(archivo), delete(archivo); end
new_system(mdl); load_system(mdl);
set_param(mdl, 'Solver', 'ode23t', 'StopTime', 't_fin', 'MaxStep', '2e-4', ...
    'RelTol', '1e-6', 'AbsTol', '1e-9', 'ReturnWorkspaceOutputs', 'on', ...
    'AlgebraicLoopMsg', 'error');
col = colores_balancin();
lb = 'lib_balancin';
B(mdl, 'simulink/Sources/From Workspace', 'Referencia', 'VariableName', 'ent_ref', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
set_param([mdl '/Referencia'], 'BackgroundColor', col.entrada);
add_block([lb '/PI de velocidad'], [mdl '/PI de velocidad']);
add_block([lb '/Driver DRV8833'], [mdl '/Driver DRV8833']);
add_block([lb '/Motor CC'], [mdl '/Motor CC']);
add_block([lb '/Encoder'], [mdl '/Encoder'], 'Ts', 'pi_vel.Ts');
add_block([lb '/Caja reductora'], [mdl '/Caja 1:20']);
B(mdl, 'simulink/Math Operations/Gain', 'a rueda (N_REDUCTOR)', 'Gain', sprintf('1/%d', cfg));
B(mdl, 'simulink/Sources/Constant', 'Carga en la rueda', 'Value', 'carga.tau');
L(mdl, 'Referencia/1', 'PI de velocidad/1', 'r');
L(mdl, 'PI de velocidad/1', 'Driver DRV8833/1', 'PWM');
L(mdl, 'Driver DRV8833/1', 'Motor CC/1', 'V');
L(mdl, 'Motor CC/1', 'Encoder/1', 'theta_m');
L(mdl, 'Motor CC/1', 'Caja 1:20/1', 'theta_m');
L(mdl, 'Motor CC/2', 'Caja 1:20/2', 'omega_m');
L(mdl, 'Encoder/2', 'a rueda (N_REDUCTOR)/1', 'omega_enc');
L(mdl, 'a rueda (N_REDUCTOR)/1', 'PI de velocidad/2', 'w_hat');
if cfg == 20
    set_param([mdl '/Motor CC'], 'J_extra', 'caja20.J_in + (rueda.J + carga.J)/caja20.N^2');
    L(mdl, 'Carga en la rueda/1', 'Caja 1:20/3', 'tau_carga rueda');
    salida = 'Caja 1:20';
else
    set_param([mdl '/Motor CC'], 'J_extra', ...
        'caja20.J_in + etapa.J_in/caja20.N^2 + (rueda.J + carga.J)/(caja20.N*etapa.N)^2');
    add_block([lb '/Caja reductora'], [mdl '/Etapa 1:2']);
    mk = Simulink.Mask.get([mdl '/Etapa 1:2']);
    for p = mk.Parameters
        if contains(p.Value, '.'), set_param([mdl '/Etapa 1:2'], p.Name, ['etapa.' p.Name]); end
    end
    L(mdl, 'Caja 1:20/1', 'Etapa 1:2/1', 'theta_intermedio');
    L(mdl, 'Caja 1:20/2', 'Etapa 1:2/2', 'omega_intermedio');
    L(mdl, 'Carga en la rueda/1', 'Etapa 1:2/3', 'tau_carga rueda');
    L(mdl, 'Etapa 1:2/3', 'Caja 1:20/3', 'tau_carga intermedio');
    salida = 'Etapa 1:2';
end
L(mdl, 'Caja 1:20/3', 'Motor CC/2', 'tau_carga');
registrar(mdl, 'Motor CC/1', 'sim_theta_m');
registrar(mdl, [salida '/2'], 'sim_w_rueda');
registrar(mdl, 'Encoder/1', 'sim_cuentas');
registrar(mdl, 'a rueda (N_REDUCTOR)/1', 'sim_w_hat');
registrar(mdl, 'PI de velocidad/1', 'sim_pwm');
registrar(mdl, 'PI de velocidad/2', 'sim_I');
registrar(mdl, 'Motor CC/3', 'sim_i');
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end
save_system(mdl, archivo);
close_system(mdl, 0);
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

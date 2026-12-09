%% construir_modelos.m - arma los modelos de Simulink con bloques basicos
% (revision 27/11/2026). Genera, en simulacion/modelos/:
%   balancin_lazo_cerrado.slx        lazo completo: controlador LQR discreto,
%                                    motores con L, planta no lineal, IMU y
%                                    encoder con ruido, Kalman del firmware
%   balancin_lineal_vs_nolineal.slx  tres lazos con el mismo LQR y estado
%                                    ideal: (A) no lineal + motor con L,
%                                    (B) no lineal + motor reducido,
%                                    (C) planta lineal (A_c, B_c)
% Todo con integradores, ganancias, sumadores, productos y funciones
% trigonometricas; nada de MATLAB Function ni State-Space. Los parametros
% son nombres de variables.m (el modelo se lee junto con las ecuaciones).
% Los bloques quedan ordenados con arrangeSystem; Francisco los acomoda.

aqui = fileparts(mfilename('fullpath'));
raiz = fullfile(aqui, '..');
cd(raiz); variables_silencio = true; variables;
dirMod = fullfile(raiz, 'modelos');

%% 1) Lazo cerrado completo
mdl = 'balancin_lazo_cerrado';
nuevo(mdl);
sub_perturbacion(mdl, 'Perturbacion');
sub_controlador(mdl, 'Controlador LQR', false);
sub_motores(mdl, 'Motores CC y reductora', true);
sub_planta_nl(mdl, 'Planta no lineal');
sub_sensores(mdl, 'Sensores IMU y encoder');
sub_estimacion(mdl, 'Estimacion (firmware)');
sub_traccion(mdl, 'Traccion');
c = @(a,b,n) L(mdl,a,b,n);
c('Controlador LQR/1', 'Motores CC y reductora/1', 'v');
c('Planta no lineal/7', 'Motores CC y reductora/2', 'alpha_dot');
c('Motores CC y reductora/1', 'Planta no lineal/1', 'tau');
c('Perturbacion/1', 'Planta no lineal/2', 'F_d');
c('Planta no lineal/5', 'Sensores IMU y encoder/1', 'x_ddot');
c('Planta no lineal/3', 'Sensores IMU y encoder/2', 'theta');
c('Planta no lineal/4', 'Sensores IMU y encoder/3', 'theta_dot');
c('Planta no lineal/6', 'Sensores IMU y encoder/4', 'theta_ddot');
c('Planta no lineal/8', 'Sensores IMU y encoder/5', 'alpha');
c('Sensores IMU y encoder/1', 'Estimacion (firmware)/1', 'gyro');
c('Sensores IMU y encoder/2', 'Estimacion (firmware)/2', 'acel_x_vertical');
c('Sensores IMU y encoder/3', 'Estimacion (firmware)/3', 'acel_z_frente');
c('Sensores IMU y encoder/4', 'Estimacion (firmware)/4', 'cuentas');
for k = 1:4
    nm = {'x_est','v_est','theta_est','theta_dot_est'};
    c(sprintf('Estimacion (firmware)/%d',k), sprintf('Controlador LQR/%d',k), nm{k});
end
c('Planta no lineal/5', 'Traccion/1', '');
c('Planta no lineal/3', 'Traccion/2', '');
c('Planta no lineal/4', 'Traccion/3', '');
c('Planta no lineal/6', 'Traccion/4', '');
c('Perturbacion/1', 'Traccion/5', '');
registrar(mdl, 'Planta no lineal/1', 'x');
registrar(mdl, 'Planta no lineal/3', 'theta');
registrar(mdl, 'Estimacion (firmware)/1', 'x_est');
registrar(mdl, 'Estimacion (firmware)/3', 'theta_est');
registrar(mdl, 'Estimacion (firmware)/5', 'theta_acel');
registrar(mdl, 'Controlador LQR/1', 'v');
registrar(mdl, 'Motores CC y reductora/2', 'i_a');
registrar(mdl, 'Traccion/1', 'uso_adherencia');
registrar(mdl, 'Perturbacion/1', 'F_d');
terminar(mdl, dirMod);

%% 2) Lineal frente a no lineal (estado ideal, mismo LQR discreto)
mdl = 'balancin_lineal_vs_nolineal';
nuevo(mdl);
sub_controlador(mdl, 'Control A', true);
sub_motores(mdl, 'Motores con L', true);
sub_planta_nl(mdl, 'Planta no lineal A');
sub_controlador(mdl, 'Control B', true);
sub_motores(mdl, 'Motores reducido', false);
sub_planta_nl(mdl, 'Planta no lineal B');
sub_controlador(mdl, 'Control C', true);
sub_planta_lineal(mdl, 'Planta lineal');
B(mdl, 'simulink/Sources/Constant', 'F_d = 0', 'Value', '0');
c = @(a,b,n) L(mdl,a,b,n);
nm = {'x','x_dot','theta','theta_dot'};
for lazo = {'A','B'}
    s = lazo{1};
    mot = 'Motores con L'; if s == 'B', mot = 'Motores reducido'; end
    pl = ['Planta no lineal ' s]; ct = ['Control ' s];
    c([ct '/1'], [mot '/1'], ['v_' s]);
    c([pl '/7'], [mot '/2'], ['alpha_dot_' s]);
    c([mot '/1'], [pl '/1'], ['tau_' s]);
    c('F_d = 0/1', [pl '/2'], '');
    for k = 1:4, c(sprintf('%s/%d',pl,k), sprintf('%s/%d',ct,k), [nm{k} '_' s]); end
    registrar(mdl, [pl '/3'], ['theta_' s]);
    registrar(mdl, [pl '/1'], ['x_' s]);
    registrar(mdl, [ct '/1'], ['v_' s]);
end
c('Control C/1', 'Planta lineal/1', 'v_C');
c('F_d = 0/1', 'Planta lineal/2', '');
for k = 1:4, c(sprintf('Planta lineal/%d',k), sprintf('Control C/%d',k), [nm{k} '_C']); end
registrar(mdl, 'Planta lineal/3', 'theta_C');
registrar(mdl, 'Planta lineal/1', 'x_C');
registrar(mdl, 'Control C/1', 'v_C');
terminar(mdl, dirMod);
fprintf('Modelos guardados en %s\n', dirMod);

%% ================= subsistemas =================
function sub_perturbacion(mdl, nombre)
s = subsis(mdl, nombre);
B(s, 'simulink/Sources/Step', 'Inicio empujon', 'Time', 't_emp', 'Before', '0', 'After', 'F_emp');
B(s, 'simulink/Sources/Step', 'Fin empujon', 'Time', 't_emp+dt_emp', 'Before', '0', 'After', 'F_emp');
B(s, 'simulink/Math Operations/Sum', 'Pulso', 'Inputs', '+-');
B(s, 'simulink/Sinks/Out1', 'F_d');
L(s, 'Inicio empujon/1', 'Pulso/1', ''); L(s, 'Fin empujon/1', 'Pulso/2', '');
L(s, 'Pulso/1', 'F_d/1', 'F_d');
ordenar(s);
end

function sub_controlador(mdl, nombre, conZOH)
% v = -K_lqr*[x; x_dot; theta; theta_dot], saturada en +-V_sat.
s = subsis(mdl, nombre);
ent = {'x','x_dot','theta','theta_dot'};
B(s, 'simulink/Math Operations/Sum', 'Suma', 'Inputs', '++++');
for k = 1:4
    B(s, 'simulink/Sources/In1', ent{k});
    B(s, 'simulink/Math Operations/Gain', sprintf('-K%d',k), 'Gain', sprintf('-K_lqr(%d)',k));
    if conZOH
        B(s, 'simulink/Discrete/Zero-Order Hold', ['Muestreo ' ent{k}], 'SampleTime', 'Ts');
        L(s, [ent{k} '/1'], ['Muestreo ' ent{k} '/1'], ent{k});
        L(s, ['Muestreo ' ent{k} '/1'], sprintf('-K%d/1',k), [ent{k} '[k]']);
    else
        L(s, [ent{k} '/1'], sprintf('-K%d/1',k), ent{k});
    end
    L(s, sprintf('-K%d/1',k), sprintf('Suma/%d',k), '');
end
B(s, 'simulink/Discontinuities/Saturation', 'Saturacion bateria', 'UpperLimit', 'V_sat', 'LowerLimit', '-V_sat');
B(s, 'simulink/Sinks/Out1', 'v');
L(s, 'Suma/1', 'Saturacion bateria/1', 'v_lqr');
L(s, 'Saturacion bateria/1', 'v/1', 'v');
ordenar(s);
end

function sub_motores(mdl, nombre, conL)
% Dos motores iguales (plano de pitch). Constantes en el eje del motor.
% con L:     L_a di/dt = v - R_m i - k_e w_m
% reducido:  i = (v - k_e w_m)/R_m        (tau_el = L_a/R_m ~ 0,2 ms << Ts)
% tau = 2 N (k_t i - tau_c (2/pi) atan(k_f w_m) usar_friccion - b_m w_m)
s = subsis(mdl, nombre);
B(s, 'simulink/Sources/In1', 'v');
B(s, 'simulink/Sources/In1', 'alpha_dot');
B(s, 'simulink/Math Operations/Gain', 'Reductora N', 'Gain', 'N');
B(s, 'simulink/Math Operations/Gain', 'k_e', 'Gain', 'k_e');
L(s, 'alpha_dot/1', 'Reductora N/1', 'alpha_dot');
L(s, 'Reductora N/1', 'k_e/1', 'w_m');
if conL
    B(s, 'simulink/Math Operations/Sum', 'Malla', 'Inputs', '+--');
    B(s, 'simulink/Math Operations/Gain', '1 sobre L_a', 'Gain', '1/L_a');
    B(s, 'simulink/Continuous/Integrator', 'Integrador i', 'InitialCondition', '0');
    B(s, 'simulink/Math Operations/Gain', 'R_m', 'Gain', 'R_m');
    L(s, 'v/1', 'Malla/1', 'v'); L(s, 'k_e/1', 'Malla/2', 'e_b');
    L(s, 'Malla/1', '1 sobre L_a/1', 'L di/dt'); L(s, '1 sobre L_a/1', 'Integrador i/1', 'di/dt');
    L(s, 'Integrador i/1', 'R_m/1', 'i'); L(s, 'R_m/1', 'Malla/3', 'R_m i');
    fuente_i = 'Integrador i/1';
else
    B(s, 'simulink/Math Operations/Sum', 'Malla', 'Inputs', '+-');
    B(s, 'simulink/Math Operations/Gain', '1 sobre R_m', 'Gain', '1/R_m');
    L(s, 'v/1', 'Malla/1', 'v'); L(s, 'k_e/1', 'Malla/2', 'e_b');
    L(s, 'Malla/1', '1 sobre R_m/1', 'v - e_b');
    fuente_i = '1 sobre R_m/1';
end
B(s, 'simulink/Math Operations/Gain', 'k_t', 'Gain', 'k_t');
B(s, 'simulink/Math Operations/Gain', 'k_f', 'Gain', 'k_f');
B(s, 'simulink/Math Operations/Trigonometric Function', 'atan', 'Operator', 'atan');
B(s, 'simulink/Math Operations/Gain', 'Coulomb', 'Gain', 'usar_friccion*tau_c*2/pi');
B(s, 'simulink/Math Operations/Gain', 'b_m', 'Gain', 'b_m');
B(s, 'simulink/Math Operations/Sum', 'Torque neto', 'Inputs', '+--');
B(s, 'simulink/Math Operations/Gain', '2 motores x N', 'Gain', '2*N');
B(s, 'simulink/Sinks/Out1', 'tau');
B(s, 'simulink/Sinks/Out1', 'i');
L(s, fuente_i, 'k_t/1', 'i');
L(s, 'k_t/1', 'Torque neto/1', 'tau_em');
L(s, 'Reductora N/1', 'k_f/1', ''); L(s, 'k_f/1', 'atan/1', '');
L(s, 'atan/1', 'Coulomb/1', ''); L(s, 'Coulomb/1', 'Torque neto/2', 'tau_fc');
L(s, 'Reductora N/1', 'b_m/1', ''); L(s, 'b_m/1', 'Torque neto/3', 'tau_fv');
L(s, 'Torque neto/1', '2 motores x N/1', 'tau_motor');
L(s, '2 motores x N/1', 'tau/1', 'tau');
L(s, fuente_i, 'i/1', '');
ordenar(s);
end

function sub_planta_nl(mdl, nombre)
% Euler-Lagrange con q = [x; theta], alpha = x/r_w - theta:
%  m_a xdd + (m_b cos th - m_c) thdd = tau/r_w + m_b sin th thd^2 + F_d
%  (m_b cos th - m_c) xdd + m_d thdd = -tau + M_p g l_p sin th + l_p cos th F_d
s = subsis(mdl, nombre);
B(s, 'simulink/Sources/In1', 'tau');
B(s, 'simulink/Sources/In1', 'F_d');
B(s, 'simulink/Continuous/Integrator', 'Integrador x_dot', 'InitialCondition', '0');
B(s, 'simulink/Continuous/Integrator', 'Integrador x', 'InitialCondition', '0');
B(s, 'simulink/Continuous/Integrator', 'Integrador theta_dot', 'InitialCondition', '0');
B(s, 'simulink/Continuous/Integrator', 'Integrador theta', 'InitialCondition', 'th0');
B(s, 'simulink/Math Operations/Trigonometric Function', 'sin', 'Operator', 'sin');
B(s, 'simulink/Math Operations/Trigonometric Function', 'cos', 'Operator', 'cos');
B(s, 'simulink/Math Operations/Product', 'theta_dot^2', 'Inputs', '**');
% m12 = m_b cos th - m_c
B(s, 'simulink/Math Operations/Gain', 'm_b', 'Gain', 'm_b');
B(s, 'simulink/Sources/Constant', 'm_c', 'Value', 'm_c');
B(s, 'simulink/Math Operations/Sum', 'm12', 'Inputs', '+-');
% f1 = tau/r_w + m_b sin th thd^2 + F_d
B(s, 'simulink/Math Operations/Gain', '1 sobre r_w', 'Gain', '1/r_w');
B(s, 'simulink/Math Operations/Product', 'sin*thd^2', 'Inputs', '**');
B(s, 'simulink/Math Operations/Gain', 'm_b centrifugo', 'Gain', 'm_b');
B(s, 'simulink/Math Operations/Sum', 'f1', 'Inputs', '+++');
% f2 = -tau + M_p g l_p sin th + l_p cos th F_d
B(s, 'simulink/Math Operations/Gain', 'M_p g l_p', 'Gain', 'M_p*g*l_p');
B(s, 'simulink/Math Operations/Product', 'cos*F_d', 'Inputs', '**');
B(s, 'simulink/Math Operations/Gain', 'l_p', 'Gain', 'l_p');
B(s, 'simulink/Math Operations/Sum', 'f2', 'Inputs', '-++');
% det = m_a m_d - m12^2
B(s, 'simulink/Math Operations/Product', 'm12^2', 'Inputs', '**');
B(s, 'simulink/Sources/Constant', 'm_a m_d', 'Value', 'm_a*m_d');
B(s, 'simulink/Math Operations/Sum', 'det', 'Inputs', '+-');
% xdd = (m_d f1 - m12 f2)/det ; thdd = (m_a f2 - m12 f1)/det
B(s, 'simulink/Math Operations/Gain', 'm_d', 'Gain', 'm_d');
B(s, 'simulink/Math Operations/Product', 'm12*f2', 'Inputs', '**');
B(s, 'simulink/Math Operations/Sum', 'num x', 'Inputs', '+-');
B(s, 'simulink/Math Operations/Product', 'x_ddot = num x sobre det', 'Inputs', '*/');
B(s, 'simulink/Math Operations/Gain', 'm_a', 'Gain', 'm_a');
B(s, 'simulink/Math Operations/Product', 'm12*f1', 'Inputs', '**');
B(s, 'simulink/Math Operations/Sum', 'num theta', 'Inputs', '+-');
B(s, 'simulink/Math Operations/Product', 'theta_ddot = num theta sobre det', 'Inputs', '*/');
% alpha = x/r_w - theta
B(s, 'simulink/Math Operations/Gain', '1 sobre r_w (x)', 'Gain', '1/r_w');
B(s, 'simulink/Math Operations/Sum', 'alpha', 'Inputs', '+-');
B(s, 'simulink/Math Operations/Gain', '1 sobre r_w (x_dot)', 'Gain', '1/r_w');
B(s, 'simulink/Math Operations/Sum', 'alpha_dot', 'Inputs', '+-');
sal = {'x','x_dot','theta','theta_dot','x_ddot','theta_ddot','alpha_dot','alpha'};
for k = 1:numel(sal), B(s, 'simulink/Sinks/Out1', ['out ' sal{k}]); end
% integradores
L(s, 'x_ddot = num x sobre det/1', 'Integrador x_dot/1', 'x_ddot');
L(s, 'Integrador x_dot/1', 'Integrador x/1', 'x_dot');
L(s, 'theta_ddot = num theta sobre det/1', 'Integrador theta_dot/1', 'theta_ddot');
L(s, 'Integrador theta_dot/1', 'Integrador theta/1', 'theta_dot');
L(s, 'Integrador theta/1', 'sin/1', 'theta'); L(s, 'Integrador theta/1', 'cos/1', '');
L(s, 'Integrador theta_dot/1', 'theta_dot^2/1', ''); L(s, 'Integrador theta_dot/1', 'theta_dot^2/2', '');
% m12
L(s, 'cos/1', 'm_b/1', 'cos th'); L(s, 'm_b/1', 'm12/1', ''); L(s, 'm_c/1', 'm12/2', '');
% f1
L(s, 'tau/1', '1 sobre r_w/1', 'tau');
L(s, 'sin/1', 'sin*thd^2/1', 'sin th'); L(s, 'theta_dot^2/1', 'sin*thd^2/2', 'thd^2');
L(s, 'sin*thd^2/1', 'm_b centrifugo/1', '');
L(s, '1 sobre r_w/1', 'f1/1', ''); L(s, 'm_b centrifugo/1', 'f1/2', ''); L(s, 'F_d/1', 'f1/3', 'F_d');
% f2
L(s, 'tau/1', 'f2/1', ''); L(s, 'sin/1', 'M_p g l_p/1', ''); L(s, 'M_p g l_p/1', 'f2/2', 'torque peso');
L(s, 'cos/1', 'cos*F_d/1', ''); L(s, 'F_d/1', 'cos*F_d/2', ''); L(s, 'cos*F_d/1', 'l_p/1', '');
L(s, 'l_p/1', 'f2/3', '');
% det
L(s, 'm12/1', 'm12^2/1', 'm12'); L(s, 'm12/1', 'm12^2/2', '');
L(s, 'm_a m_d/1', 'det/1', ''); L(s, 'm12^2/1', 'det/2', '');
% xdd
L(s, 'f1/1', 'm_d/1', 'f1'); L(s, 'm_d/1', 'num x/1', '');
L(s, 'm12/1', 'm12*f2/1', ''); L(s, 'f2/1', 'm12*f2/2', 'f2'); L(s, 'm12*f2/1', 'num x/2', '');
L(s, 'num x/1', 'x_ddot = num x sobre det/1', ''); L(s, 'det/1', 'x_ddot = num x sobre det/2', 'det');
% thdd
L(s, 'f2/1', 'm_a/1', ''); L(s, 'm_a/1', 'num theta/1', '');
L(s, 'm12/1', 'm12*f1/1', ''); L(s, 'f1/1', 'm12*f1/2', ''); L(s, 'm12*f1/1', 'num theta/2', '');
L(s, 'num theta/1', 'theta_ddot = num theta sobre det/1', ''); L(s, 'det/1', 'theta_ddot = num theta sobre det/2', '');
% alpha
L(s, 'Integrador x/1', '1 sobre r_w (x)/1', 'x'); L(s, '1 sobre r_w (x)/1', 'alpha/1', '');
L(s, 'Integrador theta/1', 'alpha/2', '');
L(s, 'Integrador x_dot/1', '1 sobre r_w (x_dot)/1', ''); L(s, '1 sobre r_w (x_dot)/1', 'alpha_dot/1', '');
L(s, 'Integrador theta_dot/1', 'alpha_dot/2', '');
% salidas
L(s, 'Integrador x/1', 'out x/1', ''); L(s, 'Integrador x_dot/1', 'out x_dot/1', '');
L(s, 'Integrador theta/1', 'out theta/1', ''); L(s, 'Integrador theta_dot/1', 'out theta_dot/1', '');
L(s, 'x_ddot = num x sobre det/1', 'out x_ddot/1', ''); L(s, 'theta_ddot = num theta sobre det/1', 'out theta_ddot/1', '');
L(s, 'alpha_dot/1', 'out alpha_dot/1', 'alpha_dot'); L(s, 'alpha/1', 'out alpha/1', 'alpha');
ordenar(s);
end

function sub_planta_lineal(mdl, nombre)
% x_dot' = A_c(2,:) x + B_c(2) v + Bd_c(2) F_d ; idem theta_dot (fila 4)
s = subsis(mdl, nombre);
B(s, 'simulink/Sources/In1', 'v');
B(s, 'simulink/Sources/In1', 'F_d');
B(s, 'simulink/Continuous/Integrator', 'Integrador x_dot', 'InitialCondition', '0');
B(s, 'simulink/Continuous/Integrator', 'Integrador x', 'InitialCondition', '0');
B(s, 'simulink/Continuous/Integrator', 'Integrador theta_dot', 'InitialCondition', '0');
B(s, 'simulink/Continuous/Integrator', 'Integrador theta', 'InitialCondition', 'th0');
B(s, 'simulink/Math Operations/Sum', 'x_ddot', 'Inputs', '+++++');
B(s, 'simulink/Math Operations/Sum', 'theta_ddot', 'Inputs', '+++++');
src = {'Integrador x/1','Integrador x_dot/1','Integrador theta/1','Integrador theta_dot/1'};
for fila = [2 4]
    dst = 'x_ddot'; if fila == 4, dst = 'theta_ddot'; end
    for col = 2:4      % A_c(:,1) = 0: x no aparece (invariancia de traslacion)
        nb = sprintf('A%d%d', fila, col);
        B(s, 'simulink/Math Operations/Gain', nb, 'Gain', sprintf('A_c(%d,%d)', fila, col));
        L(s, src{col}, [nb '/1'], ''); L(s, [nb '/1'], sprintf('%s/%d', dst, col-1), '');
    end
    nb = sprintf('B%d', fila);
    B(s, 'simulink/Math Operations/Gain', nb, 'Gain', sprintf('B_c(%d)', fila));
    L(s, 'v/1', [nb '/1'], ''); L(s, [nb '/1'], [dst '/4'], '');
    nb = sprintf('Bd%d', fila);
    B(s, 'simulink/Math Operations/Gain', nb, 'Gain', sprintf('Bd_c(%d)', fila));
    L(s, 'F_d/1', [nb '/1'], ''); L(s, [nb '/1'], [dst '/5'], '');
end
L(s, 'x_ddot/1', 'Integrador x_dot/1', 'x_ddot');
L(s, 'Integrador x_dot/1', 'Integrador x/1', 'x_dot');
L(s, 'theta_ddot/1', 'Integrador theta_dot/1', 'theta_ddot');
L(s, 'Integrador theta_dot/1', 'Integrador theta/1', 'theta_dot');
sal = {'x','x_dot','theta','theta_dot'};
for k = 1:4
    B(s, 'simulink/Sinks/Out1', ['out ' sal{k}]);
    L(s, src{k}, ['out ' sal{k} '/1'], '');
end
set_param(lineade(s, 'Integrador x/1'), 'Name', 'x');
set_param(lineade(s, 'Integrador theta/1'), 'Name', 'theta');
ordenar(s);
end

function sub_sensores(mdl, nombre)
% Acelerometro en h_imu sobre el eje (ejes del cuerpo; MPU: X vertical,
% Z al frente):
%   f_frente   = xdd cos th + h thdd - g sin th
%   f_vertical = xdd sin th - h thd^2 + g cos th
% DLPF del MPU (256 Hz) como primer orden w_f; ruido de hoja de datos;
% muestreo Ts. Encoder: cuentas = round(N alpha / q_enc).
s = subsis(mdl, nombre);
ent = {'x_ddot','theta','theta_dot','theta_ddot','alpha'};
for k = 1:5, B(s, 'simulink/Sources/In1', ent{k}); end
B(s, 'simulink/Math Operations/Trigonometric Function', 'sin', 'Operator', 'sin');
B(s, 'simulink/Math Operations/Trigonometric Function', 'cos', 'Operator', 'cos');
L(s, 'theta/1', 'sin/1', 'theta'); L(s, 'theta/1', 'cos/1', '');
% frente
B(s, 'simulink/Math Operations/Product', 'xdd*cos', 'Inputs', '**');
B(s, 'simulink/Math Operations/Gain', 'h_imu (thdd)', 'Gain', 'h_imu');
B(s, 'simulink/Math Operations/Gain', 'g (sin)', 'Gain', 'g');
B(s, 'simulink/Math Operations/Sum', 'f_frente', 'Inputs', '++-');
L(s, 'x_ddot/1', 'xdd*cos/1', 'x_ddot'); L(s, 'cos/1', 'xdd*cos/2', 'cos th');
L(s, 'theta_ddot/1', 'h_imu (thdd)/1', 'theta_ddot'); L(s, 'sin/1', 'g (sin)/1', 'sin th');
L(s, 'xdd*cos/1', 'f_frente/1', ''); L(s, 'h_imu (thdd)/1', 'f_frente/2', 'h thdd');
L(s, 'g (sin)/1', 'f_frente/3', '');
% vertical
B(s, 'simulink/Math Operations/Product', 'xdd*sin', 'Inputs', '**');
B(s, 'simulink/Math Operations/Product', 'thd^2', 'Inputs', '**');
B(s, 'simulink/Math Operations/Gain', 'h_imu (thd^2)', 'Gain', 'h_imu');
B(s, 'simulink/Math Operations/Gain', 'g (cos)', 'Gain', 'g');
B(s, 'simulink/Math Operations/Sum', 'f_vertical', 'Inputs', '+-+');
L(s, 'x_ddot/1', 'xdd*sin/1', ''); L(s, 'sin/1', 'xdd*sin/2', '');
L(s, 'theta_dot/1', 'thd^2/1', 'theta_dot'); L(s, 'theta_dot/1', 'thd^2/2', '');
L(s, 'thd^2/1', 'h_imu (thd^2)/1', ''); L(s, 'cos/1', 'g (cos)/1', '');
L(s, 'xdd*sin/1', 'f_vertical/1', ''); L(s, 'h_imu (thd^2)/1', 'f_vertical/2', 'centripeta');
L(s, 'g (cos)/1', 'f_vertical/3', '');
% filtro DLPF + ruido + muestreo para los tres canales
canal = {'f_vertical', 'acel_x_vertical', 'sig_acc', '1', '-g*sin(0)+g*cos(th0)'; ...
         'f_frente',   'acel_z_frente',   'sig_acc', '2', '-g*sin(th0)'; ...
         'theta_dot',  'gyro',            'sig_gyro','3', '0'};
for k = 1:3
    fuente = [canal{k,1} '/1'];
    nm = canal{k,2};
    B(s, 'simulink/Math Operations/Sum', ['DLPF error ' nm], 'Inputs', '+-');
    B(s, 'simulink/Math Operations/Gain', ['DLPF w_f ' nm], 'Gain', '2*pi*BW_imu');
    B(s, 'simulink/Continuous/Integrator', ['DLPF ' nm], 'InitialCondition', canal{k,5});
    B(s, 'simulink/Sources/Random Number', ['Ruido ' nm], 'Mean', '0', ...
        'Variance', [canal{k,3} '^2'], 'Seed', canal{k,4}, 'SampleTime', 'Ts');
    B(s, 'simulink/Math Operations/Gain', ['usar_ruido ' nm], 'Gain', 'usar_ruido');
    B(s, 'simulink/Discrete/Zero-Order Hold', ['Muestreo ' nm], 'SampleTime', 'Ts');
    B(s, 'simulink/Math Operations/Sum', ['Medicion ' nm], 'Inputs', '+++');
    B(s, 'simulink/Sinks/Out1', nm);
    L(s, fuente, ['DLPF error ' nm '/1'], '');
    L(s, ['DLPF ' nm '/1'], ['DLPF error ' nm '/2'], '');
    L(s, ['DLPF error ' nm '/1'], ['DLPF w_f ' nm '/1'], '');
    L(s, ['DLPF w_f ' nm '/1'], ['DLPF ' nm '/1'], '');
    L(s, ['DLPF ' nm '/1'], ['Muestreo ' nm '/1'], [nm ' filtrada']);
    L(s, ['Muestreo ' nm '/1'], ['Medicion ' nm '/1'], '');
    L(s, ['Ruido ' nm '/1'], ['usar_ruido ' nm '/1'], '');
    L(s, ['usar_ruido ' nm '/1'], ['Medicion ' nm '/2'], 'ruido');
    if k == 3
        B(s, 'simulink/Sources/Constant', 'bias_gyro', 'Value', 'bias_gyro');
        L(s, 'bias_gyro/1', ['Medicion ' nm '/3'], 'bias');
    else
        B(s, 'simulink/Sources/Constant', ['Cero ' nm], 'Value', '0');
        L(s, ['Cero ' nm '/1'], ['Medicion ' nm '/3'], '');
    end
    L(s, ['Medicion ' nm '/1'], [nm '/1'], nm);
end
% el giroscopo mide theta_dot: el orden de salida es gyro, acel_x, acel_z
set_param([s '/gyro'], 'Port', '1');
set_param([s '/acel_x_vertical'], 'Port', '2');
% encoder
B(s, 'simulink/Math Operations/Gain', 'N sobre q_enc', 'Gain', 'N/q_enc');
B(s, 'simulink/Discontinuities/Quantizer', 'Cuantizacion', 'QuantizationInterval', '1');
B(s, 'simulink/Discrete/Zero-Order Hold', 'Muestreo encoder', 'SampleTime', 'Ts');
B(s, 'simulink/Sinks/Out1', 'cuentas');
L(s, 'alpha/1', 'N sobre q_enc/1', 'alpha'); L(s, 'N sobre q_enc/1', 'Cuantizacion/1', 'cuentas continuas');
L(s, 'Cuantizacion/1', 'Muestreo encoder/1', ''); L(s, 'Muestreo encoder/1', 'cuentas/1', 'cuentas');
ordenar(s);
end

function sub_estimacion(mdl, nombre)
% Igual al firmware (balancin.ino, lazo de 5 ms), con la cinematica del
% encoder corregida si enc_suma_theta = 1:
%   tilt = -atan2(a_z, a_x) + comp_acel*xdd_est[k-1]/g
%   Kalman de 2 estados (theta, bias), P simetrica (3 elementos)
%   alpha = cuentas q_enc/N ; x = r_w (alpha + e theta) ; v = r_w (alpha_dot + e theta_dot)
s = subsis(mdl, nombre);
ent = {'gyro','acel_x_vertical','acel_z_frente','cuentas'};
for k = 1:4, B(s, 'simulink/Sources/In1', ent{k}); end
D = @(nm, ic) B(s, 'simulink/Discrete/Unit Delay', nm, 'InitialCondition', ic, 'SampleTime', 'Ts');
G = @(nm, k) B(s, 'simulink/Math Operations/Gain', nm, 'Gain', k);
S = @(nm, sg) B(s, 'simulink/Math Operations/Sum', nm, 'Inputs', sg);
P = @(nm, sg) B(s, 'simulink/Math Operations/Product', nm, 'Inputs', sg);
% --- angulo del acelerometro con compensacion ---
B(s, 'simulink/Math Operations/Trigonometric Function', 'atan2', 'Operator', 'atan2');
G('signo atan2', '-1'); G('comp_acel sobre g', 'comp_acel/g'); S('tilt', '++');
L(s, 'acel_z_frente/1', 'atan2/1', 'a_z'); L(s, 'acel_x_vertical/1', 'atan2/2', 'a_x');
L(s, 'atan2/1', 'signo atan2/1', ''); L(s, 'signo atan2/1', 'tilt/1', 'theta_acel cruda');
L(s, 'comp_acel sobre g/1', 'tilt/2', '');
% --- Kalman ---
D('z^-1 angulo', 'th0'); D('z^-1 bias', 'bias_gyro');
D('z^-1 P00', 'P_inf(1,1)'); D('z^-1 P01', 'P_inf(1,2)'); D('z^-1 P11', 'P_inf(2,2)');
S('rate', '+-'); G('Ts rate', 'Ts'); S('angulo predicho', '++');
L(s, 'gyro/1', 'rate/1', 'gyro'); L(s, 'z^-1 bias/1', 'rate/2', 'bias[k-1]');
L(s, 'rate/1', 'Ts rate/1', 'rate'); L(s, 'z^-1 angulo/1', 'angulo predicho/1', 'angulo[k-1]');
L(s, 'Ts rate/1', 'angulo predicho/2', '');
G('Ts P11', 'Ts'); G('2 P01', '2'); B(s, 'simulink/Sources/Constant', 'qang', 'Value', 'qang');
S('suma P00', '+-+'); G('Ts (P00)', 'Ts'); S('P00 predicha', '++');
L(s, 'z^-1 P11/1', 'Ts P11/1', 'P11[k-1]'); L(s, 'z^-1 P01/1', '2 P01/1', 'P01[k-1]');
L(s, 'Ts P11/1', 'suma P00/1', 'Ts P11'); L(s, '2 P01/1', 'suma P00/2', ''); L(s, 'qang/1', 'suma P00/3', '');
L(s, 'suma P00/1', 'Ts (P00)/1', ''); L(s, 'z^-1 P00/1', 'P00 predicha/1', 'P00[k-1]');
L(s, 'Ts (P00)/1', 'P00 predicha/2', '');
S('P01 predicha', '+-'); L(s, 'z^-1 P01/1', 'P01 predicha/1', ''); L(s, 'Ts P11/1', 'P01 predicha/2', '');
B(s, 'simulink/Sources/Constant', 'qbias Ts', 'Value', 'qbias*Ts'); S('P11 predicha', '++');
L(s, 'z^-1 P11/1', 'P11 predicha/1', ''); L(s, 'qbias Ts/1', 'P11 predicha/2', '');
B(s, 'simulink/Sources/Constant', 'rk', 'Value', 'rk'); S('S', '++');
L(s, 'P00 predicha/1', 'S/1', 'P00-'); L(s, 'rk/1', 'S/2', '');
P('K0', '*/'); P('K1', '*/');
L(s, 'P00 predicha/1', 'K0/1', ''); L(s, 'S/1', 'K0/2', 'S');
L(s, 'P01 predicha/1', 'K1/1', 'P01-'); L(s, 'S/1', 'K1/2', '');
S('innovacion', '+-'); L(s, 'tilt/1', 'innovacion/1', 'tilt'); L(s, 'angulo predicho/1', 'innovacion/2', 'angulo-');
P('K0 y', '**'); S('angulo', '++');
L(s, 'K0/1', 'K0 y/1', 'K0'); L(s, 'innovacion/1', 'K0 y/2', 'y');
L(s, 'angulo predicho/1', 'angulo/1', ''); L(s, 'K0 y/1', 'angulo/2', '');
L(s, 'angulo/1', 'z^-1 angulo/1', 'theta_est');
P('K1 y', '**'); S('bias', '++');
L(s, 'K1/1', 'K1 y/1', 'K1'); L(s, 'innovacion/1', 'K1 y/2', '');
L(s, 'z^-1 bias/1', 'bias/1', ''); L(s, 'K1 y/1', 'bias/2', ''); L(s, 'bias/1', 'z^-1 bias/1', 'bias');
P('K0 P00', '**'); S('P00', '+-');
L(s, 'K0/1', 'K0 P00/1', ''); L(s, 'P00 predicha/1', 'K0 P00/2', '');
L(s, 'P00 predicha/1', 'P00/1', ''); L(s, 'K0 P00/1', 'P00/2', ''); L(s, 'P00/1', 'z^-1 P00/1', 'P00');
P('K0 P01', '**'); S('P01', '+-');
L(s, 'K0/1', 'K0 P01/1', ''); L(s, 'P01 predicha/1', 'K0 P01/2', '');
L(s, 'P01 predicha/1', 'P01/1', ''); L(s, 'K0 P01/1', 'P01/2', ''); L(s, 'P01/1', 'z^-1 P01/1', 'P01');
P('K1 P01', '**'); S('P11', '+-');
L(s, 'K1/1', 'K1 P01/1', ''); L(s, 'P01 predicha/1', 'K1 P01/2', '');
L(s, 'P11 predicha/1', 'P11/1', ''); L(s, 'K1 P01/1', 'P11/2', ''); L(s, 'P11/1', 'z^-1 P11/1', 'P11');
S('theta_dot', '+-'); L(s, 'gyro/1', 'theta_dot/1', ''); L(s, 'bias/1', 'theta_dot/2', '');
% --- encoder ---
G('q_enc sobre N', 'q_enc/N');
L(s, 'cuentas/1', 'q_enc sobre N/1', 'cuentas');
D('z^-1 alpha', 'round(-th0*N/q_enc)*q_enc/N'); S('delta alpha', '+-'); G('1 sobre Ts (alpha)', '1/Ts');
L(s, 'q_enc sobre N/1', 'delta alpha/1', 'alpha_med'); L(s, 'q_enc sobre N/1', 'z^-1 alpha/1', '');
L(s, 'z^-1 alpha/1', 'delta alpha/2', ''); L(s, 'delta alpha/1', '1 sobre Ts (alpha)/1', '');
G('e (theta)', 'enc_suma_theta'); S('alpha + theta', '++'); G('r_w (x)', 'r_w');
L(s, 'angulo/1', 'e (theta)/1', ''); L(s, 'q_enc sobre N/1', 'alpha + theta/1', '');
L(s, 'e (theta)/1', 'alpha + theta/2', ''); L(s, 'alpha + theta/1', 'r_w (x)/1', '');
G('e (theta_dot)', 'enc_suma_theta'); S('alpha_dot + theta_dot', '++'); G('r_w (v)', 'r_w');
L(s, 'theta_dot/1', 'e (theta_dot)/1', 'theta_dot_est'); L(s, '1 sobre Ts (alpha)/1', 'alpha_dot + theta_dot/1', 'alpha_dot_med');
L(s, 'e (theta_dot)/1', 'alpha_dot + theta_dot/2', ''); L(s, 'alpha_dot + theta_dot/1', 'r_w (v)/1', '');
% --- aceleracion estimada para la compensacion (filtro del firmware) ---
D('z^-1 v', '0'); S('delta v', '+-'); G('1 sobre Ts (v)', '1/Ts');
L(s, 'r_w (v)/1', 'delta v/1', 'v_est'); L(s, 'r_w (v)/1', 'z^-1 v/1', '');
L(s, 'z^-1 v/1', 'delta v/2', ''); L(s, 'delta v/1', '1 sobre Ts (v)/1', '');
D('z^-1 xdd_est', '0'); S('error xdd', '+-'); G('alfa_xdd', 'alfa_xdd'); S('xdd_est', '++');
L(s, '1 sobre Ts (v)/1', 'error xdd/1', 'xdd'); L(s, 'z^-1 xdd_est/1', 'error xdd/2', 'xdd_est[k-1]');
L(s, 'error xdd/1', 'alfa_xdd/1', ''); L(s, 'z^-1 xdd_est/1', 'xdd_est/1', '');
L(s, 'alfa_xdd/1', 'xdd_est/2', ''); L(s, 'xdd_est/1', 'z^-1 xdd_est/1', 'xdd_est');
L(s, 'z^-1 xdd_est/1', 'comp_acel sobre g/1', '');
% --- salidas ---
sal = {'x_est','r_w (x)/1'; 'v_est','r_w (v)/1'; 'theta_est','angulo/1'; ...
       'theta_dot_est','theta_dot/1'; 'theta_acel','tilt/1'};
for k = 1:size(sal,1)
    B(s, 'simulink/Sinks/Out1', sal{k,1});
    L(s, sal{k,2}, [sal{k,1} '/1'], '');
end
set_param(lineade(s, 'r_w (x)/1'), 'Name', 'x_est');
ordenar(s);
end

function sub_traccion(mdl, nombre)
% F_t = M_tot xdd + m_b (cos th thdd - sin th thd^2) - F_d  (fuerza del piso)
% N_n = M_tot g - m_b (sin th thdd + cos th thd^2)          (normal)
% uso = F_t/N_n : tiene que quedar por debajo de mu (no se modela el patinaje)
s = subsis(mdl, nombre);
ent = {'x_ddot','theta','theta_dot','theta_ddot','F_d'};
for k = 1:5, B(s, 'simulink/Sources/In1', ent{k}); end
B(s, 'simulink/Math Operations/Trigonometric Function', 'sin', 'Operator', 'sin');
B(s, 'simulink/Math Operations/Trigonometric Function', 'cos', 'Operator', 'cos');
B(s, 'simulink/Math Operations/Product', 'thd^2', 'Inputs', '**');
B(s, 'simulink/Math Operations/Product', 'cos thdd', 'Inputs', '**');
B(s, 'simulink/Math Operations/Product', 'sin thd^2', 'Inputs', '**');
B(s, 'simulink/Math Operations/Product', 'sin thdd', 'Inputs', '**');
B(s, 'simulink/Math Operations/Product', 'cos thd^2', 'Inputs', '**');
B(s, 'simulink/Math Operations/Gain', 'M_tot', 'Gain', 'M_tot');
B(s, 'simulink/Math Operations/Sum', 'tangencial', 'Inputs', '+-');
B(s, 'simulink/Math Operations/Gain', 'm_b (t)', 'Gain', 'm_b');
B(s, 'simulink/Math Operations/Sum', 'F_t', 'Inputs', '++-');
B(s, 'simulink/Math Operations/Sum', 'radial', 'Inputs', '++');
B(s, 'simulink/Math Operations/Gain', 'm_b (n)', 'Gain', 'm_b');
B(s, 'simulink/Sources/Constant', 'M_tot g', 'Value', 'M_tot*g');
B(s, 'simulink/Math Operations/Sum', 'N_n', 'Inputs', '+-');
B(s, 'simulink/Math Operations/Product', 'F_t sobre N_n', 'Inputs', '*/');
B(s, 'simulink/Sinks/Out1', 'uso_adherencia');
L(s, 'theta/1', 'sin/1', 'theta'); L(s, 'theta/1', 'cos/1', '');
L(s, 'theta_dot/1', 'thd^2/1', 'theta_dot'); L(s, 'theta_dot/1', 'thd^2/2', '');
L(s, 'cos/1', 'cos thdd/1', ''); L(s, 'theta_ddot/1', 'cos thdd/2', 'theta_ddot');
L(s, 'sin/1', 'sin thd^2/1', ''); L(s, 'thd^2/1', 'sin thd^2/2', '');
L(s, 'sin/1', 'sin thdd/1', ''); L(s, 'theta_ddot/1', 'sin thdd/2', '');
L(s, 'cos/1', 'cos thd^2/1', ''); L(s, 'thd^2/1', 'cos thd^2/2', '');
L(s, 'x_ddot/1', 'M_tot/1', 'x_ddot');
L(s, 'cos thdd/1', 'tangencial/1', ''); L(s, 'sin thd^2/1', 'tangencial/2', '');
L(s, 'tangencial/1', 'm_b (t)/1', '');
L(s, 'M_tot/1', 'F_t/1', ''); L(s, 'm_b (t)/1', 'F_t/2', ''); L(s, 'F_d/1', 'F_t/3', 'F_d');
L(s, 'sin thdd/1', 'radial/1', ''); L(s, 'cos thd^2/1', 'radial/2', '');
L(s, 'radial/1', 'm_b (n)/1', '');
L(s, 'M_tot g/1', 'N_n/1', ''); L(s, 'm_b (n)/1', 'N_n/2', '');
L(s, 'F_t/1', 'F_t sobre N_n/1', 'F_t'); L(s, 'N_n/1', 'F_t sobre N_n/2', 'N_n');
L(s, 'F_t sobre N_n/1', 'uso_adherencia/1', 'uso');
ordenar(s);
end

%% ================= utilidades =================
function nuevo(mdl)
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); load_system(mdl);
set_param(mdl, 'Solver', 'ode23t', 'StopTime', '3', 'MaxStep', '1e-3', ...
    'RelTol', '1e-5', 'AbsTol', '1e-8', 'ReturnWorkspaceOutputs', 'on', ...
    'AlgebraicLoopMsg', 'error');
end

function s = subsis(mdl, nombre)
s = [mdl '/' nombre];
add_block('built-in/Subsystem', s);
n = numel(find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem'));
x0 = 60 + 220*mod(n-1, 4); y0 = 60 + 200*floor((n-1)/4);
set_param(s, 'Position', [x0 y0 x0+150 y0+120]);
end

function B(sys, lib, nombre, varargin)
p = [sys '/' nombre];
add_block(lib, p, varargin{:});
n = numel(find_system(sys, 'SearchDepth', 1)) - 1;
x0 = 40 + 120*mod(n, 8); y0 = 40 + 80*floor(n/8);
set_param(p, 'Position', [x0 y0 x0+60 y0+40]);
end

function L(sys, src, dst, nombre)
h = add_line(sys, src, dst, 'autorouting', 'on');
if ~isempty(nombre), set_param(h, 'Name', nombre); end
end

function h = lineade(sys, src)
i = strfind(src, '/'); i = i(end);
ph = get_param([sys '/' src(1:i-1)], 'PortHandles');
h = get_param(ph.Outport(str2double(src(i+1:end))), 'Line');
end

function registrar(mdl, src, var)
nb = ['log ' var];
B(mdl, 'simulink/Sinks/To Workspace', nb, 'VariableName', var, 'SaveFormat', 'Timeseries');
add_line(mdl, src, [nb '/1'], 'autorouting', 'on');
end

function ordenar(s)
try, Simulink.BlockDiagram.arrangeSystem(s); catch, end
end

function terminar(mdl, dirMod)
ordenar(mdl);
save_system(mdl, fullfile(dirMod, [mdl '.slx']));
close_system(mdl, 0);
end

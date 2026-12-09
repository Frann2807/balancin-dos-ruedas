% exportar_bloques_simulink.m
% Exporta a PDF el interior de cada bloque de la biblioteca lib_balancin.slx
% y el nivel superior de los modelos, para las figuras del informe.
% Salida: Imagenes/simulink/<nombre>.pdf. No modifica los modelos.
% Correr de nuevo cada vez que se reacomoden los bloques.
% Uso (desde la raiz del repo):
%   addpath('simulacion/scripts'); exportar_bloques_simulink

raiz = fileparts(fileparts(fileparts(mfilename('fullpath'))));
dir_mod = fullfile(raiz, 'simulacion', 'modelos');
dir_out = fullfile(raiz, 'Imagenes', 'simulink');
if ~exist(dir_out, 'dir'), mkdir(dir_out); end
addpath(dir_mod);
run(fullfile(raiz, 'simulacion', 'variables.m'));

lib = 'lib_balancin';
load_system(fullfile(dir_mod, [lib '.slx']));
bloques = {'Driver DRV8833', 'driver';
           'Motor CC', 'motor';
           'Caja reductora', 'caja';
           'Encoder', 'encoder';
           'Juego (backlash)', 'juego';
           'Cuerpo y ruedas', 'cuerpo_ruedas';
           'IMU MPU6050', 'imu';
           'Estimador (firmware)', 'estimador';
           'Observador de estado completo', 'observador';
           'PI de velocidad', 'pi_velocidad';
           'Control del balancin (firmware)', 'control';
           'Cuerpo y ruedas/Dinamica (matriz de masas)', 'cuerpo_dinamica';
           'Juego (backlash)/Contacto unilateral', 'juego_contacto';
           'IMU MPU6050/Fuerza especifica', 'imu_fuerza_especifica';
           'PI de velocidad/PI (firmware)', 'pi_firmware';
           'Motor CC/Friccion', 'motor_friccion';
           'Estimador (firmware)/Ciclo del estimador', 'estimador_ciclo';
           'Estimador (firmware)/Ciclo del estimador/Kalman (2 estados)', 'estimador_kalman';
           'Observador de estado completo/Ciclo del observador/Nucleo del observador', 'observador_nucleo';
           'Control del balancin (firmware)/Ciclo de control (D9)', 'control_ciclo';
           'Control del balancin (firmware)/Ciclo de control (D9)/Estimacion del estado', 'control_estimacion';
           'Control del balancin (firmware)/Ciclo de control (D9)/Ley de control', 'control_ley';
           'Control del balancin (firmware)/Ciclo de control (D9)/Ley de control/PI motor L', 'control_pi'};
for k = 1:size(bloques, 1)
    ruta = [lib '/' bloques{k, 1}];
    if getSimulinkBlockHandle(ruta) == -1
        fprintf('no existe: %s\n', ruta); continue
    end
    archivo = fullfile(dir_out, [bloques{k, 2} '.pdf']);
    try
        print(['-s' ruta], '-dpdf', archivo);
        fprintf('ok  %s -> %s\n', ruta, archivo);
    catch err
        fprintf('ERROR %s: %s\n', ruta, err.message);
    end
end

modelos = {'balancin', 'banco_motor_N20', 'banco_pi_N20'};
for k = 1:numel(modelos)
    f = fullfile(dir_mod, [modelos{k} '.slx']);
    if ~exist(f, 'file'), fprintf('no existe: %s\n', f); continue, end
    load_system(f);
    archivo = fullfile(dir_out, ['modelo_' modelos{k} '.pdf']);
    try
        print(['-s' modelos{k}], '-dpdf', archivo);
        fprintf('ok  %s -> %s\n', modelos{k}, archivo);
    catch err
        fprintf('ERROR %s: %s\n', modelos{k}, err.message);
    end
    close_system(modelos{k}, 0);
end
close_system(lib, 0);

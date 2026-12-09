function c = colores_balancin()
% COLORES_BALANCIN  Color de fondo de cada tipo de subsistema (plan v3, D0).
% Un solo lugar para cambiarlos. Paleta pastel desde el 2/12 (pedido de
% Francisco), con los mismos tonos que antes: azul, naranja, verde, magenta
% y gris. desagregar_lib pasa los colores con nombre viejos a estos.
% Valores: '[r, g, b]' entre 0 y 1 (o nombres de Simulink).
c.actuador = '[0.74, 0.86, 1.00]';   % azul pastel: driver DRV8833, motor CC
c.mecanica = '[1.00, 0.84, 0.64]';   % naranja pastel: cajas, juego, cuerpo y ruedas, carga
c.sensor   = '[0.76, 0.94, 0.76]';   % verde pastel: encoder, IMU
c.control  = '[0.96, 0.78, 0.96]';   % magenta pastel: controladores y estimadores
c.entrada  = '[0.88, 0.88, 0.88]';   % gris claro: senales medidas que entran al modelo
end

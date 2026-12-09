function [ax, az, tilt] = imu_modelo(th, thd, thdd, xdd, h, g)
% IMU_MODELO  Lo que mide el acelerometro (sin ruido), las mismas ecuaciones
% que el bloque "IMU MPU6050" de lib_balancin.slx. Fuerza especifica en el
% punto de montaje (a h del eje, sobre el eje del cuerpo), en ejes del cuerpo
% (x a lo largo del cuerpo, z al frente), en g:
%   f_x = ( x_dd sin(th) - h th_d^2 + g cos(th) )/g
%   f_z = ( x_dd cos(th) + h th_dd  - g sin(th) )/g
%   tilt = -atan2(f_z, f_x)      (lo que calcula el firmware)
% Linealizado: tilt ~ th - (x_dd + h th_dd)/g: la aceleracion del punto de
% montaje se resta del angulo.
ax = (xdd.*sin(th) - h*thd.^2 + g*cos(th))/g;
az = (xdd.*cos(th) + h*thdd - g*sin(th))/g;
tilt = -atan2(az, ax);
end

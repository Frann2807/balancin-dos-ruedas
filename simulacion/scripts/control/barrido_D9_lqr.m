%% barrido_D9_lqr.m - barrido de pesos del LQR (v_max, theta_max) en la no lineal con el juego medido (D9)
% Salida usada: simulacion/datos/D9/procesado/D9_barrido_lqr.txt (corrido el 2/12, ~6 min)
aqui = fileparts(mfilename('fullpath'));
addpath(aqui, fullfile(aqui, '..', 'validacion'));
fprintf('N vmax thmax xmax | GMb GMa MF DM | cae thmax xmax pwmmax | th_amp x_amp x_med per_th pwm_std\n');
for cfg=[20 40]
 for vm = [1.5 2.5 4]
  for thm = [2 3 5]
   cb = struct('v_max', vm, 's_max', [0.05 0.5 thm*pi/180 1.0]);
   D = disenar_D9(cfg, cb); mg = D.m_lqr_obs0;
   o = simular_D9(D, 'lqr', 'obs', struct('t_fin', 12)); m=metricas_D9(o, 6);
   fprintf('%d %.1f %d | %.2f %.2f %4.1f %4.1f | %d %5.2f %5.1f %4.0f | %5.2f %5.1f %5.1f %5.2f %5.1f\n', cfg, vm, thm, mg.gm_bajo, mg.gm_alto, mg.mf, 1e3*mg.dm, m.cae, m.th_max, m.x_max, m.pwm_max, m.th_amp, m.x_amp, m.x_med, m.per_th, m.pwm_std);
  end
 end
end

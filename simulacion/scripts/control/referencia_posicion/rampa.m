% rampa.m (3/12 noche): referencia de posicion 'irx' en simulacion. Correr en el modelo armado con el control
% como MATLAB Function (copia de simulacion/ con desagregar_lib sin el paso 'control'; ver anexo):
% la biblioteca en bloques del repositorio todavia no tiene ni fv ni la referencia. Correr desde simulacion/ de esa copia.
cd(fullfile(fileparts(mfilename('fullpath')), '..', '..', '..'));
addpath('scripts','scripts/control','scripts/validacion','scripts/sensores');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20; vpn = D.firmware.V_por_N;
config_N = 20; variables_silencio = true; run('variables.m');
KB = [-11.413 -10.423 -15.655 -1.104]*vpn; dv = drv; dv.V_bat = 8.17;
R = {}; Ts_ = [3 4 6];
for ff = [0 1 2]   % 0: x y v; 1: + inclinacion a/g; 2: + tension (fem + Coulomb) 
for T = Ts_
  cc = struct('V_bat', 8.17, 'ang_max', 30*pi/180, 'af', exp(-2*pi*35*D.Ts), 'xr_D', 0.30, 'xr_T', T, 'xr_t0', 2, 'xr_ff', ff);
  o = simular_D9(D, 'lqr', 'obs', struct('th0', 0, 't_fin', 2 + T + 6, 'drv', dv, 'K', KB, 'ctrl_cambios', cc));
  t = o.theta.t; th = o.theta.y*180/pi; x = r_w*(interp1(o.alpha.t, o.alpha.y, t, 'previous', 'extrap') + o.theta.y);
  pw = interp1(o.pwm.t, o.pwm.y(:,1), t, 'previous', 'extrap'); cae = any(o.ctrl.y(:,7) > 0);
  tau = min(max(t - 2, 0), T); xr = 0.3*(tau/T - sin(2*pi*tau/T)/(2*pi));
  fin = t > 2 + T + 3;
  fprintf('ff %d T %g s (v pico %.2f m/s): cae %d | x min %.0f mm, max %.0f mm (sobrepico %.0f mm), final %.0f mm (+-%.0f) | error de seguimiento max %.0f mm | theta pico %.1f grados | PWM pico %.0f, sat %.1f %%\n', ...
    ff, T, 0.6/T, cae, 1e3*min(x), 1e3*max(x), 1e3*(max(x)-0.3), 1e3*mean(x(fin)), 1e3*(max(x(fin))-min(x(fin)))/2, 1e3*max(abs(x - xr)), max(abs(th)), max(abs(pw)), 100*mean(abs(pw) >= 255));
  R{end+1} = struct('ff', ff, 'T', T, 't', t, 'th', th, 'x', x, 'xr', xr, 'pw', pw); %#ok<SAGROW>
end; end
save('datos/D9/procesado/rampa_R_ff.mat', 'R');

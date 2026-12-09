% rampa_fig.m (3/12 noche): referencia de posicion 'irx' en simulacion. Correr en el modelo armado con el control
% como MATLAB Function (copia de simulacion/ con desagregar_lib sin el paso 'control'; ver anexo):
% la biblioteca en bloques del repositorio todavia no tiene ni fv ni la referencia. Correr desde simulacion/ de esa copia.
cd(fullfile(fileparts(mfilename('fullpath')), '..', '..', '..'));
addpath('scripts','scripts/control','scripts/validacion','scripts/sensores');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20; vpn = D.firmware.V_por_N;
config_N = 20; variables_silencio = true; run('variables.m');
KB = [-11.413 -10.423 -15.655 -1.104]*vpn;
cas = {1.0, 8.17, 'nominal'; 0.8, 8.17, 'xr_kv x0,8 (k_e real 25 % mayor)'; 1.2, 8.17, 'xr_kv x1,2'; 1.0, 7.4, 'V_bat 7,4 V (firmware cree 8,17)'};
for i = 1:size(cas,1)
  dv = drv; dv.V_bat = cas{i,2};
  cc = struct('V_bat', 8.17, 'ang_max', 30*pi/180, 'af', exp(-2*pi*35*D.Ts), 'xr_D', 0.30, 'xr_T', 4, 'xr_t0', 2, 'xr_ff', 2, 'xr_kv', cas{i,1}*ctrl.xr_kv);
  o = simular_D9(D, 'lqr', 'obs', struct('th0', 0, 't_fin', 12, 'drv', dv, 'K', KB, 'ctrl_cambios', cc));
  t = o.theta.t; x = r_w*(interp1(o.alpha.t, o.alpha.y, t, 'previous', 'extrap') + o.theta.y); th = o.theta.y*180/pi;
  pw = interp1(o.pwm.t, o.pwm.y(:,1), t, 'previous', 'extrap');
  fprintf('ROB %-36s cae %d | x max %.0f mm (sobrepico %.0f), final %.0f | theta pico %.1f | PWM pico %.0f\n', cas{i,3}, any(o.ctrl.y(:,7)>0), 1e3*max(x), 1e3*(max(x)-0.3), 1e3*mean(x(t>9)), max(abs(th)), max(abs(pw)));
end
A = load('datos/D9/procesado/rampa_R_ff.mat');   % de rampa.m
pick = @(R, ff, T) R{cellfun(@(r) r.T == T && r.ff == ff, R)};
V = {pick(A.R, 0, 4), 'x y v (sin prealimentacion)', [0.6 0.6 0.6]; pick(A.R, 1, 4), '+ inclinacion a/g', [0.85 0.325 0.098]; pick(A.R, 2, 4), '+ inclinacion + tension (fem + Coulomb)', [0 0.447 0.741]};
f = figure('Visible', 'off', 'Position', [0 0 1000 780]);
for k = 1:3
  r = V{k,1};
  subplot(3,1,1); hold on; plot(r.t, 1e3*r.x, 'Color', V{k,3}, 'LineWidth', 1.1, 'DisplayName', V{k,2});
  subplot(3,1,2); hold on; plot(r.t, r.th, 'Color', V{k,3});
  subplot(3,1,3); hold on; plot(r.t, r.pw, 'Color', V{k,3});
end
subplot(3,1,1); plot(V{3,1}.t, 1e3*V{3,1}.xr, 'k--', 'DisplayName', 'referencia (cicloide, 4 s)'); yline(300, 'k:', 'HandleVisibility', 'off');
ylabel('x [mm]'); grid on; legend('Location', 'southeast'); title('Simulacion: avance de 30 cm en 4 s (v pico 0,15 m/s), LQR B + fv 35, observador, N = 20');
subplot(3,1,2); ylabel('\theta [grados]'); grid on;
subplot(3,1,3); ylabel('PWM'); xlabel('t [s]'); grid on; ylim([-120 120]);
exportgraphics(f, 'datos/D9/procesado/fig_C2_referencia_posicion.png', 'Resolution', 150);
exportgraphics(f, 'datos/D9/procesado/fig_C2_referencia_posicion.pdf', 'ContentType', 'vector');

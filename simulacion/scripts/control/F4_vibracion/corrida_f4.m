function m = corrida_f4(D, K, camb, etiqueta, t_fin)
if ~isfield(camb,'drv'), error('drv'); end
% Corre el intento F4 (lqr + obs) con cambios y resume la componente rapida
if nargin < 5, t_fin = 10; end
deg = pi/180;
cc = struct('V_bat', 7.97, 'rampa', 0, 'dz', 0, 'ang_max', 30*deg, 'pisat', 255, 'aw', 1, 'Kp', 0.282, 'Ki', 7.21);
if isfield(camb, 'ctrl_cambios'), for f = fieldnames(camb.ctrl_cambios)', cc.(f{1}) = camb.ctrl_cambios.(f{1}); end; end
dv = camb.drv;
c = struct('th0', -7.35*deg, 'thd0', -0.045, 't_fin', t_fin, 'drv', dv, 'K', K, 'ctrl_cambios', cc);
for f = fieldnames(camb)', if ~any(strcmp(f{1}, {'ctrl_cambios'})), c.(f{1}) = camb.(f{1}); end; end
est = 'obs'; if isfield(camb, 'est_'), est = camb.est_; c = rmfield(c, 'est_'); end
if isfield(camb, 'D_'), D = camb.D_; c = rmfield(c, 'D_'); end
tp = 'lqr'; if isfield(c, 'tipo_'), tp = c.tipo_; c = rmfield(c, 'tipo_'); end
o = simular_D9(D, tp, est, c);
tS = o.ctrl.t; cy = o.ctrl.y;
g = @(s) interp1(o.(s).t, double(o.(s).y(:,1)), tS, 'previous', 'extrap');
pw = interp1(o.pwm.t, double(o.pwm.y(:,1)), tS, 'previous', 'extrap');
th = g('theta'); 
Y = {cy(:,4)/deg, th/deg, cy(:,5), g('cuentas_L'), g('cuentas_R'), pw, cy(:,3), g('Delta_L')/deg, g('gy'), g('az'), g('theta_m_L')};
nm = {'th_obs', 'th', 'thd_obs', 'cL', 'cR', 'pwm', 'xd', 'DeltaL', 'gy', 'az', 'thmL'};
m = rapido_f4(tS, Y, nm, min(5, t_fin/2));
r = tS >= tS(end) - min(5, t_fin/2);
m.cae = o.met.cae; m.pwm_std = std(pw(r)); m.th_amp = (max(cy(r,4)) - min(cy(r,4)))/2/deg;
m.etq = etiqueta; w0 = 2*pi*m.f0; m.h_eff = 1e3*m.az(1)*9.81/(w0*m.gy(1)*deg);
fprintf('%-28s cae %d f0 %5.1f Hz | th_obs %.2f th %.2f deg | cL %.2f cR %.2f cnt | pwm %.0f (std %.0f) fase %4.0f | Delta %.2f deg | frac %.2f | th_amp %.2f | h_ef %.1f mm\n', ...
    etiqueta, m.cae, m.f0, m.th_obs(1), m.th(1), m.cL(1), m.cR(1), m.pwm(1), m.pwm_std, m.pwm(2), m.DeltaL(1), m.th_obs(3), m.th_amp, m.h_eff);
end

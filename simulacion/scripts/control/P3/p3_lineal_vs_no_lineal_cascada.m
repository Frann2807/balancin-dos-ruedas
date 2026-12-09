function p3_lineal_vs_no_lineal_cascada()
% Informe 5.1: cascada LQR + PI desde 5 grados quieto, planta lineal (D.cas.Acl,
% estado medido, sin saturar) contra no lineal (balancin.slx, observador).
% Figura: datos/D9/procesado/P3/P3_lineal_vs_no_lineal_cascada.pdf
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(raiz, 'scripts'), fullfile(raiz, 'scripts', 'control'), ...
    fullfile(raiz, 'scripts', 'validacion'), fullfile(raiz, 'scripts', 'sensores'));
dirP = fullfile(raiz, 'datos', 'D9', 'procesado', 'P3');
S = load(fullfile(raiz, 'datos', 'F3', 'diseno_F3.mat'));  D = S.DD.N20;
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));  D.signo = ctrl.signo; %#ok<NASGU>
Vb = 8.19; dv = drv; dv.V_bat = Vb; th0 = 5*pi/180; tf = 12;
% lineal
Ts = D.Ts; n = round(tf/Ts); A = D.cas.Acl;
s0 = [r_w*th0; 0; th0; 0]; xi = [s0; D.Calpha*s0; 0];
tl = (0:n-1)'*Ts; thl = zeros(n,1); xl = thl;
for k = 1:n, thl(k) = xi(3)*180/pi; xl(k) = xi(1); xi = A*xi; end
% no lineal
c = struct('th0', th0, 'thd0', 0, 't_fin', tf, 'drv', dv, 'ctrl_cambios', struct('V_bat', Vb, 'ang_max', 30*pi/180));
o = simular_D9(D, 'cas', 'obs', c);
t = o.theta.t; th = o.theta.y*180/pi;
x = o.par.r_w*(interp1(o.alpha.t, o.alpha.y, t, 'previous', 'extrap') + o.theta.y);
r = t >= 5;
fprintf('no lineal, t = 5-12 s: theta semiamp %.2f grados, x semiamp %.2f mm; lineal: |theta| final %.3g grados\n', ...
    (max(th(r)) - min(th(r)))/2, 1e3*(max(x(r)) - min(x(r)))/2, abs(thl(end)));
f = figure('Units', 'centimeters', 'Position', [2 2 16 5.5], 'Color', 'w');
subplot(1, 2, 1); plot(t, th, 'LineWidth', 1); hold on; plot(tl, thl, '--', 'LineWidth', 1.3); grid on;
xlabel('t [s]'); ylabel('\theta [°]'); legend('no lineal', 'lineal', 'Location', 'northeast');
subplot(1, 2, 2); plot(t, 1e3*x, 'LineWidth', 1); hold on; plot(tl, 1e3*xl, '--', 'LineWidth', 1.3); grid on;
xlabel('t [s]'); ylabel('x [mm]');
exportgraphics(f, fullfile(dirP, 'P3_lineal_vs_no_lineal_cascada.pdf'), 'ContentType', 'vector');
close(f);
end

%% sensibilidad_juego.m - Se ve el juego (backlash) en los ensayos al aire?
% Evidencia para la decision del 30/11: el banco usa caja RIGIDA.
% Simula las dos secuencias M3 (no usadas para ajustar) con el modelo de
% contacto que se usaba antes (dos ejes unidos por un resorte con zona
% muerta: juego, k_s, c_s) y barre el juego de 0 a 30 deg, y k_s y c_s
% de x0,01 a x100. Si el RMSE no cambia, esos parametros no se pueden
% identificar con estos datos y no hacen falta en el banco.
% Resultado del 30/11 (motor L; RMSE de la secuencia en % del rango):
%   juego 0 / 2,8 / 30 deg:  N20 0,438 / 0,440 / 0,462 ; N40 0,472 / 0,473 / 0,465
%   k_s y c_s x0,01 ... x100: cambios < 0,005 puntos
% Con la caja rigida (sin juego) el RMSE es el mismo que con juego 0.
%
% Este script reproduce el barrido del JUEGO con un modelo de contacto
% propio (ode, sin Simulink), equivalente al bloque de caja con juego que se
% uso hasta el 30/11 (git show 239182b:simulacion/modelos/lib_balancin.slx).
% Correr desde la raiz del repo:
%   addpath('simulacion/scripts/validacion'); sensibilidad_juego
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..');
dT3 = fullfile(raiz, 'datos', 'T3'); dc = fullfile(dT3, 'procesado', 'capas');
r2 = load(fullfile(dc, 'D2_resultado.mat'));
config_N = 20; variables_silencio = true; run(fullfile(raiz, 'variables.m'));
p = r2.par; p.drv = drv; Jr = rueda.J;
D = readtable(fullfile(dT3, 'T3_seq_sinetapa_d1_01.csv'));
t = D.t_s; u = D.uL; th = (D.pL - D.pL(1))*2*pi/28;
Vb = vbat_registro(fullfile(dT3, 'T3_seq_sinetapa_d1_01.csv'));
wr = velocidad_ventana(t, th);
fprintf('Secuencia sin etapa, motor L: RMSE de w en %% del rango\n');
for jg = [0 1 2.8 5 14 30]
    ths = simular_contacto(t, u, Vb, p, Jr, jg*pi/180, 2, 2e-3);
    ws = velocidad_ventana(t, ths); ok = isfinite(wr) & isfinite(ws);
    fprintf('  juego %5.1f deg: %.3f %%\n', jg, 100*sqrt(mean((wr(ok) - ws(ok)).^2))/(max(wr(ok)) - min(wr(ok))));
end

function th_m = simular_contacto(t, u, Vb, p, Jr, juego, ks, cs)
% motor (i, w_m, th_m) + rueda (w_r, th_r) unidos por resorte con zona muerta
m = p.mot; c = p.caja20; N = c.N; R = m.R_a + p.drv.R;
Jm = m.J + c.J_in;
fr = @(w, q) (q.tau_c + (q.tau_s - q.tau_c)*exp(-(w/q.w_st)^2))*tanh(w/q.w_s) + q.b*w;
f = @(tt, x) deriv(tt, x);
op = odeset('RelTol', 1e-6, 'AbsTol', 1e-9, 'MaxStep', 2e-4);
[~, X] = ode15s(f, t, zeros(5, 1), op);
th_m = X(:, 3);
    function dx = deriv(tt, x)
        k = find(t <= tt, 1, 'last'); V = max(min(u(k), 255), -255)/255*Vb;
        i = x(1); wm = x(2); thm = x(3); wr = x(4); thr = x(5);
        d = thm/N - thr; h = juego/2;
        if abs(d) > h, ts = ks*(d - sign(d)*h) + cs*(wm/N - wr); else, ts = 0; end
        dx = [(V - R*i - m.k_e*wm)/m.L_a;
              (m.k_t*i - fr(wm, m) - ts/N - fr(wm, c))/Jm;
              wm;
              ts/Jr;
              wr];
    end
end

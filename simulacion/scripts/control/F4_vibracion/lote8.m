% lote8 (solo en la copia de prueba): filtros sobre la tension pedida con el LQR v_max 1,1, en Mkc y base
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
cd(raiz); addpath('scripts','scripts/control','scripts/validacion','scripts/sensores', fileparts(mfilename('fullpath')));
config_N = 20; variables_silencio = true; run('variables.m');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20; Ts = 0.005;
Dv = disenar_D9(20, struct('v_max', 1.1)); K = Dv.K_lqr; m = Dv.m_lqr_obs0;
fprintf('LQR v_max 1,1: cruce %.1f rad/s (%.2f Hz), MF %.0f, DM %.1f ms\n', m.wc, m.wc/2/pi, m.mf, 1e3*m.dm);
dv = drv; dv.V_bat = 8.16; M = {};
b = struct('drv', dv);
kc = @(c, k, z) setfield(setfield(c, 'k_c', k), 'c_c', 2*z*sqrt(k*J_m*N^2));
mods = {kc(b, 0.2, 0.25), 'Mkc'; b, 'base'};
notch = @(f0, Q) local_notch(f0, Q, Ts);
fil = {0, [0 0 0 0 0], 'sin filtro';
       exp(-2*pi*15*Ts), [0 0 0 0 0], 'pasabajos 15 Hz';
       exp(-2*pi*25*Ts), [0 0 0 0 0], 'pasabajos 25 Hz';
       0, notch(21, 2), 'muesca 21 Hz Q 2';
       0, notch(21, 1), 'muesca 21 Hz Q 1'};
for j = 1:size(fil, 1)
    w = m.wc*Ts; z = exp(1j*w);
    H = (1 - fil{j,1})/(1 - fil{j,1}/z);
    nb = fil{j,2}; if nb(1) ~= 0, H = H*(nb(1) + nb(2)/z + nb(3)/z^2)/(1 + nb(4)/z + nb(5)/z^2); end
    fprintf('%s: en el cruce, ganancia %.3f y fase %.1f grados (MF aprox %.0f)\n', fil{j,3}, abs(H), rad2deg(angle(H)), m.mf + rad2deg(angle(H)));
    for i = 1:2
        c = mods{i,1}; c.ctrl_cambios = struct('af', fil{j,1}, 'nb', fil{j,2});
        M{end+1} = corrida_f4(D, K, c, sprintf('%s v1,1 %s', mods{i,2}, fil{j,3}));
    end
end
save(fullfile(raiz, 'datos', 'F4', 'procesado', 'F4_vibracion_lote8.mat'), 'M');

function nb = local_notch(f0, Q, Ts)
w0 = 2*pi*f0*Ts; al = sin(w0)/(2*Q); a0 = 1 + al;
nb = [1, -2*cos(w0), 1, -2*cos(w0), 1 - al]/a0;
end

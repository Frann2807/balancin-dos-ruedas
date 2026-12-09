% lote9 (copia de prueba): carga de 43 g arriba, masa puntual a h_c del eje
raiz = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
cd(raiz); addpath('scripts','scripts/control','scripts/validacion','scripts/sensores', fileparts(mfilename('fullpath')));
config_N = 20; variables_silencio = true; run('variables.m');
S = load('datos/F3/diseno_F3.mat'); D = S.DD.N20; Ts = 0.005; vpn = 1.669631;
KB = [-11.413 -10.423 -15.655 -1.104]*vpn; KC = [-10.649 -9.973 -14.78 -1.0453]*vpn;
dv = drv; dv.V_bat = 8.16; deg = pi/180; M = {};
mc = 0.043;
for hc = [0.080 0.100]
    Mp2 = M_p + mc; lp2 = (M_p*l_p + mc*hc)/Mp2;
    Jp2 = J_p + M_p*(l_p - lp2)^2 + mc*(hc - lp2)^2;
    wp0 = sqrt(M_p*g*l_p*(M_tot)/((J_p + M_p*l_p^2)*M_tot - (M_p*l_p)^2));  % aprox sin ruedas
    fprintf('h_c %.0f mm: M_p %.1f -> %.1f g, l_p %.1f -> %.1f mm, J_p %.2e -> %.2e\n', 1e3*hc, 1e3*M_p, 1e3*Mp2, 1e3*l_p, 1e3*lp2, J_p, Jp2);
    base = struct('drv', dv, 'M_tot', M_tot + mc, 'M_p', Mp2, 'l_p', lp2, 'J_p', Jp2);
    cas = {KB, exp(-2*pi*35*Ts), 'B fv35'; KC, exp(-2*pi*25*Ts), 'v1,1 fv25'; KB, 0, 'B sin filtro'};
    for j = 1:size(cas, 1)
        for th0 = [5 8]
            c = base; c.th0 = th0*deg; c.ctrl_cambios = struct('af', cas{j,2}, 'nb', [0 0 0 0 0]);
            try
                M{end+1} = corrida_f4(D, cas{j,1}, c, sprintf('carga h %.0f %s th0 %d', 1e3*hc, cas{j,3}, th0));
            catch e, fprintf('ERROR %s\n', e.message); end
        end
    end
end
save(fullfile(raiz, 'datos', 'F4', 'procesado', 'F4_vibracion_lote9.mat'), 'M');

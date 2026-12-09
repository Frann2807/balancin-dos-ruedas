%% revision_modelo.m - chequeos del modelo acoplado (revision 27/11/2026)
% 1) Modelo anterior (carrito con fuerza, sin reaccion en el cuerpo) frente
%    al modelo acoplado con el motor entre cuerpo y rueda.
% 2) Reduccion de la dinamica electrica (5 estados frente a 4).
% 3) Sensibilidad del polo inestable a J_m y J_p (provisorios).
% 4) Controlabilidad y observabilidad con los sensores reales.
% 5) Primeros numeros N = 20 frente a N = 40 (no es el estudio de T5).
% Todo sale de variables.m. Salida: texto en consola.

aqui = fileparts(mfilename('fullpath'));
cd(fullfile(aqui, '..'));
clear config_N; variables_silencio = true; variables;
fprintf('==== revision_modelo.m (N = %d) ====\n', N);

%% 1) Modelo anterior frente al acoplado
% Anterior (informe 04, variables.m de 82 g): carrito con F = tau/r_w,
% sin -tau sobre el cuerpo, ruedas como masa efectiva, sin rotores.
Mw_ef = m_w + J_w/r_w^2;
Jth = J_p + M_p*l_p^2;  Dl = Jth*(Mw_ef+M_p) - (M_p*l_p)^2;
A_old = [0 1 0 0; 0 0 -(M_p*l_p)^2*g/Dl 0; 0 0 0 1; 0 0 (Mw_ef+M_p)*M_p*g*l_p/Dl 0];
B_old_F = [0; Jth/Dl; 0; -M_p*l_p/Dl];          % por newton de F
B_old_v = B_old_F*K_tau/r_w;                     % F = K_tau v / r_w (sin fem)
fprintf('\n1) Polo inestable: anterior (mismos parametros T1) %.2f rad/s; acoplado sin fem %.2f; acoplado con fem %.2f rad/s\n', ...
    max(real(eig(A_old))), w0, max(real(eig(A_c))));
fprintf('   Efecto de cada cambio sobre w0:\n');
for caso = 1:3
    switch caso
        case 1, Ja = 0;       txt = 'sin rotores (J_alpha = 0)';
        case 2, Ja = J_alpha; txt = 'con rotores';
        case 3, Ja = J_alpha; txt = 'con rotores y fem';
    end
    a_ = M_tot + (J_w+Ja)/r_w^2; c_ = Ja/r_w; d_ = J_p + M_p*l_p^2 + Ja;
    M0_ = [a_, m_b-c_; m_b-c_, d_];
    if caso < 3, G_ = [0 0 0 0; 0 0 M_p*g*l_p 0]; else, G_ = G; end
    H_ = M0_\G_; A_ = [0 1 0 0; H_(1,:); 0 0 0 1; H_(2,:)];
    fprintf('     %-28s polos %s\n', txt, mat2str(eig(A_).',4));
end
fprintf('   Entrada (por volt): anterior B = %s ; acoplado B = %s\n', ...
    mat2str(B_old_v.',4), mat2str(B_c.',4));
fprintf('   Ganancia de la tension en thdd: anterior %.2f, acoplado %.2f rad/s2/V (cociente %.2f)\n', ...
    B_old_v(4), B_c(4), B_c(4)/B_old_v(4));
fprintf('   Freno por fem en la coordenada relativa: B_e = %.3e N m s/rad (no estaba en el modelo en fuerza)\n', B_e);

%% 2) Reduccion de la dinamica electrica
A5 = zeros(5); B5 = zeros(5,1);
Gm = [0 0 0 0; 0 0 M_p*g*l_p 0];
Hm = M0\Gm;  Hi = M0\(Ge*2*N*k_t);
A5(1,2) = 1; A5(3,4) = 1;
A5(2,1:4) = Hm(1,:); A5(4,1:4) = Hm(2,:);
A5(2,5) = Hi(1);     A5(4,5) = Hi(2);
A5(5,:) = [0, -k_e*N/(r_w*L_a), 0, k_e*N/L_a, -R_m/L_a];
B5(5) = 1/L_a;
p5 = eig(A5); [~,ie] = min(real(p5));
fprintf('\n2) Polos con L (5 estados): %s\n', mat2str(p5.',5));
fprintf('   Polos reducidos (4 estados): %s\n', mat2str(eig(A_c).',5));
fprintf('   Polo electrico %.0f rad/s (tau = %.3f ms); Ts/tau = %.1f; 2*pi/Ts = %.0f rad/s\n', ...
    real(p5(ie)), -1e3/real(p5(ie)), Ts/(-1/real(p5(ie))), 2*pi/Ts);
% Lazo cerrado discreto: mismo K_lqr aplicado a la planta de 5 estados
s5d = c2d(ss(A5,B5,eye(5),0), Ts, 'zoh');
Acl5 = s5d.A - s5d.B*[K_lqr 0];
Acl4 = A_d - B_d*K_lqr;
fprintf('   |z| lazo cerrado: 4 estados %s ; 5 estados %s\n', ...
    mat2str(sort(abs(eig(Acl4))).',4), mat2str(sort(abs(eig(Acl5))).',4));
w = logspace(0, 3.5, 400);
[m4,~] = bode(ss(A_c,B_c,[0 0 1 0],0), w); [m5,~] = bode(ss(A5,B5,[0 0 1 0 0],0), w);
err = abs(squeeze(m5)./squeeze(m4) - 1);
fprintf('   |V->theta| 5 frente a 4 estados: error max %.2f %% hasta 100 rad/s, %.2f %% hasta pi/Ts = %.0f rad/s\n', ...
    100*max(err(w<=100)), 100*max(err(w<=pi/Ts)), pi/Ts);

%% 3) Sensibilidad a los parametros provisorios
fprintf('\n3) Sensibilidad del polo inestable (con fem):\n');
fprintf('   %-10s %-10s %-10s %-12s %s\n', 'J_m', 'k_p [mm]', 'w0 [rad/s]', 'polo c/fem', 'B(4) [rad/s2/V]');
for Jm_ = [0 1e-8 2.5e-8 5.1e-8]
    for kp_ = [0.021 0.030 0.039]
        Ja = 2*Jm_*N^2; Jp_ = M_p*kp_^2;
        a_ = M_tot + (J_w+Ja)/r_w^2; c_ = Ja/r_w; d_ = Jp_ + M_p*l_p^2 + Ja;
        M0_ = [a_, m_b-c_; m_b-c_, d_];
        H_ = M0_\G; A_ = [0 1 0 0; H_(1,:); 0 0 0 1; H_(2,:)];
        w0_ = sqrt(M_p*g*l_p*a_/(a_*d_-(m_b-c_)^2));
        b_ = M0_\(Ge*K_tau);
        fprintf('   %-10.2g %-10.0f %-10.2f %-12.2f %.1f\n', Jm_, 1e3*kp_, w0_, max(real(eig(A_))), b_(2));
    end
end

%% 4) Controlabilidad y observabilidad
fprintf('\n4) rank(ctrb) = %d de 4 (entrada: tension)\n', rank(ctrb(A_c,B_c)));
% Salidas posibles (linealizadas):
%  encoder: alpha = x/r_w - theta ; giroscopo: thd ;
%  acelerometro (eje x del cuerpo): f_bx = xdd + h thdd - g theta
C_enc  = [1/r_w 0 -1 0];
C_gyro = [0 0 0 1];
Cacc   = [0 0 -g 0] + [A_c(2,:) + h_imu*A_c(4,:)];  Dacc = B_c(2) + h_imu*B_c(4);
casos = {'solo giroscopo', C_gyro; 'giroscopo + acelerometro', [C_gyro; Cacc]; ...
         'encoder', C_enc; 'encoder + giroscopo', [C_enc; C_gyro]; ...
         'encoder + giroscopo + acelerometro', [C_enc; C_gyro; Cacc]};
for k = 1:size(casos,1)
    O = obsv(A_c, casos{k,2});
    fprintf('   %-36s rank(obsv) = %d de 4 (cond %.1e)\n', casos{k,1}, rank(O), cond(O));
end
fprintf('   Termino directo del acelerometro D = %.3f m/s2/V (la tension aparece en la medicion)\n', Dacc);

%% 5) N = 20 frente a N = 40 (primeros numeros, parametros [PROV])
fprintf('\n5) Comparacion preliminar (J_p provisorio, J_m del escalon viejo):\n');
fprintf('   %-4s %-9s %-10s %-10s %-11s %-12s %-12s\n','N','w0','polo+fem','F_bloq[N]','v_max[m/s]','res.enc[mm]','J_alpha/m_d');
for Nn = [20 40]
    clear K_lqr; config_N = Nn; variables;
    Fb = K_tau*V_bat/r_w;                % fuerza de bloqueo en el piso (2 motores)
    vmax = V_bat/(k_e*N)*r_w;            % velocidad de vacio en el piso
    res = q_enc/N*r_w*1e3;               % resolucion del encoder en el piso
    fprintf('   %-4d %-9.2f %-10.2f %-10.2f %-11.2f %-12.3f %-12.2f\n', Nn, w0, ...
        max(real(eig(A_c))), Fb, vmax, res, J_alpha/m_d);
    fprintf('        adherencia: mu*M*g = %.2f N\n', mu*M_tot*g);
end

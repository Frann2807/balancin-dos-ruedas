%% variables.m - UNICO origen de parametros del balancin (revision 27/11/2026)
%
% Uso:
%   run('variables.m')                  -> configuracion con etapa 1:2 (N = 40)
%   config_N = 20; run('variables.m')   -> configuracion sin etapa (N = 20)
%
% Marcas en los comentarios:
%   [T1]   medido el 27/11 (simulacion/datos/T1, t1_procesar.m)
%   [PROV] provisorio: falta el ensayo; NO usar como resultado
%   [VIEJO] medido antes de T1 sobre el motor; no depende de la masa del
%           robot, pero no se revalido (T3)
%
% La version anterior (robot de 82 g, entrada en fuerza) queda en git:
%   git show a48be2c:simulacion/variables.m
% Los scripts viejos de simulacion/scripts usan esos nombres (A, B, K,
% M_w efectiva) y no se actualizaron: no son evidencia hasta T4.

if ~exist('config_N','var'), config_N = 40; end
g = 9.81;                 % [m/s2]

%% 1) Geometria y masas [T1]
switch config_N
    case 40   % caja 1:20 + etapa impresa 1:2
        N      = 40;
        M_tot  = 0.1182;  % [kg] robot completo (con bateria)
        m_w    = 0.0224;  % [kg] dos ruedas (cada una con su engranaje grande)
        ell    = 0.03282; % [m]  eje - CM del robot completo (filo)
        r_w    = 0.0172;  % [m]  radio de rueda (calibre; el rodado da +0,6 %)
        h_imu  = 0.0754;  % [m]  eje - IMU, medido sobre el eje del cuerpo
        d_w    = 0.1323;  % [m]  distancia entre ruedas
        kappa  = 0.28;    % [-]  J_rueda/(m_rueda r_w^2), ensayo F (+-0,04)
    case 20   % rueda directa sobre la caja 1:20
        N      = 20;
        M_tot  = 0.084;
        m_w    = 0.012;
        ell    = 0.02848;
        r_w    = 0.01651;
        h_imu  = 0.0566;
        d_w    = 0.1132;
        kappa  = 0.72;    % (+-0,06)
    otherwise
        error('config_N tiene que ser 20 o 40');
end
m_bat = 0.0158;           % [kg] bateria 2S [T1]
M_p   = M_tot - m_w;      % [kg] cuerpo (todo lo que gira con el pitch)
l_p   = M_tot*ell/M_p;    % [m]  eje - CM del cuerpo: las ruedas tienen su
                          % CM sobre el eje, M_tot*ell = M_p*l_p
                          % (N = 40: 40,5 mm, coincide con T1)

% Inercia de pitch del cuerpo respecto de SU CM.
% [T1] Ensayo D (30/11): robot colgado del eje, periodo de pequenas
% oscilaciones (t1_resultados.m). El apoyo no es un pivote ideal: el periodo
% depende de la amplitud (1-2 %) y dos apoyos distintos (agujero y canto)
% no coinciden con el modelo de rodadura. Se adopta el centro del rango de
% modelos (pivote ideal ... rodadura) con u = semiancho/sqrt(3).
switch config_N
    case 40, J_p = 1.01e-4;  u_J_p = 0.07e-4;  % [kg m2] rango 8,9e-5 .. 1,14e-4
    case 20, J_p = 6.9e-5;   u_J_p = 0.2e-5;   % [kg m2] rango 6,6e-5 .. 7,2e-5 (colgado sin ruedas)
end
k_p = sqrt(J_p/M_p);      % [m] radio de giro (32,5 mm con etapa; 30,7 mm sin etapa)

% Ruedas (las dos juntas)
J_w = 2*kappa*(m_w/2)*r_w^2;   % [kg m2] inercia de giro de las dos ruedas
% Rumbo (yaw): inercia del robot COMPLETO alrededor de la vertical por su
% centro, medida con pendulo bifilar (T1, 6/12; datos/T1/bifilar_Jz_2026-12-06.csv):
% L = 0,54 m, 2b = 61 mm, m = 84 g, T = 1,533 +- 0,044 s (3 tandas de 20),
% J_z = m g b^2 T^2/(4 pi^2 L) = 8,45e-5 kg m2 +- 6,7 %. Las ruedas estaban
% frenadas y giraban con el robot: J_z ya incluye su masa a d_w/2. En el
% modelo se suma aparte solo el giro propio de las ruedas al rodar (J_w k^2).
% Medido con la configuracion N = 20; con N = 40 no se midio.
J_z = 8.45e-5;   % [kg m2]

%% 2) Motor CC (cada motor; constantes en el eje del motor) [VIEJO]
R_a      = 10.5;     % [ohm] multimetro (hoja de datos: 8,96)
L_a      = 2.5e-3;   % [H]   LCR con el encoder desmontado
k_t      = 0.00288;  % [N m/A] ajuste al punto de bloqueo (a traves de la caja)
% k_e, J_m y tau_c ya NO se definen aca (D7, 1/12): el unico valor es el
% identificado por capas (seccion 2b: mot.k_e, mot.J, mot.tau_c, caja20.J_in).
% Los nombres sueltos k_e, J_m y tau_c se derivan de esos structs en la
% seccion 3. Valores viejos (no usar): k_e 3,66e-3 (generador), J_m 3,23e-8
% (T_m de M9), tau_c 6,2e-5 (V0 de las rampas).
% k_t ~= k_e: en SI deberian ser iguales. La diferencia (20 %) sigue abierta
% (G0); k_e es un valor EFECTIVO que incluye la ganancia del driver.
R_driver = 0.72;     % [ohm] DRV8833, R_DS(on) alta + baja (hoja de datos)
R_batt   = 0.43;     % [ohm] caida de tension medida
R_m      = R_a + R_driver + R_batt;   % [ohm] 11,65 (firmware usa 12,42: AVISO)
V_bat    = 8.4;      % [V] 2S cargada (descargada ~6,0 V)

% Inercia del rotor y friccion: seccion 2b (D1-D3). El informe anterior
% decia que la inercia del rotor era "despreciable"; con N^2 = 1600 NO lo es
% (ver J_alpha en la seccion 3).
b_m      = 0;        % [N m s/rad] viscoso en el eje del motor (D1: no separable de k_e)

%% 2b) Accionamiento por capas (plan v3, D1-D5; banco_motor_N*.slx)
% Cadena (un motor):  PWM -> drv -> mot -> caja20 -> [etapa] -> rueda; enc
% en el eje del motor. Cada capa tiene sus parametros; se identifican por
% diferencia: M9 (motor sin caja 1:20) -> mot; sin etapa - M9 -> caja20;
% con etapa - sin etapa -> etapa.
% Valores del 30/11 [T3] (decaimiento lento, ruedas en el aire). Primera
% separacion por capas, sin ajuste fino todavia (eso es D1-D3):
%  - M9 (motor sin caja): T_m = 35,7 ms -> J del rotor; V0 = 0,25 V.
%  - Sin etapa: V0 igual (0,25-0,27 V) -> la caja 1:20 casi no agrega
%    friccion; T_m 39,3-40,3 ms = rotor + rueda/N^2 (la caja agrega ~0).
%  - Con etapa: V0 igual -> la etapa no agrega friccion medible en vacio.
%  - Juego (M4, ruedas bloqueadas, t3_juego.py corregido): 1:20 sola
%    2,7-2,9 deg a la salida; con etapa 3,9 deg (L) y 15,6 deg (R) a la rueda.
drv.V_bat = 7.61;        % [V] bateria al empezar los ensayos del 30/11 (7,45 V al terminar;
                         % por registro: simulacion/datos/T3/T3_vbat.csv) [T3]
drv.R     = R_driver + R_batt;   % [ohm] en serie con el motor (decaimiento lento)
drv.pwm_max = 255;       % PWM de 8 bits: V = PWM/255 * V_bat

mot.R_a  = R_a;          % [ohm]
mot.L_a  = L_a;          % [H]
mot.k_e  = 3.607e-3;     % [V s/rad] [D1] k_e EFECTIVO (incluye la ganancia del driver): lsqnonlin
                         % sobre los 20 escalones de M9 con V_bat por registro (antes 3,66e-3)
mot.k_t  = k_t;          % [N m/A]
mot.J    = 3.086e-8;     % [kg m2] [D1] rotor, lsqnonlin (antes 3,23e-8 por T_m); referido a R y k_t de arriba
mot.tau_c = 5.75e-5;     % [N m]  [D1] Coulomb del motor, lsqnonlin (antes 6,2e-5)
mot.tau_s = 1.325e-4;    % [N m]  [D1] friccion estatica: k_t V_arr/R con V_arr = 0,536 V (rampas M2 de M9)
mot.w_st = 10;           % [rad/s] [D1, supuesto] decaimiento de Stribeck; no se resuelve con 28 cuentas/vuelta
mot.b    = 0;            % [N m s/rad] [D1] no separable de k_e (frenan igual); queda dentro de k_e
mot.w_s  = 1;            % [rad/s] suavizado de sign(w) ~ tanh(w/w_s); 1 y no 5: con 5 la tanh
                         % anula la friccion estatica antes de que decaiga (D1, 30/11)

% Cajas RIGIDAS en el banco (30/11): friccion referida a su eje de ENTRADA. El
% juego (backlash) es un dato MEDIDO que el banco no usa (con la rueda en el
% aire no se ve: validacion/sensibilidad_juego.m); queda para el balancin (D7).
caja20.N = 20;
caja20.tau_c = 2.4e-6;   % [N m] [D2] Coulomb de la caja, referida al eje del motor (4 % de la del motor):
                         % lsqnonlin sobre M1 sin etapa = 2,36e-6; control: la V0 de las rampas sube
                         % ~0,016 V con la caja -> k_t dV0/R = 4e-6
caja20.tau_s = caja20.tau_c; caja20.w_st = 50;   % sin Stribeck propio (no medible)
caja20.b = 0;            % [D2] lsqnonlin -> 0
caja20.w_s = 1;
caja20.J_in  = 1.11e-9;  % [kg m2] [D2] engranajes de la caja referidos al eje del MOTOR (3,6 % del rotor),
                         % por cociente de T_m (39,0 medido / 37,7 simulado sin ella); D3 la confirma
caja20.juego = 2.8*pi/180;  % [rad] juego total a la SALIDA (M4 sin etapa, 16 inversiones:
                         % L 2,70, R 2,87 deg; t3_juego.py corregido el 30/11) [T3]
                         % (el 4,5 deg anterior salia de un error de signo del script)

etapa.N = 2;  etapa.tau_c = 0; etapa.tau_s = 0; etapa.w_st = 50;   % [D3] friccion no medible (lsqnonlin -> 0)
etapa.b = 0;  etapa.w_s = 1;
etapa.J_in = 0;          % [kg m2] [D3] pinon en el eje intermedio: no medible (con D1 y D2 el T_m con etapa
                         % ya coincide: 36,3 simulado / 36,0 medido)
etapa.juego = 2.5*pi/180;  % [rad] juego que AGREGA la etapa, a la rueda, lado L:
                         % total 3,9 deg (M4 con etapa) - 2,8/2 de la 1:20; lado R: 15,6 - 1,4 = 14,1 deg [T3]

rueda.J = kappa*(m_w/2)*r_w^2;   % [kg m2] una rueda (con su engranaje grande si N = 40)
enc.cuentas_rev = 4*7;   % cuentas por vuelta del motor (7 pulsos, cuadratura 4x)
                         % [D4] floor(theta_m/q) leido una vez por ciclo del lazo; velocidad =
                         % diferencia de cuentas / Ts (balancin.ino; validacion/velocidad_firmware.m)

% Carga en la rueda [D5] (anexo). Rigida: la inercia de la
% carga se suma a la de la rueda y se refleja al motor (J/N^2); los pares
% externos entran por el puerto tau_carga de la rueda.
%  - rueda en el aire (ensayos T3, M8): carga.J = 0
%  - carrito (robot andando sobre el piso con un tercer apoyo, sin caer): la
%    masa del robot se traslada con v = r_w omega_rueda; cada motor lleva la
%    mitad: (1/2)(M/2) v^2 = (1/2) J omega^2 -> J = M r_w^2/2 por motor.
%    Sin validar: M5 (patin) esta postergado; el roce del patin y la
%    rodadura no se midieron (carga.tau = 0).
%  - balancin (D7): el par del cuerpo entra por carga.tau (puerto).
carga.J_carrito = M_tot*r_w^2/2;  % [kg m2] por motor, a la rueda (N40: 1,75e-5; N20: 1,14e-5)
carga.J   = 0;           % [kg m2] carga activa en los bancos (0 = rueda en el aire)
carga.tau = 0;           % [N m]  par externo constante en la rueda (puerto para D7)

% PI de velocidad de rueda, uno por motor [D6] (anexo;
% scripts/control/disenar_D6_pi.m). Discreto al Ts del firmware, integral por
% Euler, saturacion de PWM y anti-windup por integracion condicional.
% Cancelacion: Ti = Kp/Ki = T_m con la rueda en el aire; Kp fija tau_d = 10 ms
% (el menor tau_d con margen de fase >= 60 deg y de ganancia >= 10 dB, en el
% aire y con el carrito; ruido de una cuenta <= 10 % del PWM). SIN VALIDAR (M8).
pi_vel.Ts = 0.005;       % [s] periodo del lazo del firmware (Ts = 5 ms)
pi_vel.V_bat = drv.V_bat;   % [V] vBat del firmware (se carga la bateria medida antes del ensayo)
switch config_N
    case 20, pi_vel.Kp = 0.282;  pi_vel.Ki = 7.21;   % [V/(rad/s)], [V/rad]; Ti = 39 ms
    case 40, pi_vel.Kp = 0.527;  pi_vel.Ki = 14.4;   % Ti = 37 ms
end

%% 3) Parametros derivados del modelo acoplado
% Coordenadas: x (eje), theta (pitch, 0 vertical, + hacia +x),
% alpha = x/r_w - theta (giro de la rueda RELATIVO al cuerpo, lo que ve
% el motor y el encoder). Ver anexo, sec. 1.
% Unico origen: seccion 2b (D1-D3). Nombres sueltos para el modelo lineal:
k_e   = mot.k_e;                    % [V s/rad] efectivo (incluye el driver) [D1]
tau_c = mot.tau_c + caja20.tau_c;   % [N m] Coulomb al eje del motor, motor + caja [D1, D2]
J_m   = mot.J + caja20.J_in;        % [kg m2] rotor + engranajes de la caja, al eje del motor [D1, D2]
if N == 40, J_m = J_m + etapa.J_in/caja20.N^2; end   % (etapa.J_in = 0 [D3])
J_alpha = 2*J_m*N^2;              % [kg m2] rotores reflejados a la rueda

% Balancin no lineal (balancin.slx, D7; anexo)
juego_L = caja20.juego; juego_R = caja20.juego;   % [rad] juego total a la rueda (M4)
if N == 40
    juego_L = 3.9*pi/180;  juego_R = 15.6*pi/180; % [T3] M4 con etapa (L 3,89, R 15,57 deg)
    etapa_bal = etapa;  kappa_bal = 1;            % el par externo de la etapa invierte el
else                                              % sentido: kappa = +1 con etapa, -1 sin
    etapa_bal = etapa;  etapa_bal.N = 1;  etapa_bal.J_in = 0;   % etapa puenteada
    kappa_bal = -1;
end
J_extra_bal = caja20.J_in + etapa_bal.J_in/caja20.N^2;   % [kg m2] al eje del motor (la rueda va aparte)
rho_bal = 1;       % sentido fisico del rotor respecto de alpha: no se midio directamente;
                   % M6 lo decide (+1: RMSE 4,5 %; -1: 21,9 %), ver D7_balancin.md
k_c = 50;          % [N m/rad] contacto del juego: NUMERICO (rigido), no del robot
c_c = 2*sqrt(k_c*J_m*N^2);   % [N m s/rad] critico respecto de un rotor reflejado (sin rebote)
R_ext_bal = drv.R; % [ohm] decaimiento lento (PWM 0 = freno); rueda libre: 1e3 (i ~ 0)
apoyo = 1;  b_piv = 0;   % 1 piso, 0 colgado del eje; viscoso del eje colgado
th0 = 0; thd0 = 0; alpha0 = 0;
m_a  = M_tot + (J_w + J_alpha)/r_w^2;   % [kg]    M11
m_b  = M_p*l_p;                         % [kg m]  acople por cos(theta)
m_c  = J_alpha/r_w;                     % [kg m]  acople por el rotor
m_d  = J_p + M_p*l_p^2 + J_alpha;       % [kg m2] M22
K_tau = 2*N*k_t/R_m;                    % [N m/V] torque en la rueda por volt
B_e   = 2*N^2*(k_t*k_e/R_m + b_m);      % [N m s/rad] freno por fem (+ viscoso)
tau_el = L_a/R_m;                       % [s] constante electrica (~0,21 ms)

%% 4) Modelo linealizado (motor reducido: i = (v - k_e N alpha_dot)/R_m)
% M0*[xdd; thdd] = G*[x; xd; th; thd] + [1/r_w; -1]*(K_tau v) + [1; l_p] F_d
M0 = [m_a, m_b - m_c; m_b - m_c, m_d];
Ge = [1/r_w; -1];                       % donde entra el torque relativo
G  = [0, -B_e/r_w^2, 0,          B_e/r_w;
      0,  B_e/r_w,   M_p*g*l_p, -B_e    ];
H  = M0\G;
A_c  = [0 1 0 0; H(1,:); 0 0 0 1; H(2,:)];
bu   = M0\(Ge*K_tau);
bd   = M0\[1; l_p];
B_c  = [0; bu(1); 0; bu(2)];            % entrada: tension v [V]
Bd_c = [0; bd(1); 0; bd(2)];            % entrada: fuerza F_d en el CM [N]
w0   = sqrt(M_p*g*l_p*m_a/(m_a*m_d - (m_b-m_c)^2));  % polo inestable sin fem

%% 5) Sensores y estimador (firmware/balancin/balancin.ino)
Ts      = 0.005;     % [s] periodo del lazo
ENC_CPR = 7;         % pulsos por vuelta del motor, x4 en cuadratura
q_enc   = 2*pi/(4*ENC_CPR);   % [rad] resolucion del eje del motor
% Ruido de hoja de datos MPU-6050, DLPF de 256 Hz (ancho de banda ~260 Hz)
BW_imu   = 260;                           % [Hz]
sig_acc  = 400e-6*g*sqrt(BW_imu);         % [m/s2] 400 ug/sqrt(Hz)
sig_gyro = 0.005*pi/180*sqrt(BW_imu);     % [rad/s] 0,005 dps/sqrt(Hz)
bias_gyro = 0.5*pi/180;                   % [rad/s] bias residual supuesto
usar_ruido = 1;                           % 1 = ruido activo
% Kalman de 2 estados (theta, bias) del firmware; valores por defecto
qang = 0.01; qbias = 0.003; rk = 5;
% Covarianza del Kalman en regimen (el firmware lo corre siempre, tambien
% antes de armar): se itera la recursion del firmware hasta converger.
P_inf = [1 0; 0 1];
for it_ = 1:20000
    P00 = P_inf(1,1) + Ts*(Ts*P_inf(2,2) - 2*P_inf(1,2) + qang);
    P01 = P_inf(1,2) - Ts*P_inf(2,2);  P11 = P_inf(2,2) + qbias*Ts;
    S_ = P00 + rk;  K0_ = P00/S_;  K1_ = P01/S_;
    P_inf = [P00 - K0_*P00, P01 - K0_*P01; P01 - K0_*P01, P11 - K1_*P01];
end
K_kal = [K0_; K1_];      % ganancia de Kalman en regimen [theta; bias]
clear P00 P01 P11 S_ K0_ K1_ it_
% Compensacion de la aceleracion del firmware: theta_acc + xdd_est/g
comp_acel  = 1;      % 1 = activa (como el firmware con comp = 1)
alfa_xdd   = 0.3;    % suavizado de xdd_est (firmware)
% Velocidad lineal desde el encoder: x = r_w (alpha + theta).
% El firmware usa x = r_w alpha (omite theta). 1 = correcto, 0 = firmware.
enc_suma_theta = 1;

%% 5b) IMU y estimador medidos (D8; anexo)
% Reemplaza a la seccion 5 en balancin.slx (bloques "IMU MPU6050" y
% "Estimador (firmware)"). La seccion 5 queda para los scripts viejos.
% Configuracion del MPU-6050 en balancin.ino (mpuIniciar): DLPF_CFG = 0
% (acel 260 Hz, giro 256 Hz), giro +-1000 dps (32,8 LSB/dps), acel +-4 g
% (8192 LSB/g). Montaje: x a lo largo del cuerpo (eje -> IMU), z al frente;
% theta_acc = -atan2(a_z, a_x); el giro del pitch es g_y.
imu.h       = h_imu;            % [m]   eje - IMU, sobre el eje del cuerpo [T1]
imu.Ts      = 0.005;            % [s]   periodo de lectura (= Ts del lazo; M7: 2 ms, M6: 4 ms)
imu.lsb_g   = 1/32.8;           % [dps] resolucion del giro
imu.lsb_a   = 1/8192;           % [g]   resolucion del acel
imu.sat_g   = 32767/32.8;       % [dps] saturacion (+-1000 dps)
imu.sat_a   = 32767/8192;       % [g]   saturacion (+-4 g)
imu.tau_f   = 1/(2*pi*256);     % [s]   DLPF como primer orden (0,62 ms; la hoja da 0,98 ms de retardo en el giro)
imu.sig_g   = 0.00154;          % [rad/s] ruido del giro, sigma por muestra [T1, ensayo E; M8 en reposo: 0,0017-0,0022]
imu.sig_a   = 400e-6*sqrt(260); % [g]   ruido del acel por eje (hoja: 400 ug/sqrt(Hz), 6,4 mg). El ensayo E
                                %       NO lo midio: Test09 leia la temperatura como a_z (D8). Los registros
                                %       de balancin.ino lo acotan (<= 0,4 deg, cuantizacion del registro)
imu.b_g     = 1.29;             % [dps] sesgo crudo del giro [T1, ensayo E]
imu.b_res   = 0;                % [dps] sesgo que queda despues de la calibracion del arranque (1000 muestras
                                %       quieto: ~0; calibrado en la mano, ensayo E colgado: -3,2 dps)
imu.ruido   = 1;                % 1 = ruido activo
imu.semilla = 1;                % semilla del ruido (giro, a_x, a_z: semilla, +1, +2)
% Estimador del firmware (TaskControl): filtro 0 = Kalman, 2 = complementario.
% rk: el firmware arranca con 5, pero el robot tenia guardado el perfil 2
% (rk = 0,2): M6 y M7 lo confirman (D7, D8).
kal.filtro  = 0;
kal.qang    = 0.01;  kal.qbias = 0.003;  kal.rk = 0.2;
kal.alphaF  = 0.98;             % complementario (peso del giro)
kal.comp    = 1;                % compensacion theta_acc + xdd_est/g con los encoders (default del firmware)
kal.invAng  = 1;  kal.invGiro = 1;  kal.trim = 0;
kal.offTilt = 0;                % [rad] cero de montaje (en la simulacion la IMU esta alineada)
kal.ang0    = 0;  kal.bias0 = 0;   % estado inicial del Kalman [rad], [rad/s]
kal.dir     = kappa_bal;        % dirL = dirR del firmware: cuentas + = rueda adelante. La etapa invierte
                                % el sentido: +1 con etapa, -1 sin ella (aplicarConfig NO lo cambia: F3)

%% 6) Control: LQR discreto [PROV, pesos de Bryson; se fijan en T5]
sysc = ss(A_c, B_c, eye(4), 0);
sysd = c2d(sysc, Ts, 'zoh');
A_d = sysd.A;  B_d = sysd.B;
x_max = 0.10; v_max = 0.5; th_max = 5*pi/180; thd_max = 2; u_max = 6;
Q_lqr = diag(1./[x_max v_max th_max thd_max].^2);
R_lqr = 1/u_max^2;
K_lqr = dlqr(A_d, B_d, Q_lqr, R_lqr);   % v = -K_lqr*[x; xd; th; thd]
V_sat = V_bat;                          % saturacion de la tension

%% 7) Simulacion
usar_friccion = 0;   % 1 = Coulomb en la caja (apagado para comparar con el lineal)
th0  = 5*pi/180;     % [rad] angulo inicial
F_emp = 0; t_emp = 1; dt_emp = 0.05;   % empujon en el CM [N], inicio, duracion
mu    = 1.38;        % adherencia goma-piso (ensayo viejo de rampa) [VIEJO]

%% 8) Control del balancin [D9, PROVISORIO hasta G0] (anexo)
% Diseno: scripts/control/disenar_D9.m (LQR directo, PD de angulo + PD de
% posicion, cascada sobre el PI de D6). Las ganancias NO se guardan aca: se
% calculan con estos criterios (un solo origen).
D9.Ts     = 0.005;                    % [s] periodo del lazo del firmware
% LQR, pesos de Bryson: lo maximo aceptable de cada estado y de la tension
D9.s_max  = [0.05, 0.5, 3*pi/180, 1.0];   % [m, m/s, rad, rad/s] x, x_d, theta, theta_d
D9.v_max  = 1.5;                      % [V] tension media (un quinto de V_bat): barrido 1,5-4 V con juego, el ciclo
                                      % limite casi no cambia y la ondulacion del PWM y los margenes mejoran con menos
D9.r_max  = 20;                       % [rad/s] referencia de rueda (solo para el punto de partida de la cascada)
D9.x0_cost = [0.02, 0.05, 5*pi/180, 0.5]; % condiciones iniciales tipicas para el costo de la cascada
% PD de angulo + PD de posicion: cruce y margen de fase de cada lazo
D9.pd.wc_in  = 50;  D9.pd.mf_in  = 60;    % [rad/s], [grados] lazo de angulo (~5 veces el polo inestable)
D9.pd.wc_out = 2;   D9.pd.mf_out = 30;    % lazo de posicion (debajo del cero de fase no minima ~11 rad/s)
D9.th0    = 5*pi/180;                 % [rad] angulo inicial de la prueba de recuperacion
D9.t_lin  = 6;
D9.sig_a  = 0.0050;                  % [g] ruido del acel por eje en D9: ensayo E2 (2/12, balancin.ino,
                                      % robot parado: sigma del angulo 0,27-0,31 grados; T1/procesado_E2_resumen.csv)                        % [s] respuesta lineal
% Controlador en balancin.slx (bloque "Control del balancin (firmware)").
% modo 0 = apagado (D7, D8: lazo abierto con ent_pwm), 1 = directo (tension
% v = -K s), 2 = cascada (r = -K s al PI de velocidad de cada motor).
% est 0 = estimacion como el firmware hoy (Kalman de 2 estados del bloque
% "Estimador (firmware)"; x y x_d de los encoders), 1 = observador de D8.
ctrl.modo = 0;  ctrl.K = zeros(1, 4);  ctrl.est = 0;
ctrl.x_fw = 1;          % 1: x = r_w alpha (como el firmware, omite theta); 0: x = r_w (alpha + theta)
ctrl.signo = kappa_bal; % sentido cuentas/PWM respecto de alpha
ctrl.V_bat = drv.V_bat; % vBat cargada en el firmware (puede diferir de la real: drv.V_bat)
ctrl.Kp = pi_vel.Kp;  ctrl.Ki = pi_vel.Ki;  ctrl.pisat = 255;  ctrl.aw = 1;
ctrl.N = N;  ctrl.r_w = r_w;  ctrl.q = 2*pi/(enc.cuentas_rev*N);   % [rad] una cuenta, a la rueda
ctrl.rampa = 0;         % [s] arranque suave (el firmware usa 0,3 s); 0 = sin rampa
ctrl.ang_max = 60*pi/180;   % freno si |theta estimado| > ang_max (firmware: angMax)
ctrl.offTilt = 0;
ctrl.dz = 0;            % [V] compensacion de zona muerta (firmware: dzpos/dzneg o pidz); D2: V0 ~ 0,27 V
ctrl.th_ini = 0;        % [rad] angulo con que arranca el observador (corre desde antes de armar)
ctrl.af = 0;            % pasabajos de v en el modo directo: af = exp(-2 pi fv Ts) (firmware: 'fv', modo 0); 0 = apagado
ctrl.r_acc_max = 100;   % [rad/s de rueda] saturacion de la consigna integrada del modo 3 (PD en aceleracion); a 8,2 V la rueda llega a ~114 rad/s
ctrl.xr_D = 0;  ctrl.xr_T = 4;  ctrl.xr_t0 = 1;  ctrl.xr_ff = 0;  ctrl.xr_kv = mot.k_e*N/r_w;  ctrl.xr_v0 = 0.25;   % xr_ff = 1: agrega theta_r = a/g; 2: ademas la tension fem (xr_kv [V por m/s]) + Coulomb (xr_v0 [V]); referencia de posicion: avance [m], duracion [s], inicio [s] (firmware: 'irx'); xr_D = 0 apagada
ctrl.kpYawW = 0;  ctrl.kiYawW = 0;  ctrl.dWMax = 15;  ctrl.dw = d_w;   % yaw en la cascada (F4, 5/12; firmware kpyaww, kiyaww): dW = Kp e + Ki int(e) + d_w psi_r_d/r_w [rad/s de rueda], saturado a +-dWMax; Kp = Ki = 0: apagado (firmware: 34 y 34)
ctrl.yr_D = 0;  ctrl.yr_T = 1;  ctrl.yr_t0 = 0;   % referencia de giro (firmware: girar): psi_r cicloidal de 0 a yr_D [rad] en yr_T = 2|yr_D|/girov [s] desde yr_t0 [s]; yr_D = 0: sin giro
ctrl.obs = struct('Ad', zeros(5), 'Bd', zeros(5,1), 'C', zeros(2,5), 'D', zeros(2,1), 'M', zeros(5,2));
ent_emp = [0 0; 1 0];   % [s, N] empujon: fuerza horizontal en el CM (From Workspace)

if ~exist('variables_silencio','var') || ~variables_silencio
    fprintf('variables.m: N = %d, M = %.1f g, M_p = %.1f g, l_p = %.2f mm, J_p = %.2e [T1]\n', ...
        N, 1e3*M_tot, 1e3*M_p, 1e3*l_p, J_p);
    fprintf('  J_w = %.2e, J_alpha = %.2e kg m2 (rotores reflejados), tau_el = %.3f ms\n', ...
        J_w, J_alpha, 1e3*tau_el);
    fprintf('  w0 = %.2f rad/s; polos lazo abierto: %s\n', w0, mat2str(eig(A_c).',4));
    fprintf('  K_lqr = %s; polos lazo cerrado (s): %s\n', mat2str(K_lqr,4), ...
        mat2str(log(eig(A_d-B_d*K_lqr)).'/Ts,4));
end

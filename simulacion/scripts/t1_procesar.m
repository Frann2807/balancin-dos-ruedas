function R = t1_procesar(arch, salida)
% T1_PROCESAR  Mediciones de T1 (masas, geometria, CM, pendulo fisico, IMU)
% con su incertidumbre.
%
%   R = t1_procesar(arch)          calcula y muestra la tabla de resultados
%   R = t1_procesar(arch, salida)  ademas la guarda en el CSV 'salida'
%
% arch: struct con la ruta de cada CSV (todos los campos son opcionales;
% lo que falta se saltea):
%   .masas       componente,repeticion,valor_g,resolucion_g,instrumento,nota
%                componente: total | rueda_1 | rueda_2 | ruedas_juntas |
%                            bateria | sin_ruedas
%   .geometria   magnitud,repeticion,valor_mm,resolucion_mm,vueltas,instrumento,nota
%                magnitud: rodado (distancia recorrida en 'vueltas' vueltas)
%                          | diametro_rueda | h_imu | d_w
%                Opcionales (se guardan, no se procesan aun): rueda_d_goma_int,
%                rueda_d_cubo, rueda_ancho -> para estimar kappa de la rueda
%   .cm_filo     repeticion,cara,distancia_mm,resolucion_mm,instrumento,nota
%                distancia del centro del eje a la linea de equilibrio,
%                robot COMPLETO (ruedas y bateria puestas)
%   .cm_plomada  repeticion,ell_mm,resolucion_mm,nota
%   .pendulo     archivo,pivote,s_mm,resolucion_s_mm,columna,nota
%                una fila por suelta; 'archivo' es el log BLE (relativo a la
%                carpeta de esta lista); pivote: eje | secundario; s_mm =
%                distancia del pivote al eje medida hacia el CM (0 en el eje)
% Cualquier CSV puede tener una columna 'excluir' (1 = no usar, causa en
% 'nota'); la lectura queda guardada pero no entra en el calculo.
%   .imu         archivo,condicion,nota      condicion: mesa | colgado
%   .rueda       rueda,suelta,n_osc,tiempo_s,resolucion_s,d_mm,resolucion_d_mm,metodo,nota
%                pendulo de la rueda sola colgada de una aguja que pasa
%                entre dos rayos; d = centro de la rueda al punto de apoyo
%                sobre la aguja (asi se midio y asi lo usa el calculo,
%                rho = d - a); tiempo_s = duracion de n_osc oscilaciones completas
%
% Incertidumbre (GUM):
%   tipo A = s/sqrt(n) (dispersion de las repeticiones)
%   tipo B = resolucion/sqrt(12) (instrumento digital, distribucion uniforme)
%   u = sqrt(uA^2 + uB^2);  U = 2u (k = 2, ~95 %)
% Magnitudes derivadas: u por derivadas parciales numericas (ley de
% propagacion), verificada con Monte Carlo (columna u_MC).
%
% Modelo usado para J_ptheta (robot colgado del eje, ruedas solidarias):
%   I_eje = M*g*l*T^2/(4 pi^2),  con M*l = M_p*l_p (el CM de las ruedas
%   esta sobre el eje y no aporta torque)
%   J_ptheta = I_eje - M_p*l_p^2 - 2*J_r,  J_r = kappa*m_r*r_w^2,
%   kappa: medido con el pendulo de la rueda (.rueda); si falta, se
%   supone en [0.5, 1] (disco .. anillo): uniforme, 0.75 +- 0.25/sqrt(3)

g = 9.81;          % [m/s2] mismo valor que variables.m
a = g/(4*pi^2);
U_METODO_T = 2e-4;  % incertidumbre relativa tipo B del metodo de periodo:
                    % la prueba sintetica muestra un sesgo de ~1e-4 (correcciones
                    % de amplitud y amortiguamiento aproximadas)
filas = {};
prueba = false;
V = struct();      % valores internos en SI: V.x = [valor u]

%% Masas
if isfield(arch,'masas')
    [T, p] = leer(arch.masas, {'valor_g','resolucion_g'}); prueba = prueba||p;
    c = lower(strtrim(T.componente));
    sel = @(n) c==n;
    for n = ["total","rueda_1","rueda_2","ruedas_juntas","bateria","sin_ruedas"]
        if any(sel(n))
            [m,u] = estad(T.valor_g(sel(n))/1000, T.resolucion_g(sel(n))/1000);
            V.(char(n)) = [m u];
        end
    end
    V.Mt = V.total;
    V.Mw = [V.rueda_1(1)+V.rueda_2(1), hypot(V.rueda_1(2),V.rueda_2(2))];
    if isfield(V,'ruedas_juntas')
        % dos estimaciones de M_w: se comparan y se combinan por
        % media ponderada (peso 1/u^2)
        comparar('M_w suma vs juntas', V.Mw, V.ruedas_juntas, 1e3, 'g');
        w = 1./[V.Mw(2) V.ruedas_juntas(2)].^2;
        V.Mw = [sum(w.*[V.Mw(1) V.ruedas_juntas(1)])/sum(w), 1/sqrt(sum(w))];
    end
    V.Mp = [V.Mt(1)-V.Mw(1), hypot(V.Mt(2),V.Mw(2))];
    filas = agregar(filas,'M_total',V.Mt,1e3,'g','balanza');
    filas = agregar(filas,'M_w (2 ruedas)',V.Mw,1e3,'g','ruedas (suma y/o juntas)');
    filas = agregar(filas,'M_p (cuerpo)',V.Mp,1e3,'g','total - ruedas');
    if isfield(V,'bateria')
        filas = agregar(filas,'M_bateria',V.bateria,1e3,'g','balanza');
    end
    if isfield(V,'sin_ruedas')
        d = V.Mt(1) - V.sin_ruedas(1) - V.Mw(1);
        ud = sqrt(V.Mt(2)^2 + V.sin_ruedas(2)^2 + V.Mw(2)^2);
        fprintf('Control de masas: total - (sin_ruedas + ruedas) = %.2f g, En = %.2f %s\n', ...
            d*1e3, abs(d)/(2*ud), veredicto(abs(d)/(2*ud)));
    end
end

%% Geometria
if isfield(arch,'geometria')
    [T, p] = leer(arch.geometria, {'valor_mm','resolucion_mm'}); prueba = prueba||p;
    c = lower(strtrim(T.magnitud));
    k = c=="rodado";
    if any(k)
        N = T.vueltas(k);
        [m,u] = estad(T.valor_mm(k)/1000./(2*pi*N), T.resolucion_mm(k)/1000./(2*pi*N));
        V.rw = [m u];
        filas = agregar(filas,'r_w (rodado, con carga)',V.rw,1e3,'mm','d/(2 pi N)');
    end
    % calibre: se prefiere rueda_d_goma_ext (apenas apoyado, sin apretar la
    % goma); diametro_rueda queda como lectura alternativa
    for n = ["diametro_rueda","rueda_d_goma_ext"]
        k = c==n;
        if any(k)
            [m,u] = estad(T.valor_mm(k)/2000, T.resolucion_mm(k)/2000);
            V.rw_cal = [m u];
            filas = agregar(filas,sprintf('r_w (calibre, %s)',n),V.rw_cal,1e3,'mm','diametro/2');
        end
    end
    % r_w del modelo: calibre (repetible). El rodado queda como control; se
    % verifica con encoders en T3.
    if isfield(V,'rw_cal')
        if isfield(V,'rw')
            comparar('r_w rodado vs calibre', V.rw, V.rw_cal, 1e3, 'mm');
        end
        V.rw = V.rw_cal;
    end
    for n = ["h_imu","d_w"]
        k = c==n;
        if any(k)
            [m,u] = estad(T.valor_mm(k)/1000, T.resolucion_mm(k)/1000);
            V.(char(n)) = [m u];
            filas = agregar(filas,char(n),[m u],1e3,'mm','calibre');
        end
    end
end

%% Pendulo de la rueda (ensayo F): inercia propia de la rueda
V.kappa = [0.75 0.25/sqrt(3)];      % supuesto si no hay ensayo
if isfield(arch,'rueda')
    if ~isfield(V,'rueda_1') || ~isfield(V,'rw')
        error('El ensayo de la rueda necesita las masas de cada rueda y r_w.');
    end
    [T, p] = leer(arch.rueda, {'n_osc','tiempo_s','resolucion_s','d_mm','resolucion_d_mm'}); prueba = prueba||p;
    kap = zeros(1,0); ukap = kap;
    for rr = unique(T.rueda)'
        k = T.rueda==rr;
        [Tm,uT] = estad(T.tiempo_s(k)./T.n_osc(k), T.resolucion_s(k)./T.n_osc(k));
        [dm,ud] = estad(T.d_mm(k)/1000, T.resolucion_d_mm(k)/1000);
        mr = V.(sprintf('rueda_%d',rr));
        % Aguja de radio a: el aro (radio interior d) rueda sin deslizar
        % sobre ella; el centro describe un arco de radio rho = d - a y
        %   T^2 = 4 pi^2 (I_cm + m d^2) rho / (m g d^2)
        % => I_cm = m d^2 (g T^2/(4 pi^2 rho) - 1). Con a = 0 es el pendulo
        % fisico comun, I_cm = m d (g T^2/(4 pi^2) - d).
        aag = [0 0];     % radio de la aguja y su u
        if ismember('d_aguja_mm', T.Properties.VariableNames)
            aag = [mean(T.d_aguja_mm(k))/2000, 0.02/2000/sqrt(12)];
        end
        fI = @(X) X(:,1).*X(:,2).^2.*(g*X(:,3).^2./(4*pi^2*(X(:,2)-X(:,5))) - 1);
        fk = @(X) X(:,2).^2.*(g*X(:,3).^2./(4*pi^2*(X(:,2)-X(:,5))) - 1)./X(:,4).^2;
        x = [mr(1) dm Tm V.rw(1) aag(1)]; ux = [mr(2) ud uT V.rw(2) aag(2)];
        [I,uI,uIM] = propagar(fI, x, ux);
        [kk,uk,ukM] = propagar(fk, x, ux);
        filas = agregar(filas,sprintf('T rueda %d',rr),[Tm uT],1,'s',sprintf('%d sueltas, d = %.2f mm, aguja r = %.2f mm',nnz(k),dm*1e3,aag(1)*1e3));
        filas = agregar(filas,sprintf('J_r rueda %d (CM)',rr),[I uI],1,'kg m2','pendulo de la rueda',uIM);
        filas = agregar(filas,sprintf('kappa rueda %d',rr),[kk uk],1,'-','J_r/(m r_w^2)',ukM);
        kap(end+1) = kk; ukap(end+1) = uk; %#ok<AGROW>
    end
    if numel(kap) == 2
        comparar('kappa rueda 1 vs 2', [kap(1) ukap(1)], [kap(2) ukap(2)], 1, '');
    end
    % las ruedas son iguales: media, con u = la mayor entre la dispersion
    % y la u individual (no se promedia por debajo de lo que mide cada una)
    V.kappa = [mean(kap), max(std(kap)/sqrt(numel(kap)), max(ukap))];
    if numel(kap) == 1, V.kappa = [kap ukap]; end
    filas = agregar(filas,'kappa (ruedas)',V.kappa,1,'-','medido');
end

%% Centro de masa
if isfield(arch,'cm_filo')
    [T, p] = leer(arch.cm_filo, {'distancia_mm','resolucion_mm'}); prueba = prueba||p;
    [m,u] = estad(T.distancia_mm/1000, T.resolucion_mm/1000);
    V.lt = [m u];
    filas = agregar(filas,'l total (filo, robot completo)',V.lt,1e3,'mm','equilibrio sobre filo');
end
if isfield(arch,'cm_plomada')
    [T, p] = leer(arch.cm_plomada, {'ell_mm','resolucion_mm'}); prueba = prueba||p;
    [m,u] = estad(T.ell_mm/1000, T.resolucion_mm/1000);
    V.lt_plom = [m u];
    filas = agregar(filas,'l total (plomada)',V.lt_plom,1e3,'mm','dos suspensiones');
    if isfield(V,'lt')
        comparar('l filo vs plomada', V.lt, V.lt_plom, 1e3, 'mm');
    else
        V.lt = V.lt_plom;
    end
end
if isfield(V,'lt') && isfield(V,'Mp')
    f = @(X) X(:,1).*X(:,3)./(X(:,1)-X(:,2));          % l_p = M*l/M_p
    [y,u,uMC] = propagar(f, [V.Mt(1) V.Mw(1) V.lt(1)], [V.Mt(2) V.Mw(2) V.lt(2)]);
    V.lp = [y u];
    filas = agregar(filas,'l_p (CM del cuerpo)',V.lp,1e3,'mm','l*M/M_p',uMC);
end

%% Pendulo fisico
if isfield(arch,'pendulo')
    [L, p] = leer(arch.pendulo, {'s_mm','resolucion_s_mm'}); prueba = prueba||p;
    carpeta = fileparts(arch.pendulo);
    piv = lower(strtrim(L.pivote));
    P = struct('T0',{},'uReg',{},'zeta',{},'th',{},'n',{});
    for i = 1:height(L)
        col = 'tasa_rad_s';
        if ~ismissing(L.columna(i)) && strlength(L.columna(i))>0, col = char(L.columna(i)); end
        P(i) = periodo_log(fullfile(carpeta, char(L.archivo(i))), col);
        fprintf('  %-34s %-10s T0 = %.4f s (+-%.4f, %2d semiciclos, amp %.1f deg, zeta %.4f)\n', ...
            L.archivo(i), piv(i), P(i).T0, P(i).uReg, P(i).n, rad2deg(P(i).th), P(i).zeta);
    end
    % Apoyo (columnas opcionales; si faltan: pivote ideal, con ruedas):
    %   apoyo    etiqueta de la serie (cada serie se procesa por separado)
    %   d_eje_mm diametro de la parte del eje que apoya y RUEDA sobre el soporte
    %   D_ag_mm  diametro del agujero donde apoya (0 = canto plano, rho infinito)
    %   res_mm   resolucion del calibre para d_eje y D_ag
    %   ruedas   1 = colgado con ruedas, 0 = sin ruedas (solo el cuerpo)
    nL = height(L);
    col = @(n, def) ifelse_col(L, n, def, nL);
    apo = string(col('apoyo', "pivote"));
    dEje = col('d_eje_mm', 0)/1000; DAg = col('D_ag_mm', 0)/1000;
    resA = col('res_mm', 0)/1000;   conR = col('ruedas', 1);
    k0 = piv=="eje";
    grupos = unique(apo(k0), 'stable');
    for gi = 1:numel(grupos)
        k = k0 & apo==grupos(gi);
        i1 = find(k, 1);
        tag = '';
        if numel(grupos) > 1, tag = sprintf(' [%s]', grupos(gi)); end
        [m,u] = estad([P(k).T0], 0, [P(k).uReg]);
        u = hypot(u, U_METODO_T*m);   % sesgo del metodo (ver prueba sintetica)
        V.T0 = [m u];
        filas = agregar(filas,['T eje (pequena amplitud)' tag],V.T0,1,'s',sprintf('%d sueltas',nnz(k)));
        filas = agregar(filas,['zeta eje' tag],[mean([P(k).zeta]) std([P(k).zeta])/sqrt(nnz(k))],1,'-','decremento log.');

        % J_ptheta con l del filo, corregido por la rodadura del eje en el apoyo
        if isfield(V,'lt') && isfield(V,'Mp') && isfield(V,'rw')
            ra = dEje(i1)/2; ua = resA(i1)/sqrt(12)/2;   % radio que rueda ('a' ya es g/4pi^2)
            Ra = DAg(i1)/2;  uR = resA(i1)/sqrt(12)/2*(Ra > 0);   % radio del agujero (0 = plano, sin u)
            sr = conR(i1)==0;
            if sr && ~isfield(V,'sin_ruedas')
                error('Serie sin ruedas: falta la masa sin_ruedas en .masas');
            end
            Ms = V.Mt; if sr, Ms = V.sin_ruedas; end
            x  = [V.Mt(1) V.Mw(1) V.lt(1) V.T0(1) V.rw(1) V.kappa(1) ra Ra Ms(1)];
            ux = [V.Mt(2) V.Mw(2) V.lt(2) V.T0(2) V.rw(2) V.kappa(2) ua uR Ms(2)];
            f = @(X) Jp(X, sr);
            [y,u,uMC] = propagar(f, x, ux);
            V.Jp = [y u];
            if ra > 0
                if Ra > 0, sop = sprintf('rueda en agujero: a = %.3f, R = %.3f mm', ra*1e3, Ra*1e3);
                else,      sop = sprintf('rueda sobre plano: a = %.3f mm', ra*1e3); end
            else, sop = 'pivote ideal';
            end
            if sr, sop = [sop ', sin ruedas']; end %#ok<AGROW>
            filas = agregar(filas,['J_ptheta (l del filo)' tag],V.Jp,1,'kg m2',sop,uMC);
            presupuesto(f, x, ux, {'M_total','M_w','l','T','r_w','kappa','a','R','M_colg'});
            Jg(gi,:) = V.Jp; %#ok<AGROW>
        end
    end
    if exist('Jg','var') && size(Jg,1) == 2
        comparar(sprintf('J_ptheta %s vs %s', grupos(1), grupos(2)), Jg(1,:), Jg(2,:), 1e5, 'e-5 kg m2');
    end

    % Pendulo reversible (dos pivotes): l sin usar el filo
    k2 = piv=="secundario";
    if any(k2)
        [m,u] = estad([P(k2).T0], 0, [P(k2).uReg]);
        u = hypot(u, U_METODO_T*m);   % sesgo del metodo (ver prueba sintetica)
        V.Ts = [m u];
        [sm,su] = estad(L.s_mm(k2)/1000, L.resolucion_s_mm(k2)/1000);
        filas = agregar(filas,'T secundario',V.Ts,1,'s',sprintf('%d sueltas, s = %.1f mm',nnz(k2),sm*1e3));
        opuesto = ~isfield(V,'lt') || sm > V.lt(1);   % CM entre los dos pivotes
        if opuesto
            fl = @(X) X(:,3).*(X(:,3)-a*X(:,2).^2)./(2*X(:,3)-a*(X(:,2).^2+X(:,1).^2));
        else
            fl = @(X) X(:,3).*(X(:,3)+a*X(:,2).^2)./(2*X(:,3)+a*(X(:,2).^2-X(:,1).^2));
        end
        [y,u,uMC] = propagar(fl, [V.T0(1) V.Ts(1) sm], [V.T0(2) V.Ts(2) su]);
        V.lt_K = [y u];
        filas = agregar(filas,'l total (dos pivotes)',V.lt_K,1e3,'mm','pendulo reversible',uMC);
        if isfield(V,'lt'), comparar('l filo vs dos pivotes', V.lt, V.lt_K, 1e3, 'mm'); end
        if isfield(V,'Mp') && isfield(V,'rw')
            fJ = @(X) Jp([X(:,1:2) fl([X(:,4) X(:,7) X(:,8)]) X(:,4:6) zeros(size(X,1),3)], false);
            x  = [V.Mt(1) V.Mw(1) 0 V.T0(1) V.rw(1) V.kappa(1) V.Ts(1) sm];
            ux = [V.Mt(2) V.Mw(2) 0 V.T0(2) V.rw(2) V.kappa(2) V.Ts(2) su];
            [y,u,uMC] = propagar(fJ, x, ux);
            V.Jp_K = [y u];
            filas = agregar(filas,'J_ptheta (dos pivotes)',V.Jp_K,1,'kg m2','pendulo reversible',uMC);
            if isfield(V,'Jp'), comparar('J_ptheta filo vs dos pivotes', V.Jp, V.Jp_K, 1e5, 'e-5 kg m2'); end
        end
    end
end

%% IMU
if isfield(arch,'imu')
    [L, p] = leer(arch.imu, {}); prueba = prueba||p;
    carpeta = fileparts(arch.imu);
    cond = lower(strtrim(L.condicion));
    sa = []; sg = []; bg = []; off = []; fs = []; se_bg = []; se_off = []; sac = [];
    for i = 1:height(L)
        D = readtable(fullfile(carpeta, char(L.archivo(i))), 'VariableNamingRule','preserve');
        t = D.t_ms/1000;  fs(end+1) = 1/median(diff(t)); %#ok<AGROW>
        if cond(i)=="mesa"
            sa(end+1) = std(detrend(deg2rad(D.acel_crudo_deg))); %#ok<AGROW>
            sg(end+1) = std(detrend(D.tasa_rad_s));             %#ok<AGROW>
            bg(end+1) = mean(D.tasa_rad_s);                     %#ok<AGROW>
            se_bg(end+1) = std(D.tasa_rad_s)/sqrt(height(D));  %#ok<AGROW>
        elseif cond(i)=="colgado"
            ac = mod(D.acel_crudo_deg, 360);   % colgado: cerca de 180, sin salto en +-180
            off(end+1) = mean(ac) - 180;                                  %#ok<AGROW>
            % sigma del acelerometro con la gravedad sobre x, como con el
            % robot parado (en la mesa la gravedad cae sobre z y el angulo
            % ve el ruido de otro eje): es la que vale para el control
            sac(end+1) = std(detrend(deg2rad(D.acel_crudo_deg)));        %#ok<AGROW>
            se_off(end+1) = std(ac)/sqrt(height(D));                     %#ok<AGROW>
        end
    end
    fprintf('IMU: frecuencia de registro media %.1f Hz (columna t_ms: reloj del ESP si el registro trae T, si no la PC)\n', mean(fs));
    if ~isempty(sa)
        [m,u] = estad(sa,0); filas = agregar(filas,'sigma acel (angulo)',[m u],1,'rad',sprintf('%d registros en mesa',numel(sa)));
        [m,u] = estad(sg,0); filas = agregar(filas,'sigma giro',[m u],1,'rad/s',sprintf('%d registros en mesa',numel(sg)));
        % idem para el bias
        [m,u] = estad(bg,0); u = max(u, sqrt(sum(se_bg.^2))/numel(bg)); filas = agregar(filas,'bias giro',[m u],1,'rad/s','media en reposo');
    end
    if ~isempty(off)
        % u: la mayor entre la dispersion entre registros y el error
        % estandar de la media dentro de cada registro (con 2-3 registros
        % la dispersion sola subestima)
        [m,u] = estad(off,0); u = max(u, sqrt(sum(se_off.^2))/numel(off)); filas = agregar(filas,'offset IMU (colgado - 180)',[m u],1,'deg','CM bajo el eje');
        [m,u] = estad(sac,0); filas = agregar(filas,'sigma acel colgado (g sobre x)',[m u],1,'rad',sprintf('%d registros colgado',numel(sac)));
    end
end

%% Salida
R = cell2table(filas, 'VariableNames', {'magnitud','valor','u','U_k2','unidad','metodo','u_MC'});
if prueba
    fprintf('\n*** ATENCION: DATOS DE PRUEBA (INVENTADOS). NO USAR COMO RESULTADO ***\n');
end
fprintf('\n%-32s %12s %11s %11s  %-10s %s\n','magnitud','valor','u','U (k=2)','unidad','metodo');
for i = 1:height(R)
    fprintf('%-32s %12.5g %11.3g %11.3g  %-10s %s\n', R.magnitud{i}, R.valor(i), ...
        R.u(i), R.U_k2(i), R.unidad{i}, R.metodo{i});
end
if nargin >= 2 && ~isempty(salida)
    s = lower(strrep(salida,'\','/'));
    if prueba && contains(s, 'simulacion/datos')
        error('t1_procesar: datos de prueba; no se guardan en simulacion/datos.');
    end
    writetable(R, salida);
    fprintf('Guardado: %s\n', salida);
end
end

%% ---------- funciones auxiliares ----------
function J = Jp(X, sinRuedas)
% X = [M_total M_w l_total T r_w kappa a R M_colg]
% Robot colgado de un eje de radio a que RUEDA sin deslizar sobre el
% apoyo: un agujero de radio R (rho = R - a) o un plano (R = 0 -> rho inf).
% Con angulo chico (energia):
%   cinetica:  1/2 [I_O - 2 q a + M a^2] thd^2   (giro instantaneo en el contacto)
%   potencial: 1/2 M g [l + a^2/rho] th^2         (el centro sube por el agujero)
% => I_O = (q g + M g a^2/rho) T^2/(4 pi^2) + 2 q a - M a^2
% I_O: inercia respecto del centro del eje; q = M l = M_total*l_total
% (el CM de las ruedas esta sobre el eje). Con a = 0 es el pivote ideal.
% J_ptheta = I_O - q^2/M_p - [2 J_r si cuelga con ruedas]
g = 9.81;
Mt = X(:,1); Mw = X(:,2); q = Mt.*X(:,3); T = X(:,4);
a = X(:,7); R = X(:,8);
if sinRuedas
    M = X(:,9); Mp = M; Jr2 = 0;      % cuelga solo el cuerpo (pesado aparte)
else
    M = Mt; Mp = Mt - Mw; Jr2 = X(:,6).*Mw.*X(:,5).^2;
end
inv_rho = zeros(size(a));
k = R > 0; inv_rho(k) = 1./(R(k) - a(k));
IO = (q*g + M*g.*a.^2.*inv_rho).*T.^2/(4*pi^2) + 2*q.*a - M.*a.^2;
J = IO - q.^2./Mp - Jr2;
end

function v = ifelse_col(L, nombre, def, n)
% columna opcional de la lista de sueltas, con valor por defecto
if ismember(nombre, L.Properties.VariableNames)
    v = L.(nombre);
    if isnumeric(def), v(isnan(v)) = def; else, v(ismissing(v)) = def; end
else
    v = repmat(def, n, 1);
end
end

function [T, prueba] = leer(ruta, numericas)
if ~isfile(ruta), error('No existe el archivo: %s', ruta); end
T = readtable(ruta, 'Delimiter', ',', 'TextType', 'string', 'VariableNamingRule', 'preserve');
if height(T)==0, error('Archivo sin filas: %s', ruta); end
for c = numericas
    if ~isnumeric(T.(c{1}))
        error('%s: la columna %s no es numerica (usar punto decimal, no coma).', ruta, c{1});
    end
    if any(isnan(T.(c{1})))
        error('%s: celdas vacias en %s.', ruta, c{1});
    end
end
% columna opcional 'excluir' (1 = lectura descartada con causa anotada en
% 'nota'): la fila se conserva en el CSV pero no entra en el calculo
if ismember('excluir', T.Properties.VariableNames)
    ex = T.excluir == 1;
    if any(ex)
        fprintf('%s: %d fila(s) excluida(s):\n', ruta, nnz(ex));
        for i = find(ex)', fprintf('   fila %d: %s\n', i, string(T.nota(i))); end
        T = T(~ex,:);
    end
end
prueba = false;
if ismember('nota', T.Properties.VariableNames)
    prueba = any(contains(lower(string(T.nota)), 'prueba'));
end
end

function [m, u, uA, uB] = estad(v, res, uExtra)
% Media y u combinada: tipo A (s/sqrt(n)) + tipo B (resolucion/sqrt(12)).
% uExtra: incertidumbres individuales (p. ej. del ajuste); si n = 1 se usa.
v = v(:); n = numel(v); m = mean(v);
if n >= 2, uA = std(v)/sqrt(n); else, uA = 0; end
uB = max(res(:))/sqrt(12);
if nargin >= 3 && n == 1, uA = uExtra(1); end
u = sqrt(uA^2 + uB^2);
end

function [y, u, uMC] = propagar(f, x, ux)
% Ley de propagacion con derivadas numericas + verificacion Monte Carlo.
y = f(x);
d = zeros(size(x));
for i = 1:numel(x)
    h = max(abs(x(i))*1e-6, 1e-12);
    xp = x; xm = x; xp(i) = xp(i)+h; xm(i) = xm(i)-h;
    d(i) = (f(xp)-f(xm))/(2*h);
end
u = sqrt(sum((d.*ux).^2));
s = rng; rng(1);
X = x + ux.*randn(2e5, numel(x));
rng(s);
uMC = std(f(X));
end

function presupuesto(f, x, ux, nombres)
% Aporte de cada entrada a u^2 (para ver que conviene medir mejor).
d = zeros(size(x));
for i = 1:numel(x)
    h = max(abs(x(i))*1e-6, 1e-12); xp = x; xm = x; xp(i)=xp(i)+h; xm(i)=xm(i)-h;
    d(i) = (f(xp)-f(xm))/(2*h);
end
c = (d.*ux).^2;
fprintf('  Presupuesto de incertidumbre de J_ptheta:');
for i = 1:numel(x), fprintf(' %s %.0f%%', nombres{i}, 100*c(i)/sum(c)); end
fprintf('\n');
end

function comparar(txt, A, B, esc, un)
En = abs(A(1)-B(1))/(2*hypot(A(2),B(2)));
fprintf('Control %s: %.4g vs %.4g %s, En = %.2f %s\n', txt, A(1)*esc, B(1)*esc, un, En, veredicto(En));
end

function s = veredicto(En)
% En = |diferencia| / U combinada (k=2). En <= 1: compatibles.
if En <= 1, s = '(compatibles)'; else, s = '(NO compatibles: revisar)'; end
end

function filas = agregar(filas, nombre, vu, esc, unidad, metodo, uMC)
if nargin < 7, uMC = NaN; end
filas(end+1,:) = {nombre, vu(1)*esc, vu(2)*esc, 2*vu(2)*esc, unidad, metodo, uMC*esc};
end

function P = periodo_log(ruta, col)
% Periodo de la oscilacion a partir de la tasa del giroscopo.
% Cruces por cero interpolados; ajuste lineal t_k = t0 + k*T/2 sobre los
% semiciclos con amplitud > 15 % de la maxima (descarta la suelta y la
% cola ruidosa). Corrige amortiguamiento (T_n = T_d*sqrt(1-zeta^2)) y
% amplitud finita (T = T0*(1 + theta^2/16)).
D = readtable(ruta, 'VariableNamingRule', 'preserve');
t = D.t_ms/1000; y = D.(col);
if endsWith(col, '_dps'), y = deg2rad(y); end
ok = isfinite(t) & isfinite(y); t = t(ok); y = y(ok);
[t, i] = sort(t); y = y(i);
y = y - median(y);
s = sign(y); s(s==0) = 1;
k = find(s(1:end-1) ~= s(2:end));
tc = t(k) - y(k).*(t(k+1)-t(k))./(y(k+1)-y(k));
A = zeros(numel(tc)-1, 1);
for j = 1:numel(tc)-1, A(j) = max(abs(y(k(j)+1:k(j+1)))); end
val = A > 0.15*max(A);
jv = find(val);
if numel(jv) < 6, error('%s: menos de 3 oscilaciones utiles.', ruta); end
j1 = jv(1); j2 = j1;
while j2+1 <= numel(val) && val(j2+1), j2 = j2+1; end
tsel = tc(j1:j2+1); n = (0:numel(tsel)-1)';
p = polyfit(n, tsel, 1);
res = tsel - polyval(p, n);
se = sqrt(sum(res.^2)/(numel(n)-2)) / sqrt(sum((n-mean(n)).^2));
Td = 2*p(1);
Aj = A(j1:j2);
dl = mean(log(Aj(1:end-2)./Aj(3:end)));          % decremento por ciclo
zeta = dl/sqrt(4*pi^2 + dl^2);
th = Aj/(2*pi/Td);                               % amplitud angular [rad]
P.T0 = Td*sqrt(1-zeta^2)/(1 + mean(th.^2)/16);
P.uReg = 2*se;
P.zeta = zeta;
P.th = median(th);
P.n = numel(Aj);
end

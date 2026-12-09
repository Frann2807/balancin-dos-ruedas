%% t1_verificar_rodadura.m - Verificacion independiente de la correccion por
% rodadura del ensayo D (pendulo colgado de un eje que rueda en el apoyo).
% Simula con ode45 la dinamica NO lineal exacta (Lagrange con la cinematica
% completa de rodadura: eje de radio a dentro de un agujero de radio R, o
% sobre un plano), mide el periodo con amplitud chica y despeja J_p con la
% formula de t1_procesar.m. Tiene que devolver el J_p verdadero.
% Correr desde la raiz del repo con simulacion/scripts en el path.

g = 9.81;
Mt = 0.1182; Mw = 0.0224; lt = 0.03282; rw = 0.0172; kap = 0.28;
Jp_true = 7.5e-5;
Mp = Mt - Mw; q = Mt*lt;
Jr2 = kap*Mw*rw^2;
IO = Jp_true + q^2/Mp + Jr2;          % inercia respecto del centro del eje
Icm = IO - Mt*lt^2;                   % respecto del CM del conjunto
casos = [0 0; 1.455e-3 0; 1.455e-3 2.435e-3; 1.5e-3 2.0e-3];   % [a R]
fprintf('J_p verdadero = %.4e kg m2\n', Jp_true);
for c = 1:size(casos,1)
    a = casos(c,1); R = casos(c,2);
    % posicion del CM en funcion del giro phi del cuerpo
    if R > 0
        rho = R - a;
        pc = @(f) [rho*sin(-a*f/rho) + lt*sin(f), -rho*cos(-a*f/rho) - lt*cos(f)];
    else
        pc = @(f) [-a*f + lt*sin(f), -lt*cos(f)];
    end
    h = 1e-6;
    dp  = @(f) (pc(f+h) - pc(f-h))/(2*h);
    ddp = @(f) (pc(f+h) - 2*pc(f) + pc(f-h))/h^2;
    % Lagrange: (Icm + M|dp|^2) fdd + M (dp.ddp) fd^2 + M g dpy = 0
    rhs = @(t,s) [s(2); -(Mt*dot(dp(s(1)),ddp(s(1)))*s(2)^2 + Mt*g*[0 1]*dp(s(1))') ...
                        /(Icm + Mt*sum(dp(s(1)).^2))];
    th0 = deg2rad(1);
    opt = odeset('RelTol',1e-11,'AbsTol',1e-13,'Events',@evento);
    [~,~,te] = ode45(rhs, [0 5], [th0 0], opt);    % maximos sucesivos
    T = mean(diff(te(te>0.05)));
    T0 = T/(1 + th0^2/16);
    X = [Mt Mw lt T0 rw kap a R 0];
    J = t1_Jp_formula(X);
    J0 = t1_Jp_formula([Mt Mw lt T0 rw kap 0 0 0]);
    fprintf('a = %.3f mm, R = %.3f mm: T = %.5f s | J_p formula = %.4e (error %+.3f %%) | sin corregir %.4e (%+.1f %%)\n', ...
        a*1e3, R*1e3, T0, J, 100*(J/Jp_true-1), J0, 100*(J0/Jp_true-1));
end

function [v,term,dir] = evento(~,s)
% maximos del angulo: la velocidad pasa de + a -
v = s(2); term = 0; dir = -1;
end

function J = t1_Jp_formula(X)
% copia de la formula de t1_procesar.m (Jp, con ruedas)
g = 9.81;
Mt = X(:,1); Mw = X(:,2); q = Mt.*X(:,3); T = X(:,4); a = X(:,7); R = X(:,8);
M = Mt; Mp = Mt - Mw; Jr2 = X(:,6).*Mw.*X(:,5).^2;
inv_rho = 0; if R > 0, inv_rho = 1/(R - a); end
IO = (q*g + M*g.*a.^2.*inv_rho).*T.^2/(4*pi^2) + 2*q.*a - M.*a.^2;
J = IO - q.^2./Mp - Jr2;
end

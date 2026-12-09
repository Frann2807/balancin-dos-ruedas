function M = metricas_escalon(t, w, r, banda, guarda)
% METRICAS_ESCALON  Sobrepico y tiempos de cada escalon de la referencia r.
% Para cada cambio de r (de r0 a r1, en t0, hasta el cambio siguiente):
%   Mp  = sobrepico [% de |r1 - r0|]: lo que w pasa a r1 en el sentido del escalon
%   tr  = tiempo de subida 10-90 % [s]
%   ts  = tiempo de establecimiento [s]: ultimo instante fuera de la banda
%         +-banda*|r1 - r0| alrededor de r1 (banda = 0,05 por defecto)
%   ess = error medio en el ultimo 25 % del tramo [rad/s]
% El mismo calculo se aplica al simulado y al medido (M8), con la misma
% estimacion de w (velocidad_ventana sobre las cuentas).
% guarda [s]: se descarta el final de cada tramo (por defecto 0,02 s): la
% ventana centrada de 20 ms ya ve el escalon siguiente.
if nargin < 4 || isempty(banda), banda = 0.05; end
if nargin < 5, guarda = 0.02; end
k = find(diff(r) ~= 0) + 1;
M = struct('t0', {}, 'r0', {}, 'r1', {}, 'Mp', {}, 'tr', {}, 'ts', {}, 'ess', {});
for j = 1:numel(k)
    i0 = k(j); i1 = numel(t); if j < numel(k), i1 = k(j+1) - 1; end
    i1 = find(t <= t(i1) - guarda, 1, 'last');
    r0 = r(i0 - 1); r1 = r(i0); d = r1 - r0; s = sign(d);
    tt = t(i0:i1) - t(i0); y = s*(w(i0:i1) - r0)/abs(d);   % 0 -> 1 normalizado
    ok = isfinite(y);
    Mp = max(0, 100*(max(y(ok)) - 1));
    a = find(y >= 0.1, 1); b = find(y >= 0.9, 1);
    tr = NaN; if ~isempty(a) && ~isempty(b), tr = tt(b) - tt(a); end
    fuera = find(ok & abs(y - 1) > banda, 1, 'last');
    ts = 0; if ~isempty(fuera), ts = tt(min(fuera + 1, numel(tt))); end
    m = round(i0 + 0.75*(i1 - i0)):i1;
    M(j) = struct('t0', t(i0), 'r0', r0, 'r1', r1, 'Mp', Mp, 'tr', tr, 'ts', ts, ...
        'ess', mean(w(m) - r1, 'omitnan'));
end
end

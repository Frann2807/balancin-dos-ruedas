function [V_arr, V_par] = zona_muerta(t, th, u, V_bat)
% ZONA_MUERTA  Tension de arranque y de parada en una rampa (mismo criterio
% que scripts_python/t3_rampa.py): "se mueve" = |w| > 30 rad/s con w por
% diferencia de posicion en +-50 ms. Arranque: primer instante en la subida;
% parada: ultimo instante en la bajada. Se aplica igual a medido y simulado.
umbral = 30;
s = sign(u(find(abs(u) == max(abs(u)), 1)));
w = s*velocidad_ventana(t, th, 0.1);
ua = abs(u); ipk = find(ua == max(ua), 1);
sub = 1:ipk-1; baj = ipk:numel(t);
a = sub(w(sub) > umbral); b = baj(w(baj) > umbral);
V_arr = NaN; V_par = NaN;
if ~isempty(a), V_arr = ua(a(1))*V_bat/255; end
if ~isempty(b), V_par = ua(b(end))*V_bat/255; end
end

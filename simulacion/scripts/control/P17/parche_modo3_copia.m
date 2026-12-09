% parche_modo3: modo 3 (PD de angulo en aceleracion) en la Ley de control de la copia
cd('C:/Users/FRANCI~1/AppData/Local/Temp/sim_pda/simulacion'); addpath('modelos');
lib = 'lib_balancin'; load_system(lib); set_param(lib, 'Lock', 'off');
d = find_system(lib, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', 'Ley de control'); d = d{1};
b = [d '/r + r_ff'];
ph = get_param(b, 'PortHandles'); k = 0;
for i = 1:numel(ph.Inport)
    l = get_param(ph.Inport(i), 'Line');
    if strcmp(get_param(get_param(get_param(l, 'SrcPortHandle'), 'Parent'), 'Name'), 'por la rampa'), k = i; ln = l; end
end
assert(k > 0, 'no encontre la entrada desde por la rampa');
src = get_param(ln, 'SrcPortHandle');
fprintf('fuente de r: %s\n', get_param(get_param(src, 'Parent'), 'Name'));
delete_line(ln);
pos = get_param(b, 'Position');
add_block('simulink/Discrete/Discrete-Time Integrator', [d '/r integrada (modo 3)'], 'Position', pos + [-260 60 -220 70], ...
    'IntegratorMethod', 'Integration: Backward Euler', 'gainval', '1', 'SampleTime', '-1', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'ctrl.r_acc_max', 'LowerSaturationLimit', '-ctrl.r_acc_max');
add_block('simulink/Sources/Constant', [d '/modo 3'], 'Position', pos + [-200 120 -170 120], 'Value', 'double(ctrl.modo == 3)');
add_block('simulink/Signal Routing/Switch', [d '/r segun modo'], 'Position', pos + [-110 0 -90 30], 'Criteria', 'u2 ~= 0');
pI = get_param([d '/r integrada (modo 3)'], 'PortHandles'); pM = get_param([d '/modo 3'], 'PortHandles'); pS = get_param([d '/r segun modo'], 'PortHandles');
add_line(d, src, pI.Inport(1), 'autorouting', 'on');
add_line(d, pI.Outport(1), pS.Inport(1), 'autorouting', 'on');
add_line(d, pM.Outport(1), pS.Inport(2), 'autorouting', 'on');
add_line(d, src, pS.Inport(3), 'autorouting', 'on');
add_line(d, pS.Outport(1), ph.Inport(k), 'autorouting', 'on');
set_param([d '/cascada'], 'Value', 'double(ctrl.modo >= 2)');
save_system(lib); close_system(lib);
disp('PARCHE OK');

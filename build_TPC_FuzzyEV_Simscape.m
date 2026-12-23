%% build_TPC_FuzzyEV_Simscape.m
% Builds  TPC_FuzzyEV_Simscape_R2026b.slx : the same fuzzy-logic EMS, MPPT,
% controllers and PWM as TPC_FuzzyEV_R2026b.slx, but the three-port converter
% is drawn with real Simscape Electrical components:
%   4 x MOSFET (Ideal, Switching) + body diodes, diodes D1 D2, inductors L1 L2,
%   capacitors C1 C2 Cin, current/voltage sensors, controlled sources for the
%   PV array, station battery, EV battery and electrolyzer.
%
% Requirements: MATLAB R2025a or newer (R2026b recommended), Simulink,
%               Simscape, Simscape Electrical; Fuzzy Logic Toolbox optional.
% Ports are connected by name with simscape.addConnection, and port names are
% looked up with simscape.connectionPortProperties, so the script adapts to
% the block versions installed on your computer.
%
% Usage (from this folder):
%     build_TPC_FuzzyEV_Simscape
%     mdlName = 'TPC_FuzzyEV_Simscape_R2026b'; run_TPC_simulation

here = fileparts(mfilename('fullpath'));
if ~isempty(here), cd(here); end
if ~exist('scenarioID','var'), scenarioID = 'A'; end
TPC_params;                                    % -> P, emsFIS

mdl = 'TPC_FuzzyEV_Simscape_R2026b';
for lib = {'nesl_utility','fl_lib','ee_lib'}
    load_system(lib{1});
end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl);
open_system(mdl);

%% ------------------------------------------------------------------ config
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode1', ...      % Simscape uses its own local solver
    'FixedStep', 'P.Ts', 'StopTime', 'P.Tstop', ...
    'EnableMultiTasking', 'off', 'AutoInsertRateTranBlk', 'off', ...
    'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'off', 'SaveOutput', 'off', ...
    'SaveState', 'off', 'SignalLogging', 'off');
trySet(mdl, 'SimCompilerOptimization', 'on');
trySet(mdl, 'SimulationMode', 'normal');
set_param(mdl, 'InitFcn', ...
    'if ~exist(''P'',''var'') || ~exist(''emsFIS'',''var''), TPC_params; end');
trySet(mdl, 'Description', ['Fuzzy logic-controlled three-port converter ' ...
    '(Ahmadian et al., IEEE TIE 2026), Simscape Electrical power stage. ' ...
    'Built by build_TPC_FuzzyEV_Simscape.m']);

%% --------------------------------------------------------------- sources
add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], ...
    'SampleTime', 'P.Ts', 'Position', [30 40 80 70]);
addRT(mdl, 'RT_clk_ems', 'P.Tems', [120 40 160 70]);

mlf(mdl, 'Scenario', ...
    ['function scn = scenario(t, P)' nl ...
     '% scn = [G Tc EVconn Pev_dem ElzAvail]' nl ...
     'scn = tpc_scenario(t, P);' nl 'end' nl fileread('tpc_scenario.m')], ...
    [200 30 320 80]);
L(mdl, 'Clock/1', 'RT_clk_ems/1');
L(mdl, 'RT_clk_ems/1', 'Scenario/1');

%% ------------------------------------------------- measurement feedback
% plant outputs are delayed one step (breaks the algebraic loop, like the
% sampling delay of a real controller)
add_block('simulink/Discrete/Unit Delay', [mdl '/Meas delay'], ...
    'SampleTime', 'P.Ts', 'InitialCondition', 'P.y0', ...
    'Position', [1500 520 1550 560], 'Orientation', 'left');

%% ------------------------------------------------------------- fuzzy EMS
addRT(mdl, 'RT_y_ems', 'P.Tems', [200 150 240 180]);
mlf(mdl, 'EMS inputs', ...
    ['function [fzIn, Pav, Vmpp] = ems_inputs(scn, y, P)' nl ...
     '% fuzzy inputs: normalised net PV power and station-battery SOC' nl ...
     'e = tpc_ems_inputs([scn(1); scn(2); scn(3); scn(4); y(8)], P);' nl ...
     'fzIn = [e(1); e(2)]; Pav = e(3); Vmpp = e(4);' nl 'end' nl ...
     fileread('tpc_ems_inputs.m')], [380 40 500 180]);
L(mdl, 'Scenario/1', 'EMS inputs/1');
L(mdl, 'RT_y_ems/1', 'EMS inputs/2');

fisBlk = [mdl '/Fuzzy EMS'];
fisOK = false;
if ~isempty(emsFIS)
    try
        flc = findFuzzyBlock();
        add_block(flc, fisBlk, ...
            'Position', [560 45 660 85]);
        set_param(fisBlk, 'FIS', 'emsFIS');
        fisOK = true;
    catch ME
        warning('TPC:fis', 'Fuzzy Logic Controller block not used (%s). Using built-in Mamdani fallback.', ME.message);
        if getSimulinkBlockHandle(fisBlk) > 0, delete_block(fisBlk); end
    end
end
if ~fisOK
    mlf(mdl, 'Fuzzy EMS', ...
        ['function Pb_cmd = fuzzy_ems(fzIn, P)' nl ...
         'Pb_cmd = tpc_fuzzy_ems(fzIn, P);' nl 'end' nl fileread('tpc_fuzzy_ems.m')], ...
        [560 45 660 85]);
end
L(mdl, 'EMS inputs/1', 'Fuzzy EMS/1');

mlf(mdl, 'EMS mode logic', ...
    ['function ems = ems_mode(Pb_cmd, Pav, Vmpp, scn, y, P)' nl ...
     '% ems = [mode Ptarget Pch Pdis Iev_ref Pelz Pcurt Pb_ref]' nl ...
     'ems = tpc_ems_mode([Pb_cmd; Pav; scn(3); scn(4); scn(5); y(8); y(22); y(7); Vmpp], P);' nl ...
     'end' nl fileread('tpc_ems_mode.m')], [720 30 860 190]);
L(mdl, 'Fuzzy EMS/1', 'EMS mode logic/1');
L(mdl, 'EMS inputs/2', 'EMS mode logic/2');
L(mdl, 'EMS inputs/3', 'EMS mode logic/3');
L(mdl, 'Scenario/1', 'EMS mode logic/4');
L(mdl, 'RT_y_ems/1', 'EMS mode logic/5');

%% ------------------------------------------------------------------ MPPT
addRT(mdl, 'RT_y_mppt',   'P.Tmppt', [720 260 760 290]);
addRT(mdl, 'RT_ems_mppt', 'P.Tmppt', [720 310 760 340]);
addRT(mdl, 'RT_pav_mppt', 'P.Tmppt', [720 360 760 390]);
mlf(mdl, 'MPPT and curtailment', ...
    ['function Vref = mppt(y, ems, Pav, P)' nl ...
     'Vref = tpc_mppt([y(19); y(2); ems(1); ems(2); Pav; y(23); ems(5)], P);' nl ...
     'end' nl fileread('tpc_mppt.m')], [810 255 940 395]);
L(mdl, 'RT_y_mppt/1', 'MPPT and curtailment/1');
L(mdl, 'EMS mode logic/1', 'RT_ems_mppt/1');
L(mdl, 'RT_ems_mppt/1', 'MPPT and curtailment/2');
L(mdl, 'EMS inputs/2', 'RT_pav_mppt/1');
L(mdl, 'RT_pav_mppt/1', 'MPPT and curtailment/3');

%% ----------------------------------------------------------- controllers
addRT(mdl, 'RT_y_ctrl',    'P.Tctrl', [990 260 1030 290]);
addRT(mdl, 'RT_vref_ctrl', 'P.Tctrl', [990 310 1030 340]);
addRT(mdl, 'RT_ems_ctrl',  'P.Tctrl', [990 360 1030 390]);
mlf(mdl, 'Mode controllers', ...
    ['function d = controllers(y, Vref, ems, P)' nl ...
     '% d = [d1 d2 d4 mode]' nl ...
     'd = tpc_ctrl([y(19); y(2); y(20); y(21); y(24); y(22); y(7); y(23); Vref; ' ...
     'ems(1); ems(3); ems(4); ems(5); ems(6); y(14)], P);' nl ...
     'end' nl fileread('tpc_ctrl.m')], [1080 255 1210 395]);
L(mdl, 'RT_y_ctrl/1', 'Mode controllers/1');
L(mdl, 'MPPT and curtailment/1', 'RT_vref_ctrl/1');
L(mdl, 'RT_vref_ctrl/1', 'Mode controllers/2');
L(mdl, 'EMS mode logic/1', 'RT_ems_ctrl/1');
L(mdl, 'RT_ems_ctrl/1', 'Mode controllers/3');

%% ------------------------------------------------------------------- PWM
addRT(mdl, 'RT_d_pwm', 'P.Ts', [1250 310 1290 340]);
mlf(mdl, 'PWM (Table I)', ...
    ['function g = pwm(t, d, P)' nl '% g = [S1 S2 S3 S4]' nl ...
     'g = tpc_pwm([t; d(1); d(2); d(3); d(4)], P);' nl 'end' nl fileread('tpc_pwm.m')], ...
    [1330 280 1430 360]);
L(mdl, 'Mode controllers/1', 'RT_d_pwm/1');
L(mdl, 'Clock/1', 'PWM (Table I)/1');
L(mdl, 'RT_d_pwm/1', 'PWM (Table I)/2');

%% ----------------------------------------------------------- power stage
addRT(mdl, 'RT_scn_plant', 'P.Ts', [1330 400 1370 430]);
addRT(mdl, 'RT_ems_plant', 'P.Ts', [1330 450 1370 480]);
buildSimscapePlant(mdl, 'Three-Port Converter (Simscape Electrical)', [1480 290 1620 480]);
L(mdl, 'PWM (Table I)/1', 'Three-Port Converter (Simscape Electrical)/1');
L(mdl, 'Scenario/1', 'RT_scn_plant/1');
L(mdl, 'RT_scn_plant/1', 'Three-Port Converter (Simscape Electrical)/2');
L(mdl, 'EMS mode logic/1', 'RT_ems_plant/1');
L(mdl, 'RT_ems_plant/1', 'Three-Port Converter (Simscape Electrical)/3');
L(mdl, 'Three-Port Converter (Simscape Electrical)/1', 'Meas delay/1');
L(mdl, 'Meas delay/1', 'RT_y_ems/1');
L(mdl, 'Meas delay/1', 'RT_y_mppt/1');
L(mdl, 'Meas delay/1', 'RT_y_ctrl/1');

%% ---------------------------------------------------------------- logging
add_block('simulink/Sinks/To Workspace', [mdl '/log y'], 'VariableName', 'ylog', ...
    'SaveFormat', 'Timeseries', 'Decimation', 'P.logDec', 'Position', [1700 300 1780 330]);
L(mdl, 'Three-Port Converter (Simscape Electrical)/1', 'log y/1');
add_block('simulink/Sinks/To Workspace', [mdl '/log ems'], 'VariableName', 'emslog', ...
    'SaveFormat', 'Timeseries', 'Position', [940 30 1020 60]);
L(mdl, 'EMS mode logic/1', 'log ems/1');
add_block('simulink/Sinks/To Workspace', [mdl '/log fuzzy'], 'VariableName', 'pblog', ...
    'SaveFormat', 'Timeseries', 'Position', [720 220 800 250]);
L(mdl, 'Fuzzy EMS/1', 'log fuzzy/1');
add_block('simulink/Sinks/To Workspace', [mdl '/log duty'], 'VariableName', 'dlog', ...
    'SaveFormat', 'Timeseries', 'Decimation', '10', 'Position', [1250 220 1330 250]);
L(mdl, 'Mode controllers/1', 'log duty/1');
add_block('simulink/Sinks/To Workspace', [mdl '/log Vref'], 'VariableName', 'vreflog', ...
    'SaveFormat', 'Timeseries', 'Position', [990 420 1070 450]);
L(mdl, 'MPPT and curtailment/1', 'log Vref/1');

% full-resolution switching waveforms in short windows (Fig. 4 style)
mlf(mdl, 'Capture window', ...
    ['function en = capture(t, P)' nl 'en = false;' nl ...
     'for k = 1:numel(P.waveT)' nl ...
     '    if t >= P.waveT(k) && t < P.waveT(k) + P.waveLen' nl ...
     '        en = true;' nl '    end' nl 'end' nl 'end'], [1480 600 1580 640]);
L(mdl, 'Clock/1', 'Capture window/1');
add_block('simulink/Signal Routing/Selector', [mdl '/sel wave'], ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 4 5 6 9]', ...
    'InputPortWidth', 'P.ny', 'Position', [1700 380 1740 410]);
L(mdl, 'Three-Port Converter (Simscape Electrical)/1', 'sel wave/1');
add_block('simulink/Signal Routing/Mux', [mdl '/mux wave'], 'Inputs', '3', ...
    'Position', [1780 370 1785 470]);
L(mdl, 'sel wave/1', 'mux wave/1');
L(mdl, 'PWM (Table I)/1', 'mux wave/2');
L(mdl, 'RT_d_pwm/1', 'mux wave/3');
ws = [mdl '/Waveform capture'];
add_block('simulink/Ports & Subsystems/Enabled Subsystem', ws, 'Position', [1830 400 1910 450]);
delete_line(ws, 'In1/1', 'Out1/1');
delete_block([ws '/Out1']);
add_block('simulink/Sinks/To Workspace', [ws '/to wave'], 'VariableName', 'wavelog', ...
    'SaveFormat', 'Timeseries', 'Position', [200 40 280 70]);
add_line(ws, 'In1/1', 'to wave/1');
L(mdl, 'mux wave/1', 'Waveform capture/1');
add_line(mdl, 'Capture window/1', 'Waveform capture/Enable', 'autorouting', 'on');

%% ----------------------------------------------------------------- scopes
addRT(mdl, 'RT_scope', 'P.Tscope', [1700 520 1740 550]);
L(mdl, 'Three-Port Converter (Simscape Electrical)/1', 'RT_scope/1');
% scope name                         signals (indices of y)
scopes = { 'Scope Power flow',           '[25 26 27 17]';   % Ppv Pbat(+dis) Pev Pelz (W)
           'Scope PV port',              '[19 2]';          % Vpv Ipv
           'Scope DC bus and EV',        '[22 23 24]';      % Vbus Iev vC1
           'Scope Station battery',      '[7 21 8]';        % Vb iL2 SOC
           'Scope EV battery SOC',       '11';
           'Scope Electrolyzer H2',      '13' };            % NL/min
for k = 1:size(scopes,1)
    yk = 580 + (k-1)*70;
    sel = sprintf('sel scope %d', k);
    add_block('simulink/Signal Routing/Selector', [mdl '/' sel], ...
        'IndexOptions', 'Index vector (dialog)', 'Indices', scopes{k,2}, ...
        'InputPortWidth', 'P.ny', 'Position', [1790 yk 1830 yk+30]);
    L(mdl, 'RT_scope/1', [sel '/1']);
    add_block('simulink/Sinks/Scope', [mdl '/' scopes{k,1}], 'Position', [1870 yk-5 1910 yk+35]);
    L(mdl, [sel '/1'], [scopes{k,1} '/1']);
end
add_block('simulink/Signal Routing/Selector', [mdl '/sel mode'], ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '1', ...
    'InputPortWidth', '8', 'Position', [940 90 970 120]);
L(mdl, 'EMS mode logic/1', 'sel mode/1');
add_block('simulink/Sinks/Scope', [mdl '/Scope Operating mode'], 'Position', [1000 85 1040 125]);
L(mdl, 'sel mode/1', 'Scope Operating mode/1');

%% ------------------------------------------------------------ annotations
note(mdl, [30 230 680 520], sprintf([ ...
    'Operating modes (patent claim 1)  [paper Table I mode]\n' ...
    '  1  PV -> EV                    [mode 1]   S1\n' ...
    '  2  PV -> station battery       [mode 5]   S1, S4 (DC bus at 48 V)\n' ...
    '  3  PV -> EV + battery          [mode 4]   S1, S4\n' ...
    '  4  battery -> EV               [mode 2]   S2 / S4 sync.\n' ...
    '  5  PV + battery -> EV          [mode 3]   S1, S2+S3\n' ...
    '  6  PV -> electrolyzer          (aux load, battery = bus slack)\n' ...
    '  0  idle / full curtailment\n\n' ...
    'Fuzzy EMS inputs : Pnet = (Pav - Pev)/Prated , SOC of station battery\n' ...
    'Fuzzy EMS output : battery power command (+charge / -discharge)\n' ...
    'Surplus PV -> electrolyzer (claim 2) or curtailed (claim 3)\n\n' ...
    'Parameters: TPC_params.m   (P struct, emsFIS)\n' ...
    'Rates: plant %.0f ns, control %.0f us, MPPT %.1f ms, EMS %.0f ms'], ...
    P.Ts*1e9, P.Tctrl*1e6, P.Tmppt*1e3, P.Tems*1e3));

%% ------------------------------------------------------------------ save
set_param(mdl, 'ZoomFactor', 'FitSystem');
save_system(mdl);
fprintf('\nModel %s.slx created (fuzzy block: %s).\n', mdl, ...
    ternary(fisOK, 'Fuzzy Logic Toolbox', 'built-in Mamdani fallback'));
fprintf('Run:  mdlName = ''%s''; run_TPC_simulation\n', mdl);

%% ======================================================================
%  local helper functions
%% ======================================================================
function s = nl
s = newline;
end

function p = findFuzzyBlock()
% library path of the Fuzzy Logic Controller block (location differs between releases)
p = '';
for lib = {'fuzblock', 'fuzzylib', 'fuzzy_lib', 'flclib'}
    try
        load_system(lib{1});
    catch
        continue
    end
    f = find_system(lib{1}, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', 'Fuzzy Logic Controller');
    if isempty(f)
        f = find_system(lib{1}, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'RegExp', 'on', 'Name', '^Fuzzy Logic Controller$');
    end
    if ~isempty(f)
        p = f{1}; return
    end
end
% last resort: search every loaded library
libs = find_system('type', 'block_diagram', 'BlockDiagramType', 'library');
for k = 1:numel(libs)
    f = find_system(libs{k}, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', 'Fuzzy Logic Controller');
    if ~isempty(f), p = f{1}; return, end
end
error('Fuzzy Logic Controller block not found in the installed libraries.');
end

function L(sys, src, dst)
add_line(sys, src, dst, 'autorouting', 'on');
end

function addRT(sys, name, Ts, pos)
add_block('simulink/Signal Attributes/Rate Transition', [sys '/' name], ...
    'Position', pos, 'OutPortSampleTime', Ts);
trySet([sys '/' name], 'Integrity', 'on');
trySet([sys '/' name], 'Deterministic', 'off');
end

function blk = mlf(sys, name, code, pos)
% MATLAB Function block with code; the struct P is a non-tunable parameter
blk = [sys '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
done = false;
try
    cfg = get_param(blk, 'MATLABFunctionConfiguration');
    cfg.FunctionScript = code;
    done = true;
catch
end
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
if ~done
    ch.Script = code;
end
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'P');
if ~isempty(d)
    d.Scope = 'Parameter';
    try
        d.Tunable = false;
    catch
    end
end
end

function trySet(obj, prm, val)
try
    set_param(obj, prm, val);
catch
end
end

function note(sys, pos, txt)
try
    a = Simulink.Annotation(sys, txt);
    a.Position = pos;
    a.FontSize = 11;
    a.HorizontalAlignment = 'left';
catch
end
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end

%% ======================================================================
%  Simscape Electrical power stage
%% ======================================================================
function buildSimscapePlant(mdl, name, pos)
% Creates the subsystem  <name>  with inputs  g [4], scn [5], ems [8]  and
% output  y [27]  (same interface as the MATLAB-Function plant).
ss = [mdl '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', ss, 'Position', pos);
delete_line(ss, 'In1/1', 'Out1/1');
delete_block([ss '/In1']); delete_block([ss '/Out1']);
add_block('simulink/Sources/In1', [ss '/g'],   'Position', [30 860 60 874]);
add_block('simulink/Sources/In1', [ss '/scn'], 'Position', [30 960 60 974]);
add_block('simulink/Sources/In1', [ss '/ems'], 'Position', [30 1000 60 1014]);
add_block('simulink/Sinks/Out1',  [ss '/y'],   'Position', [1300 960 1330 974]);

% ---------------- library blocks ----------------
LR   = libBlock({'fl_lib/Electrical/Electrical Elements/Resistor'}, 'fl_lib', 'Resistor');
LC   = libBlock({'fl_lib/Electrical/Electrical Elements/Capacitor'}, 'fl_lib', 'Capacitor');
LL   = libBlock({'fl_lib/Electrical/Electrical Elements/Inductor'}, 'fl_lib', 'Inductor');
LREF = libBlock({'fl_lib/Electrical/Electrical Elements/Electrical Reference'}, 'fl_lib', 'Electrical Reference');
LCVS = libBlock({'fl_lib/Electrical/Electrical Sources/Controlled Voltage Source'}, 'fl_lib', 'Controlled Voltage Source');
LCCS = libBlock({'fl_lib/Electrical/Electrical Sources/Controlled Current Source'}, 'fl_lib', 'Controlled Current Source');
LIS  = libBlock({'fl_lib/Electrical/Electrical Sensors/Current Sensor'}, 'fl_lib', 'Current Sensor');
LVS  = libBlock({'fl_lib/Electrical/Electrical Sensors/Voltage Sensor'}, 'fl_lib', 'Voltage Sensor');
LMOS = libBlock({'ee_lib/Semiconductors & Converters/MOSFET (Ideal, Switching)'}, 'ee_lib', 'MOSFET (Ideal, Switching)');
LDIO = libBlock({'ee_lib/Semiconductors & Converters/Diode'}, 'ee_lib', 'Diode');
LSOL = libBlock({'nesl_utility/Solver Configuration'}, 'nesl_utility', 'Solver Configuration');
LS2P = libBlock({'nesl_utility/Simulink-PS Converter'}, 'nesl_utility', 'Simulink-PS Converter');
LP2S = libBlock({'nesl_utility/PS-Simulink Converter'}, 'nesl_utility', 'PS-Simulink Converter');

% ---------------- solver ----------------
el(ss, LSOL, 'Solver Configuration', [60 520], '');
setPrm([ss '/Solver Configuration'], {'UseLocalSolver'}, 'on');
setPrm([ss '/Solver Configuration'], {'LocalSolverChoice'}, evalin('base', 'P.sscSolver'));
setPrm([ss '/Solver Configuration'], {'LocalSolverSampleTime'}, 'P.Ts');

% ---------------- power circuit (paper Fig. 3) ----------------
% PV array: controlled current source + input capacitor
el(ss, LCCS, 'PV array (I = f(V,G,T))', [60 120], 'up');
el(ss, LC,   'Cin', [150 120], 'down', {'c','P.Cin','F'; 'r','0.001','Ohm'});
initV([ss '/Cin'], 'P.Vpv0');
el(ss, LIS,  'iL1 sensor', [220 40], '');
el(ss, LL,   'L1', [300 40], '', {'l','P.L1','H'; 'r','P.RL1','Ohm'});
% S1 with body diode, D1, D2
mos(ss, LMOS, LDIO, LCVS, 'S1', [400 150]);
el(ss, LDIO, 'D1', [480 40], '', diodePrm('P.Vf_D', 'P.Rd_D'));
el(ss, LC,   'C1', [570 120], 'down', {'c','P.C1','F'; 'r','P.Resr1','Ohm'});
mos(ss, LMOS, LDIO, LCVS, 'S3', [570 260]);
el(ss, LDIO, 'D2', [680 40], '', diodePrm('P.Vf_D', 'P.Rd_D'));
el(ss, LC,   'C2', [800 120], 'down', {'c','P.C2','F'; 'r','P.Resr2','Ohm'});
initV([ss '/C2'], 'P.vC2_0');
% battery port: OCV + internal resistance + L2, S2, S4
el(ss, LCVS, 'Battery OCV', [150 420], 'down');
el(ss, LR,   'Rb', [220 360], '', {'R','P.Rb','Ohm'});
el(ss, LIS,  'iL2 sensor', [300 360], '');
el(ss, LL,   'L2', [400 360], '', {'l','P.L2','H'; 'r','P.RL2','Ohm'});
mos(ss, LMOS, LDIO, LCVS, 'S2', [570 470]);
mos(ss, LMOS, LDIO, LCVS, 'S4', [690 330]);
% EV port: sensor, blocking diode (charger output), Rev, EV OCV
el(ss, LIS,  'Iev sensor', [900 40], '');
el(ss, LDIO, 'EV diode', [980 40], '', diodePrm('0.01', 'P.Rev'));   % Simscape needs Vf > 0
el(ss, LCVS, 'EV battery OCV', [1070 120], 'down');
% electrolyzer: controlled current sink on the DC bus
el(ss, LCCS, 'Electrolyzer load', [1170 120], 'down');
% voltage sensors
el(ss, LVS, 'Vpv sensor',  [150 220], 'down');
el(ss, LVS, 'vC1 sensor',  [650 140], 'down');
el(ss, LVS, 'Vbus sensor', [860 220], 'down');
el(ss, LVS, 'Vb sensor',   [250 450], 'down');
% grounds
gnds = {'GND pv',[60 220]; 'GND cin',[150 200]; 'GND c2',[800 200]; 'GND bat',[150 510]; ...
        'GND ev',[1070 210]; 'GND elz',[1170 210]; 'GND vpv',[150 300]; 'GND vbus',[860 300]; ...
        'GND vb',[250 530]; 'GND solver',[60 600]};
for k = 1:size(gnds,1)
    el(ss, LREF, gnds{k,1}, gnds{k,2}, '');
end

% ---------------- wiring (node by node) ----------------
% the Solver Configuration must sit on the circuit itself (each Electrical
% Reference is a separate connection point, not a shared ground wire)
W(ss,'Solver Configuration','any','GND solver','any');
% PV node
W(ss,'PV array (I = f(V,G,T))','-','GND pv','any');        % the source pushes current out of its + port
W(ss,'PV array (I = f(V,G,T))','+','Cin','+');
W(ss,'Cin','-','GND cin','any');
W(ss,'Cin','+','iL1 sensor','+');
W(ss,'iL1 sensor','-','L1','+');
W(ss,'Cin','+','Vpv sensor','+');   W(ss,'Vpv sensor','-','GND vpv','any');
% node A
W(ss,'L1','-','S1','D');
W(ss,'S1','D','D1','+');
% node B
W(ss,'D1','-','C1','+');
W(ss,'D1','-','D2','+');
W(ss,'C1','+','vC1 sensor','+');  W(ss,'C1','-','vC1 sensor','-');
% node M
W(ss,'C1','-','S3','D');
% node N
W(ss,'L2','-','S3','S');
W(ss,'S3','S','S2','D');
W(ss,'S3','S','S4','S');
% node O (DC bus / EV port)
W(ss,'D2','-','C2','+');
W(ss,'C2','+','S4','D');
W(ss,'C2','+','Iev sensor','+');
W(ss,'C2','+','Electrolyzer load','-');                   % sink: current enters at - , leaves at + to ground
W(ss,'C2','+','Vbus sensor','+');
W(ss,'Iev sensor','-','EV diode','+');
W(ss,'EV diode','-','EV battery OCV','+');
% grounds of the power circuit
W(ss,'C2','-','GND c2','any');
W(ss,'C2','-','Solver Configuration','any');       % solver on the power circuit
W(ss,'S1','S','GND c2','any');
W(ss,'S2','S','GND c2','any');
W(ss,'EV battery OCV','-','GND ev','any');
W(ss,'Electrolyzer load','+','GND elz','any');
W(ss,'Vbus sensor','-','GND vbus','any');
% battery
W(ss,'Battery OCV','+','Rb','+');
W(ss,'Battery OCV','-','GND bat','any');
W(ss,'Rb','-','iL2 sensor','+');
W(ss,'Rb','-','Vb sensor','+');  W(ss,'Vb sensor','-','GND vb','any');
W(ss,'iL2 sensor','-','L2','+');

% ---------------- Simulink <-> Simscape interface ----------------
% gate signals
add_block('simulink/Math Operations/Gain', [ss '/Gate driver gain'], 'Gain', 'P.Vgate', ...
    'Position', [100 850 140 880]);
add_block('simulink/Signal Routing/Demux', [ss '/gates'], 'Outputs', '4', 'Position', [180 830 185 900]);
add_line(ss, 'g/1', 'Gate driver gain/1', 'autorouting', 'on');
add_line(ss, 'Gate driver gain/1', 'gates/1', 'autorouting', 'on');
sw = {'S1','S2','S3','S4'};
for k = 1:4
    cv = sprintf('PS %s gate', sw{k});
    el(ss, LS2P, cv, [240 800+40*k], '');
    noFilter([ss '/' cv]);
    setPrm([ss '/' cv], {'Unit'}, 'V', true);
    add_line(ss, sprintf('gates/%d', k), [cv '/1'], 'autorouting', 'on');
    gateTarget = getappdata(0, ['TPC_gate_' sw{k}]);      % set by mos()
    W(ss, cv, 'any', gateTarget{1}, gateTarget{2});
end

% sensor readings -> measurement / source-model block
sens = {'Vpv sensor','V'; 'iL1 sensor','A'; 'iL2 sensor','A'; 'vC1 sensor','V'; ...
        'Vbus sensor','V'; 'Iev sensor','A'; 'Vb sensor','V'};
add_block('simulink/Signal Routing/Mux', [ss '/meas mux'], 'Inputs', '7', 'Position', [560 830 565 1010]);
for k = 1:7
    cv = sprintf('Sim %s', sens{k,1});
    el(ss, LP2S, cv, [460 820+25*k], '');
    setPrm([ss '/' cv], {'Unit'}, sens{k,2}, true);
    W(ss, sens{k,1}, 'ps', cv, 'any');
    add_line(ss, [cv '/1'], sprintf('meas mux/%d', k), 'autorouting', 'on');
end
add_block('simulink/Discrete/Unit Delay', [ss '/meas delay'], 'SampleTime', 'P.Ts', ...
    'InitialCondition', '[P.Vpv0; 0; 0; 0; P.vC2_0; 0; P.Vb_ocv0 + P.Vb_ocvk*P.SOCb0/100]', ...
    'Position', [610 900 650 940]);
add_line(ss, 'meas mux/1', 'meas delay/1', 'autorouting', 'on');
mlf(ss, 'Measurements and source models', ...
    ['function [y, cmd] = meas(m, scn, ems, P)' newline ...
     '% m = [Vpv iL1 iL2 vC1 Vbus Iev Vb] ; cmd = [Ipv OCVb OCVev Ielz]' newline ...
     '[y, cmd] = tpc_ssc_meas(m, [scn(1); scn(2); scn(3); ems(6)], P);' newline ...
     'end' newline fileread('tpc_ssc_meas.m')], [700 880 900 1040]);
add_line(ss, 'meas delay/1', 'Measurements and source models/1', 'autorouting', 'on');
add_line(ss, 'scn/1', 'Measurements and source models/2', 'autorouting', 'on');
add_line(ss, 'ems/1', 'Measurements and source models/3', 'autorouting', 'on');
add_line(ss, 'Measurements and source models/1', 'y/1', 'autorouting', 'on');
add_block('simulink/Signal Routing/Demux', [ss '/cmd'], 'Outputs', '4', 'Position', [960 990 965 1080]);
add_line(ss, 'Measurements and source models/2', 'cmd/1', 'autorouting', 'on');
tgt = {'PV array (I = f(V,G,T))', 'Battery OCV', 'EV battery OCV', 'Electrolyzer load'};
unt = {'A', 'V', 'V', 'A'};
for k = 1:4
    cv = sprintf('PS cmd %d', k);
    el(ss, LS2P, cv, [1010 960+30*k], '');
    noFilter([ss '/' cv]);
    setPrm([ss '/' cv], {'Unit'}, unt{k}, true);
    add_line(ss, sprintf('cmd/%d', k), [cv '/1'], 'autorouting', 'on');
    W(ss, cv, 'any', tgt{k}, 'ps');
end
end

function mos(ss, LMOS, LDIO, LCVS, nm, xy)
% MOSFET + explicit body diode + gate driver (if the gate is electrical)
blk = [ss '/' nm];
el(ss, LMOS, nm, xy, '');
setPrm(blk, {'Ron','R_on','R_DS_on','RDS_on','Rds_on','R_DS','Rds','R_ds'}, 'P.Ron');
setPrm(blk, {'Goff','G_off'}, '1/P.Roff');
setPrm(blk, {'Vth','V_th'}, '0.5');
el(ss, LDIO, [nm ' body diode'], [xy(1)+70 xy(2)], 'up', diodePrm('P.Vf_b', 'P.Rd_b'));
W(ss, [nm ' body diode'], '+', nm, 'S');
W(ss, [nm ' body diode'], '-', nm, 'D');
if isElectrical(blk, 'G')
    drv = [nm ' gate drive'];
    el(ss, LCVS, drv, [xy(1)-70 xy(2)+10], 'down');
    W(ss, drv, '+', nm, 'G');
    W(ss, drv, '-', nm, 'S');
    setappdata(0, ['TPC_gate_' nm], {drv, 'ps'});
else
    setappdata(0, ['TPC_gate_' nm], {nm, 'G'});
end
end

function p = diodePrm(vf, rd)
p = {'Vf', vf, 'V'; 'Ron', rd, 'Ohm'; 'Goff', '1/P.Roff', ''};
end

function el(ss, lib, nm, xy, orient, prm)
blk = [ss '/' nm];
add_block(lib, blk, 'Position', [xy(1) xy(2) xy(1)+40 xy(2)+40]);
if ~isempty(orient)
    set_param(blk, 'Orientation', orient);
end
if nargin > 5
    for k = 1:size(prm,1)
        setPrm(blk, {prm{k,1}}, prm{k,2});
        if ~isempty(prm{k,3})
            setPrm(blk, {[prm{k,1} '_unit']}, prm{k,3}, true);
        end
    end
end
end

function initV(blk, val)
% initial capacitor voltage (Simscape variable initialisation)
setPrm(blk, {'vc_specify'}, 'on', true);
setPrm(blk, {'vc_priority'}, 'High', true);
setPrm(blk, {'vc'}, val, true);
setPrm(blk, {'vc_unit'}, 'V', true);
end

function noFilter(blk)
% Simulink-PS converter without input filtering (gate edges must be sharp)
if ~setPrm(blk, {'FilteringAndDerivatives'}, 'zero', true)
    setPrm(blk, {'InputFilterTimeConstant'}, '1e-9', true);
end
end

function ok = setPrm(blk, names, val, quiet)
% set the first existing dialog parameter among names
if nargin < 4, quiet = false; end
ok = false;
dp = fieldnames(get_param(blk, 'DialogParameters'));
for k = 1:numel(names)
    hit = find(strcmp(dp, names{k}), 1);
    if isempty(hit), hit = find(strcmpi(dp, names{k}), 1); end
    if ~isempty(hit)
        try
            set_param(blk, dp{hit}, val); ok = true; return
        catch ME
            if ~quiet
                warning('TPC:param', '%s: could not set %s = %s (%s)', blk, dp{hit}, val, ME.message);
            end
        end
    end
end
if ~quiet
    warning('TPC:param', '%s: none of the parameters {%s} exists - default kept.\n   Available parameters: %s', ...
        blk, strjoin(names, ', '), strjoin(dp', ', '));
end
end

function W(ss, b1, k1, b2, k2)
% connect two physical ports, found by role: '+', '-', 'D', 'S', 'G', 'ps', 'any'
B1 = [ss '/' b1]; B2 = [ss '/' b2];
simscape.addConnection(B1, portName(B1, k1), B2, portName(B2, k2), 'autorouting', 'smart');
end

function tf = isElectrical(blk, key)
props = simscape.connectionPortProperties(blk);
nm = portName(blk, key);
tf = false;
for k = 1:numel(props)
    if strcmp(char(props(k).Name), nm)
        tf = contains(lower(evalc('disp(props(k).Type)')), 'electrical');
    end
end
end

function nm = portName(blk, key)
props = simscape.connectionPortProperties(blk);
names = arrayfun(@(p) char(p.Name), props, 'UniformOutput', false);
labels = cell(size(names));
for k = 1:numel(props)
    lb = props(k).Label;
    if isstring(lb) && ismissing(lb), labels{k} = ''; else, labels{k} = char(lb); end
end
switch key
    case '+',  c = {'p','+','pos','positive','head','A','anode'};
    case '-',  c = {'n','-','neg','negative','tail','K','C','cathode'};
    case 'D',  c = {'D','d','drain'};
    case 'S',  c = {'S','s','source'};
    case 'G',  c = {'G','g','gate'};
    case 'any'
        nm = names{1}; return
    case 'ps'
        for k = 1:numel(props)
            if ~contains(lower(evalc('disp(props(k).Type)')), 'electrical')
                nm = names{k}; return
            end
        end
        c = {'I','V'};
end
for k = 1:numel(c)
    hit = find(strcmp(names, c{k}), 1);
    if isempty(hit), hit = find(strcmp(labels, c{k}), 1); end
    if ~isempty(hit), nm = names{hit}; return, end
end
for k = 1:numel(c)
    hit = find(strcmpi(names, c{k}), 1);
    if ~isempty(hit), nm = names{hit}; return, end
end
list = strjoin(strcat(names(:)', ' (', labels(:)', ')'), ', ');
error('TPC:port', 'Block %s: no port for role "%s". Available ports: %s', blk, key, list);
end

function p = libBlock(cands, lib, name)
% library path of a block, with a search fallback if the library was reorganised
for k = 1:numel(cands)
    if getSimulinkBlockHandle(cands{k}, true) > 0
        p = cands{k}; return
    end
end
load_system(lib);
f = find_system(lib, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', name);
if isempty(f)
    error('TPC:lib', 'Block "%s" not found in library %s.', name, lib);
end
p = f{1};
end

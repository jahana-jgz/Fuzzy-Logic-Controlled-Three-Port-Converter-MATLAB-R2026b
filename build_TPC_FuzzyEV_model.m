%% build_TPC_FuzzyEV_model.m
% Builds the Simulink model  TPC_FuzzyEV_R2026b.slx  from scratch.
%
%   Fuzzy Logic-Controlled Three-Port Converter for Off-Grid Solar EV
%   Charging with Comprehensive Energy Utilization
%   (power stage = TPC of Ahmadian, Abbasi & Kashani, IEEE TIE 2026, Fig. 3)
%
% Why a builder script?  The Specialized Power Systems library (powergui,
% Mosfet, PV Array, Battery ... used in the old R2022a model) was removed
% from Simscape Electrical in R2026a, so the old .slx cannot be opened in
% R2026b. This model needs ONLY:
%     * Simulink
%     * Fuzzy Logic Toolbox   (optional - a built-in Mamdani fallback is used
%                              automatically when the toolbox is missing)
% The converter is a switching-level circuit model (ideal MOSFETs + body
% diodes, PWL diodes, L1/L2/C1/C2/Cin, PV single-diode model, batteries,
% electrolyzer) solved by nodal analysis inside a MATLAB Function block.
%
% Usage (from this folder):
%     build_TPC_FuzzyEV_model          % builds + saves the .slx
%     run_TPC_simulation               % runs scenarios A and B and plots

here = fileparts(mfilename('fullpath'));
if ~isempty(here), cd(here); end
if ~exist('scenarioID','var'), scenarioID = 'A'; end
TPC_params;                                    % -> P, emsFIS

mdl = 'TPC_FuzzyEV_R2026b';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl);
open_system(mdl);

%% ------------------------------------------------------------------ config
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'P.Ts', 'StopTime', 'P.Tstop', ...
    'EnableMultiTasking', 'off', 'AutoInsertRateTranBlk', 'off', ...
    'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'off', 'SaveOutput', 'off', ...
    'SaveState', 'off', 'SignalLogging', 'off');
trySet(mdl, 'SimCompilerOptimization', 'on');
trySet(mdl, 'SimulationMode', 'normal');
set_param(mdl, 'InitFcn', ...
    'if ~exist(''P'',''var'') || ~exist(''emsFIS'',''var''), TPC_params; end');
trySet(mdl, 'Description', ['Fuzzy logic-controlled three-port converter ' ...
    '(Ahmadian et al., IEEE TIE 2026) for off-grid solar EV charging with ' ...
    'station battery, electrolyzer and curtailment. Built by build_TPC_FuzzyEV_model.m']);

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
mlf(mdl, 'Three-Port Converter + PV + Batteries + EV + Electrolyzer', ...
    ['function y = power_stage(g, scn, ems, P)' nl ...
     '% switching model of the TPC (paper Fig. 3) and its sources/loads' nl ...
     'y = tpc_plant([g(1); g(2); g(3); g(4); scn(1); scn(2); scn(3); ems(6)], P);' nl ...
     'end' nl fileread('tpc_plant.m')], [1480 290 1620 480]);
L(mdl, 'PWM (Table I)/1', 'Three-Port Converter + PV + Batteries + EV + Electrolyzer/1');
L(mdl, 'Scenario/1', 'RT_scn_plant/1');
L(mdl, 'RT_scn_plant/1', 'Three-Port Converter + PV + Batteries + EV + Electrolyzer/2');
L(mdl, 'EMS mode logic/1', 'RT_ems_plant/1');
L(mdl, 'RT_ems_plant/1', 'Three-Port Converter + PV + Batteries + EV + Electrolyzer/3');
L(mdl, 'Three-Port Converter + PV + Batteries + EV + Electrolyzer/1', 'Meas delay/1');
L(mdl, 'Meas delay/1', 'RT_y_ems/1');
L(mdl, 'Meas delay/1', 'RT_y_mppt/1');
L(mdl, 'Meas delay/1', 'RT_y_ctrl/1');

%% ---------------------------------------------------------------- logging
add_block('simulink/Sinks/To Workspace', [mdl '/log y'], 'VariableName', 'ylog', ...
    'SaveFormat', 'Timeseries', 'Decimation', 'P.logDec', 'Position', [1700 300 1780 330]);
L(mdl, 'Three-Port Converter + PV + Batteries + EV + Electrolyzer/1', 'log y/1');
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
L(mdl, 'Three-Port Converter + PV + Batteries + EV + Electrolyzer/1', 'sel wave/1');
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
L(mdl, 'Three-Port Converter + PV + Batteries + EV + Electrolyzer/1', 'RT_scope/1');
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
fprintf('Run  run_TPC_simulation  to simulate scenarios A and B.\n');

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

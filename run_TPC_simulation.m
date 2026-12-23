%% run_TPC_simulation.m
% Simulates the fuzzy logic-controlled three-port converter for scenarios
% A and B and produces the result figures (saved to ./results).
%
%  Scenario A (station battery 60 % SOC)
%     0.0-0.5 s  1000 W/m2, EV 150 W           -> mode 3  PV -> EV + battery
%     0.5-1.0 s   400 W/m2, EV 150 W           -> mode 5  PV + battery -> EV
%     1.0-1.5 s    50 W/m2, EV 150 W           -> mode 4  battery -> EV
%     1.5-2.0 s  1000 W/m2, EV unplugged       -> mode 2  PV -> battery (+ H2)
%     2.0-2.5 s  1000 W/m2, EV 100 W, no elz.  -> mode 3
%  Scenario B (station battery full, 92 % SOC)
%     0.0-0.5 s  EV 150 W, electrolyzer ON     -> mode 1  PV -> EV, surplus -> H2
%     0.5-1.0 s  EV 150 W, electrolyzer OFF    -> mode 1  with PV curtailment
%     1.0-1.5 s  EV unplugged, electrolyzer ON -> mode 6  PV -> electrolyzer
%     1.5-2.0 s  nothing to supply             -> mode 0  full curtailment
%     2.0-2.5 s   500 W/m2, EV 150 W           -> mode 5  PV + battery -> EV

% choose the model:  mdlName = 'TPC_FuzzyEV_Simscape_R2026b'; run_TPC_simulation
if exist('mdlName', 'var'), mdl = mdlName; else, mdl = 'TPC_FuzzyEV_R2026b'; end
here = fileparts(mfilename('fullpath'));
if ~isempty(here), cd(here); end
if ~exist([mdl '.slx'], 'file')
    if contains(mdl, 'Simscape'), build_TPC_FuzzyEV_Simscape; else, build_TPC_FuzzyEV_model; end
end
if contains(mdl, 'Simscape'), resDir = 'results_simscape'; else, resDir = 'results'; end
if ~exist(resDir, 'dir'), mkdir(resDir); end
if ~exist('scenarioList', 'var'), scenarioList = {'A', 'B'}; end

for iScn = 1:numel(scenarioList)
    scenarioID = scenarioList{iScn};
    TPC_params;
    load_system(mdl);
    fprintf('Simulating scenario %s (%.1f s, step %.0f ns) ...\n', scenarioID, P.Tstop, P.Ts*1e9);
    tic; out = sim(mdl); fprintf('   done in %.0f s\n', toc);

    R = struct();
    [R.t,  R.y]   = ts2mat(out.ylog);
    [R.te, R.ems] = ts2mat(out.emslog);
    [R.tf, R.pb]  = ts2mat(out.pblog);
    [R.tv, R.vref]= ts2mat(out.vreflog);
    [R.td, R.d]   = ts2mat(out.dlog);
    [R.tw, R.w]   = ts2mat(out.wavelog);
    R.P = P; R.scenario = scenarioID; R.resDir = resDir;
    save(fullfile(resDir, ['sim_' scenarioID '.mat']), 'R', '-v7.3');
    plotResults(R);
    printSummary(R);
end

%% ======================================================================
function [t, d] = ts2mat(ts)
t = ts.Time(:);
d = squeeze(ts.Data);
if size(d,1) ~= numel(t), d = d.'; end
end

function plotResults(R)
P = R.P; y = R.y; t = R.t; s = R.scenario;
modeNames = {'0 idle/curtail','1 PV\rightarrowEV','2 PV\rightarrowBat', ...
             '3 PV\rightarrowEV+Bat','4 Bat\rightarrowEV','5 PV+Bat\rightarrowEV', ...
             '6 PV\rightarrowH_2'};
G = zeros(size(R.te));
for k = 1:numel(R.te), sc = tpc_scenario(R.te(k), P); G(k) = sc(1); end
evConn = zeros(size(R.te));
for k = 1:numel(R.te), sc = tpc_scenario(R.te(k), P); evConn(k) = sc(3); end

f = figure('Name', ['Scenario ' s ' - overview'], 'Color', 'w', 'Position', [50 50 1300 900]);
tl = tiledlayout(f, 4, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Scenario %s: fuzzy EMS + three-port converter (station battery SOC_0 = %g %%)', s, P.SOCb0));

nexttile; stairs(R.te, R.ems(:,1), 'LineWidth', 1.5); hold on;
yyaxis right; plot(R.te, G, '--'); ylabel('G (W/m^2)');
yyaxis left; ylim([-0.5 6.5]); yticks(0:6); yticklabels(modeNames);
title('(a) Operating mode selected by the EMS'); grid on; xlabel('t (s)');

nexttile; plot(t, y(:,25), t, y(:,26), t, y(:,27), t, y(:,17), 'LineWidth', 1.2); hold on;
pav = zeros(size(R.te));
for k = 1:numel(R.te)
    sc = tpc_scenario(R.te(k), P); e = tpc_ems_inputs([sc(1) sc(2) sc(3) sc(4) 50], P); pav(k) = e(3);
end
plot(R.te, pav, 'k:', 'LineWidth', 1);
legend('P_{PV}', 'P_{bat} (+dis)', 'P_{EV}', 'P_{elz}', 'P_{PV,avail}', 'Location', 'best');
title('(b) Power flow (switching-period averages)'); ylabel('W'); grid on; xlabel('t (s)');

nexttile; plot(t, y(:,19), 'LineWidth', 1.2); hold on; plot(R.tv, R.vref, '--');
yyaxis right; plot(t, y(:,2)); ylabel('I_{PV} (A)');
yyaxis left; ylabel('V (V)'); legend('V_{PV}', 'V_{ref} (MPPT/CPG)', 'I_{PV}', 'Location', 'best');
title('(c) PV port: MPPT and curtailment'); grid on; xlabel('t (s)');

nexttile; plot(t, y(:,23), 'LineWidth', 1.2); hold on; stairs(R.te, R.ems(:,5), '--', 'LineWidth', 1.2);
stairs(R.te, evConn*0.2 - 0.3, 'k');
legend('I_{EV}', 'I_{EV,ref}', 'EV plugged (0/1 scaled)', 'Location', 'best');
title('(d) EV charging current'); ylabel('A'); grid on; xlabel('t (s)');

nexttile; plot(t, y(:,22), t, y(:,24), 'LineWidth', 1.2);
legend('V_{bus} = V_{C2}', 'V_{C1}', 'Location', 'best');
title('(e) DC bus (EV port) and power-sharing capacitor C1'); ylabel('V'); grid on; xlabel('t (s)');

nexttile; plot(t, y(:,21), 'LineWidth', 1.2); ylabel('i_{L2} = I_{bat} (A, +dis)');
yyaxis right; plot(t, y(:,8), 'LineWidth', 1.2); ylabel('SOC (%)');
title('(f) Station battery'); grid on; xlabel('t (s)');

nexttile; plot(R.tf, R.pb, 'LineWidth', 1.2); hold on;
stairs(R.te, R.ems(:,3)/P.Pb_max, '--'); stairs(R.te, -R.ems(:,4)/P.Pb_max, ':');
legend('fuzzy P_{b,cmd} (pu)', 'P_{ch}/P_{b,max}', '-P_{dis}/P_{b,max}', 'Location', 'best');
title('(g) Fuzzy EMS output'); grid on; xlabel('t (s)');

nexttile; plot(t, y(:,13), 'LineWidth', 1.2); ylabel('H_2 (NL/min)');
yyaxis right; stairs(R.te, R.ems(:,7), '--'); ylabel('P_{curtailed} (W)');
title('(h) Electrolyzer hydrogen production and curtailed PV power'); grid on; xlabel('t (s)');
exportgraphics(f, fullfile(R.resDir, ['overview_' s '.png']), 'Resolution', 150);

% ---------------- switching waveforms (paper Fig. 4 style) ----------------
if ~isempty(R.tw)
    nW = numel(P.waveT);
    f2 = figure('Name', ['Scenario ' s ' - switching waveforms'], 'Color', 'w', ...
        'Position', [80 80 1400 750]);
    tl2 = tiledlayout(f2, 3, nW, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl2, sprintf('Scenario %s: gate signals and inductor currents in each mode (5 switching periods)', s));
    for k = 1:nW
        idx = R.tw >= P.waveT(k) & R.tw < P.waveT(k) + P.waveLen;
        tt = (R.tw(idx) - P.waveT(k))*1e6; w = R.w(idx,:);
        m = round(median(w(:,13)));
        nexttile(k);
        for g = 1:4
            stairs(tt, w(:,5+g)*0.8 + (4-g), 'LineWidth', 1.2); hold on;
        end
        yticks(0.4:1:3.4); yticklabels({'S4','S3','S2','S1'}); ylim([-0.2 4]);
        title(sprintf('mode %d  (t = %.2f s)', m, P.waveT(k)));
        nexttile(nW + k); plot(tt, w(:,1), tt, w(:,2), 'LineWidth', 1.2); grid on;
        legend('i_{L1}', 'i_{L2}', 'Location', 'best'); ylabel('A');
        nexttile(2*nW + k); plot(tt, w(:,4), tt, w(:,3), 'LineWidth', 1.2); grid on;
        legend('v_{C2}', 'v_{C1}', 'Location', 'best'); ylabel('V'); xlabel('t (\mus)');
    end
    exportgraphics(f2, fullfile(R.resDir, ['waveforms_' s '.png']), 'Resolution', 150);
end

% ---------------- fuzzy surface ----------------
if strcmp(s, 'A') && evalin('base', 'exist(''emsFIS'',''var'') && ~isempty(emsFIS)')
    fis = evalin('base', 'emsFIS');
    f3 = figure('Name', 'Fuzzy EMS', 'Color', 'w', 'Position', [100 100 1300 380]);
    tiledlayout(f3, 1, 4, 'TileSpacing', 'compact');
    nexttile; plotmf(fis, 'input', 1); title('Input 1: P_{net} (pu)');
    nexttile; plotmf(fis, 'input', 2); title('Input 2: SOC (%)');
    nexttile; plotmf(fis, 'output', 1); title('Output: P_{bat} command (pu)');
    nexttile; gensurf(fis); title('Control surface'); view(-35, 30);
    exportgraphics(f3, fullfile(R.resDir, 'fuzzy_EMS.png'), 'Resolution', 150);
end
end

function printSummary(R)
P = R.P; y = R.y; t = R.t;
fprintf('\nScenario %s - averages over the last 0.2 s of each stage\n', R.scenario);
fprintf('  stage   mode   Ppv(W)  Pbat(W)  Pev(W)  Pelz(W)  Iev/ref(A)    Vbus(V)  H2(NL/min)\n');
tEnd = [P.scn(2:end,1); P.Tstop];
for k = 1:size(P.scn,1)
    w = t > tEnd(k) - 0.2 & t <= tEnd(k);
    we = R.te > tEnd(k) - 0.2 & R.te <= tEnd(k);
    fprintf('  %4.1f-%3.1f  %d   %7.1f  %7.1f  %7.1f  %7.1f  %5.2f/%5.2f  %7.2f  %6.3f\n', ...
        P.scn(k,1), tEnd(k), round(median(R.ems(we,1))), mean(y(w,25)), mean(y(w,26)), ...
        mean(y(w,27)), mean(y(w,17)), mean(y(w,23)), mean(R.ems(we,5)), mean(y(w,22)), mean(y(w,13)));
end
end

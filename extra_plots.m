%% extra_plots.m
% Additional presentation figures, made from the results saved by
% run_TPC_simulation (results/sim_A.mat and results/sim_B.mat):
%   1. PV I-V / P-V curves with the MPPT and curtailment operating points
%   2. Power balance and converter efficiency for every scenario stage
%   3. Zoomed mode transitions (dynamic response)
% Figures are saved to ./results as PNG files.

here = fileparts(mfilename('fullpath'));
if ~isempty(here), cd(here); end
if ~exist('resDir','var'), resDir = 'results'; end   % 'results_simscape' for the Simscape model
A = load(fullfile(resDir,'sim_A.mat')); A = A.R;
B = load(fullfile(resDir,'sim_B.mat')); B = B.R;
P = A.P;

%% 1. PV curves with operating points
V = linspace(0, P.pv_Voc*1.02, 600);
f1 = figure('Color','w','Position',[60 60 1150 420]);
subplot(1,2,1); hold on; grid on; subplot(1,2,2); hold on; grid on;
Gl = [1000 400 50];
for g = Gl
    I = pvIV(P, g, 25, V);
    subplot(1,2,1); plot(V, I, 'LineWidth', 1.3);
    subplot(1,2,2); plot(V, V.*I, 'LineWidth', 1.3, 'HandleVisibility','off');
    [pm, k] = max(V.*I); plot(V(k), pm, 'ko', 'MarkerFaceColor','k', 'HandleVisibility','off');
end
subplot(1,2,1); xlabel('V (V)'); ylabel('I (A)'); title('PV array I-V');
legend(arrayfun(@(g) sprintf('%d W/m^2', g), Gl, 'UniformOutput', false), 'Location','southwest'); ylim([0 9.5]);
subplot(1,2,2);
op = stageMeans(A); opB = stageMeans(B);
plot([op(1).Vpv op(2).Vpv], [op(1).Ppv op(2).Ppv], 'rp', 'MarkerSize', 14, 'MarkerFaceColor','r');
plot(opB(2).Vpv, opB(2).Ppv, 'gs', 'MarkerSize', 10, 'MarkerFaceColor','g');
legend('MPPT operating point (A)', 'curtailed operating point (B)', 'Location','northwest');
xlabel('V (V)'); ylabel('P (W)'); title('P-V curves, black = true MPP'); ylim([0 260]);
saveFig(f1, 'pv_operating_points');

%% 2. Power balance and efficiency
S = [stageMeans(A) stageMeans(B)];
lab = [arrayfun(@(k) sprintf('A%d m%d', k, op(k).mode),  1:numel(op),  'UniformOutput', false), ...
       arrayfun(@(k) sprintf('B%d m%d', k, opB(k).mode), 1:numel(opB), 'UniformOutput', false)];
uses = [[S.Pev]' [S.ch]' [S.Pelz]' [S.loss]' [S.Pcurt]'];
srcs = [[S.Ppv]' [S.dis]'];
f2 = figure('Color','w','Position',[60 60 1250 450]);
subplot(1,2,1);
x = 1:numel(S);
b1 = bar(x-0.2, uses, 0.38, 'stacked'); hold on;
b2 = bar(x+0.2, srcs, 0.38, 'stacked');
cols = [0.18 0.46 0.71; 0.44 0.68 0.28; 0.93 0.49 0.19; 0.5 0.5 0.5; 0.85 0.85 0.85];
for k = 1:5, set(b1(k), 'FaceColor', cols(k,:)); end
set(b2(1), 'FaceColor', [1 0.75 0]); set(b2(2), 'FaceColor', [0.33 0.51 0.21]);
set(gca, 'XTick', x, 'XTickLabel', lab); xtickangle(45); ylabel('W'); grid on;
legend([b1(:); b2(:)], {'EV charging','battery charging','electrolyzer','losses','curtailed PV', ...
    'from PV','from battery'}, 'Location','southoutside','NumColumns',4);
title('Power balance per stage (left bar: uses, right bar: sources)');
subplot(1,2,2);
eta = 100*[S.eta];
bar(x, eta, 'FaceColor', [0.17 0.34 0.59]); ylim([85 100]); grid on;
set(gca, 'XTick', x, 'XTickLabel', lab); xtickangle(45); ylabel('%');
title('Converter efficiency per stage');
for k = 1:numel(eta)
    if ~isnan(eta(k)), text(k, eta(k)+0.3, sprintf('%.1f', eta(k)), 'HorizontalAlignment','center'); end
end
saveFig(f2, 'power_balance_efficiency');

%% 3. Mode transitions
ev = {A, 0.5, 'A: 1000\rightarrow400 W/m^2 (mode 3\rightarrow5)';
      A, 1.5, 'A: EV unplugged (mode 4\rightarrow2)';
      B, 2.0, 'B: EV plugged at 500 W/m^2 (mode 0\rightarrow5)'};
f3 = figure('Color','w','Position',[60 60 1300 600]);
for j = 1:3
    R = ev{j,1}; tc = ev{j,2};
    w = R.t > tc-0.02 & R.t < tc+0.06; tt = (R.t(w)-tc)*1e3;
    we = R.te > tc-0.02 & R.te < tc+0.06; tte = (R.te(we)-tc)*1e3;
    subplot(2,3,j); plot(tt, R.y(w,[25 26 27 17]), 'LineWidth', 1.2); grid on;
    legend('P_{PV}','P_{bat}','P_{EV}','P_{elz}','Location','best'); ylabel('W'); title(ev{j,3});
    subplot(2,3,3+j); yyaxis left; plot(tt, R.y(w,22), 'LineWidth', 1.2); ylabel('V_{bus} (V)');
    yyaxis right; plot(tt, R.y(w,23), 'LineWidth', 1.2); hold on;
    stairs(tte, R.ems(we,5), '--'); ylabel('I_{EV}, I_{EV,ref} (A)'); grid on;
    xlabel('time from event (ms)');
end
saveFig(f3, 'mode_transitions');

%% 4. Summary table in the command window
fprintf('\n%-6s %-5s %8s %8s %8s %8s %8s %8s %7s\n', 'stage','mode','P_PV','P_dis','P_EV','P_ch','P_elz','P_curt','eta(%)');
for k = 1:numel(S)
    fprintf('%-6s %-5d %8.1f %8.1f %8.1f %8.1f %8.1f %8.1f %7.1f\n', strtok(lab{k}), S(k).mode, ...
        S(k).Ppv, S(k).dis, S(k).Pev, S(k).ch, S(k).Pelz, S(k).Pcurt, 100*S(k).eta);
end

%% ======================================================================
function I = pvIV(P, G, Tc, V)
q = 1.602176634e-19; kB = 1.380649e-23; Tk = Tc + 273.15;
Vt  = P.pv_n*kB*Tk/q*P.pv_Ns;  Vt0 = P.pv_n*kB*298.15/q*P.pv_Ns;
Iph = (P.pv_Isc + P.pv_kI*(Tc-25))*G/1000;
I0  = P.pv_Isc/(exp(P.pv_Voc/Vt0)-1)*(Tk/298.15)^3*exp(1.12*q/(P.pv_n*kB)*(1/298.15-1/Tk));
Vm = V/P.pv_Nser; Im = Iph*ones(size(Vm));
for k = 1:50
    e = exp((Vm + Im*P.pv_Rs)/Vt);
    f = Iph - I0*(e-1) - (Vm + Im*P.pv_Rs)/P.pv_Rp - Im;
    df = -I0*e*P.pv_Rs/Vt - P.pv_Rs/P.pv_Rp - 1;
    Im = Im - f./df;
end
I = max(Im,0)*P.pv_Np;
end

function S = stageMeans(R)
P = R.P; tEnd = [P.scn(2:end,1); P.Tstop];
for k = 1:size(P.scn,1)
    w  = R.t  > tEnd(k)-0.2 & R.t  <= tEnd(k);
    we = R.te > tEnd(k)-0.2 & R.te <= tEnd(k);
    S(k).mode = round(median(R.ems(we,1))); %#ok<*AGROW>
    S(k).Vpv  = mean(R.y(w,19));
    S(k).Ppv  = mean(R.y(w,25));
    Pb        = mean(R.y(w,26));
    S(k).dis  = max(Pb,0);  S(k).ch = max(-Pb,0);
    S(k).Pev  = mean(R.y(w,27));
    S(k).Pelz = mean(R.y(w,17));
    S(k).Pcurt= mean(R.ems(we,7));
    inP = S(k).Ppv + S(k).dis;  outP = S(k).Pev + S(k).ch + S(k).Pelz;
    S(k).loss = inP - outP;
    if inP > 1, S(k).eta = outP/inP; else, S(k).eta = NaN; end
end
end

function saveFig(f, name)
d = evalin('base', 'resDir');
try
    exportgraphics(f, fullfile(d,[name '.png']), 'Resolution', 150);
catch
    print(f, fullfile(d,[name '.png']), '-dpng', '-r150');
end
end

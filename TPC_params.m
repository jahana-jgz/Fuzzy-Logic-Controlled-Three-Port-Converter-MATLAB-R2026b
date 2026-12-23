%% TPC_params.m
% Parameters of the fuzzy-logic-controlled three-port converter (TPC) for
% off-grid solar EV charging with comprehensive energy utilisation.
%
% Converter topology, component values and switching frequency follow:
%   S. Ahmadian, V. Abbasi, M. M. Kashani, "Three-Port DC-DC Converter With
%   Enhanced Operational Capability, Optimized Power Management, and Superior
%   Structural Characteristics", IEEE Trans. Ind. Electron., 2026.
%   (L1 = L2 = 180 uH, C1 = 470 uF, C2 = 220 uF, fsw = 50 kHz, 24 V ports,
%    48 V DC bus, 200 W class)
% System functions (EV port, station battery, fuzzy EMS, electrolyzer,
% curtailment) follow the "Fuzzy Logic-Controlled Three-Port Converter for
% Off-Grid Solar EV Charging with Comprehensive Energy Utilization" spec.
%
% Usage:  TPC_params            -> scenario A (station battery at 60 % SOC)
%         scenarioID = 'B'; TPC_params   -> scenario B (battery full, 92 %)

if ~exist('scenarioID','var'), scenarioID = 'A'; end
P = struct();

%% ---------------- sample times ----------------
P.fsw   = 50e3;          % switching frequency (paper)
P.Ts    = 2e-7;          % power-stage step  (100 points / switching period)
P.Tctrl = 1/P.fsw;       % controller sampling (once per switching period)
P.Tmppt = 5e-4;          % MPPT update
P.Tems  = 1e-3;          % fuzzy EMS update
P.Tstop = 2.5;           % simulation length (s)

%% ---------------- converter (paper Table VI) ----------------
P.L1 = 180e-6;  P.L2 = 180e-6;
P.C1 = 470e-6;  P.C2 = 220e-6;
P.Cin = 100e-6;          % PV input capacitor (added for MPPT)
P.RL1 = 0.02;  P.RL2 = 0.02;          % inductor winding resistance
P.Resr1 = 0.01; P.Resr2 = 0.01;       % capacitor ESR
P.Ron  = 0.02;  P.Roff = 1e6;         % MOSFET IRFP4227 (approx. Rds,on)
P.Vf_b = 0.7;   P.Rd_b = 0.01;        % MOSFET body diode
P.Vf_D = 0.8;   P.Rd_D = 0.02;        % D1, D2 (F30UP20DN)

%% ---------------- PV array (2 parallel x 1 series, 60-cell modules) ----
P.pv_Ns = 60;  P.pv_n = 1.3;  P.pv_Rs = 0.30;  P.pv_Rp = 300;
P.pv_Isc = 4.40;  P.pv_Voc = 37.2;  P.pv_kI = 0.0025;
P.pv_Np = 2;  P.pv_Nser = 1;
P.tabG = [0 25 50 100 150 200 300 400 500 600 700 800 900 1000 1100 1200];
P.tabT = [0 10 25 40 55 70];
[P.tabPmpp, P.tabVmpp] = tpc_pv_table(P, P.tabG, P.tabT);
P.Vmpp_stc = P.tabVmpp(P.tabG==1000, P.tabT==25);
P.Prated   = P.tabPmpp(P.tabG==1000, P.tabT==25);   % about 245 W

%% ---------------- station battery (24 V lead-acid, paper port voltage) ----
P.Vb_ocv0 = 23.0;  P.Vb_ocvk = 2.6;   % OCV = 23.0 + 2.6*SOC  (V)
P.Rb = 0.05;  P.Qb = 20;              % ohm, Ah
P.Pb_max = 180;                       % max charge/discharge power (W)
P.SOCmin = 20;  P.SOCmax = 90;        % %
P.Ib_max = 8;                         % A

%% ---------------- EV battery (48 V Li-ion, 13s) ----------------
P.Nev = 13;  P.Vev_c0 = 3.30;  P.Vev_ck = 0.85;   % cell OCV = 3.30+0.85*SOC
P.Rev = 0.10;  P.Qev = 10;            % ohm, Ah
P.SOCev0 = 50;

%% ---------------- auxiliary load: PEM electrolyzer ----------------
P.Pelz_max = 150;  P.Pelz_on = 20;  P.Pelz_off = 10;   % W
P.tau_elz = 5e-3;  P.Velz_min = 30;
P.Ncell = 12;  P.elz_E0 = 1.6;  P.elz_r = 0.04;  P.etaF = 0.95;

%% ---------------- EMS ----------------
P.eta_est = 0.95;        % converter efficiency estimate used by the EMS
P.Ppv_min = 20;  P.Ppv_hys = 5;       % PV usable threshold (paper: 20 W)
P.Pthr = 5;              % minimum battery power to enter a battery mode
P.dwell = 20;            % EMS samples a new mode must persist (20 ms)
P.Vbus_ref = 48;         % DC-bus voltage when no EV is connected

% Fuzzy sets: rows [type a b c d], type 1 = trimf(a,b,c), 2 = trapmf(a,b,c,d)
% Input 1: normalised net PV power  Pnet = (Pav - Pev)/Prated
P.fz_in1 = [2 -1.5 -1.0 -0.50 -0.25;   % NB
            1 -0.5 -0.25 0     0   ;   % NS
            1 -0.1  0    0.1   0   ;   % ZE
            1  0    0.25 0.5   0   ;   % PS
            2  0.25 0.5  1.0   1.5 ];  % PB
% Input 2: station-battery SOC (%)
P.fz_in2 = [2 -10 0  15 25;            % VL
            1  15 30 45  0;            % L
            1  35 55 75  0;            % M
            1  65 80 92  0;            % H
            2  85 95 100 110];         % VH
% Output: battery power command (+ charge / - discharge), per unit of Pb_max
P.fz_out = [1 -1.4 -1.0 -0.6 0;        % DL
            1 -0.8 -0.5 -0.2 0;        % DM
            1 -0.4 -0.2  0   0;        % DS
            1 -0.1  0    0.1 0;        % Z
            1  0    0.2  0.4 0;        % CS
            1  0.2  0.5  0.8 0;        % CM
            1  0.6  1.0  1.4 0];       % CL
% rule table: row = Pnet set (NB..PB), column = SOC set (VL..VH), value = output set
RT = [4 3 1 1 1;     % NB  : deficit large  -> discharge (less when SOC low)
      4 3 2 2 2;     % NS  : deficit small
      5 5 4 4 4;     % ZE  : balanced
      6 6 6 5 4;     % PS  : surplus small  -> charge (less when SOC high)
      7 7 7 6 4];    % PB  : surplus large
P.fz_rules = zeros(25,3); r = 0;
for i = 1:5
    for j = 1:5
        r = r + 1; P.fz_rules(r,:) = [i j RT(i,j)];
    end
end
clear RT r i j

%% ---------------- MPPT / curtailment ----------------
P.Vpv0 = 37;  P.Vpv_min = 12;  P.Vpv_max = 37;
P.mppt_dV = 0.2;  P.mppt_dPmin = 0.3;
P.mppt_kcpg = 0.004;  P.mppt_ktrim = 0.5;  P.mppt_trimMax = 30;

%% ---------------- controllers (sampled at fsw) ----------------
P.Kp_i = 0.06;   P.Ki_i = 110;     % inner inductor-current loops (duty/A)
P.Kp_v = 0.19;   P.Ki_v = 36;      % PV voltage loop (A/V)
P.Kp_ev = 0.3;   P.Ki_ev = 1500;   % EV charging-current loop (A/A)
P.Kp_bus = 0.8;  P.Ki_bus = 150;   % DC-bus voltage loop, no EV (A/V)
P.Ipv_max = 12;  P.dmax = 0.92;

%% ---------------- scenario ----------------
%          t(s)   G     Tc  EVconn Pev(W) ElzAvail
switch upper(scenarioID)
    case 'A'   % station battery at 60 %: modes 3 -> 5 -> 4 -> 2(+H2) -> 3
        P.SOCb0 = 60;
        P.scn = [0.0  1000  25  1  150  1;
                 0.5   400  25  1  150  1;
                 1.0    50  25  1  150  1;
                 1.5  1000  25  0    0  1;
                 2.0  1000  25  1  100  0];
    case 'B'   % station battery full (92 %): surplus -> H2, curtailment
        P.SOCb0 = 92;
        P.scn = [0.0  1000  25  1  150  1;
                 0.5  1000  25  1  150  0;
                 1.0  1000  25  0    0  1;
                 1.5  1000  25  0    0  0;
                 2.0   500  25  1  150  0];
    otherwise
        error('Unknown scenarioID');
end

%% ---------------- initial states ----------------
P.vC1_0 = 0;
P.vC2_0 = P.Nev*(P.Vev_c0 + P.Vev_ck*P.SOCev0/100);

%% ---------------- plant output index (y of tpc_plant) ----------------
P.ny = 27;
P.Nper = round(1/(P.fsw*P.Ts));   % samples per switching period
% 1 Vpv 2 Ipv 3 iL1 4 iL2 5 vC1 6 vC2 7 Vb 8 SOCb 9 Iev 10 Vev 11 SOCev
% 12 Ielz 13 H2(NL/min) 14 Ppv 15 Pb(+dis) 16 Pev 17 Pelz 18 OCVev
% 19..27 switching-period averages of [Vpv iL1 iL2 vC2 Iev vC1 Ppv Pbat Pev]
P.y0 = zeros(P.ny,1);                       % initial value of the measurement delay
P.y0([1 19]) = P.Vpv0;  P.y0([6 10 22]) = P.vC2_0;  P.y0(7) = P.Vb_ocv0 + P.Vb_ocvk*P.SOCb0/100;
P.y0(8) = P.SOCb0;  P.y0(11) = P.SOCev0;  P.y0(18) = P.vC2_0;

%% ---------------- Simscape Electrical version only ----------------
P.sscSolver = 'NE_BACKWARD_EULER_ADVANCER';   % or 'NE_PARTITIONING_ADVANCER' (faster)
P.Vgate     = 15;                             % gate-drive voltage (V)

%% ---------------- logging ----------------
P.logDec  = 50;                    % log plant outputs every 50 steps (10 us)
P.Tscope  = 1e-4;                  % scope update rate
P.waveLen = 5/P.fsw;               % full-resolution capture: 5 switching periods
P.waveT   = [P.scn(2:end,1); P.Tstop] - 0.01;   % ... near the end of each stage

%% ---------------- fuzzy inference system (Fuzzy Logic Toolbox) ----------
emsFIS = [];
if exist('mamfis','file') == 2 || exist('mamfis','class') == 8
    emsFIS = mamfis('Name','EMS_fuzzy');
    emsFIS = addInput(emsFIS,[-1 1],'Name','Pnet');
    emsFIS = addInput(emsFIS,[0 100],'Name','SOC');
    emsFIS = addOutput(emsFIS,[-1 1],'Name','Pbat');
    n1 = {'NB','NS','ZE','PS','PB'}; n2 = {'VL','L','M','H','VH'};
    no = {'DL','DM','DS','Z','CS','CM','CL'};
    for k = 1:5
        emsFIS = addMF(emsFIS,'Pnet',mfType(P.fz_in1(k,1)),mfPar(P.fz_in1(k,:)),'Name',n1{k});
        emsFIS = addMF(emsFIS,'SOC', mfType(P.fz_in2(k,1)),mfPar(P.fz_in2(k,:)),'Name',n2{k});
    end
    for k = 1:7
        emsFIS = addMF(emsFIS,'Pbat',mfType(P.fz_out(k,1)),mfPar(P.fz_out(k,:)),'Name',no{k});
    end
    emsFIS = addRule(emsFIS,[P.fz_rules ones(25,1) ones(25,1)]);
    writeFIS(emsFIS,'EMS_fuzzy');
    clear n1 n2 no k
end

function s = mfType(t)
if t == 1, s = 'trimf'; else, s = 'trapmf'; end
end
function p = mfPar(r)
if r(1) == 1, p = r(2:4); else, p = r(2:5); end
end

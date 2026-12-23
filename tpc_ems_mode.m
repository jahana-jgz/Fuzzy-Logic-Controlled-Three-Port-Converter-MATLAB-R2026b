function y = tpc_ems_mode(u, P)
%TPC_EMS_MODE  Turns the fuzzy battery-power command into the operating mode
%   of the three-port converter and the power references (patent claims 1-3).
%
%   Patent modes (paper Table I mode in brackets):
%     0  idle / full curtailment
%     1  PV -> EV                      [paper mode 1]
%     2  PV -> station battery         [paper mode 5]
%     3  PV -> EV + station battery    [paper mode 4]
%     4  station battery -> EV         [paper mode 2]
%     5  PV + station battery -> EV    [paper mode 3]
%     6  PV -> auxiliary load (electrolyzer) only, battery as DC-bus slack
%   Surplus PV power goes to the electrolyzer when it is available,
%   otherwise it is curtailed (MPPT moves to a constant-power point).
%
%   u = [Pb_cmd Pav EVconn Pev_dem ElzAvail SOCb Vev Vb Vmpp]
%   y = [mode Ptarget Pch Pdis Iev_ref Pelz Pcurt Pb_ref]

persistent mode cand cnt elzOn pvOn evPrev
if isempty(mode)
    mode = 0; cand = 0; cnt = 0; elzOn = 0; pvOn = 0; evPrev = 0;
end
Pb_cmd = u(1); Pav = max(u(2),0); EVconn = u(3) > 0.5; Pev = u(4);
Elz = u(5) > 0.5; SOCb = u(6); Vev = max(u(7), 1); Vmpp = max(u(9), 1);
eta = P.eta_est;

if ~EVconn, Pev = 0; end
Pnet = Pav - Pev;

% PV usable? (hysteresis around P.Ppv_min, paper uses 20 W)
if pvOn
    if Pav < P.Ppv_min - P.Ppv_hys, pvOn = 0; end
else
    if Pav > P.Ppv_min + P.Ppv_hys, pvOn = 1; end
end
PavU = Pav*pvOn;
Pnet = PavU - Pev;

% ---- battery references from the fuzzy command + hard SOC limits ----
Pch = 0; Pdis = 0;
if Pb_cmd > 0 && SOCb < P.SOCmax
    Pch = min(Pb_cmd*P.Pb_max, max(Pnet,0)*eta);
end
if Pb_cmd < 0 && SOCb > P.SOCmin && EVconn
    Pdis = min(-Pb_cmd*P.Pb_max, max(Pev/eta - PavU, 0));
end
if Pch < P.Pthr, Pch = 0; end
if Pdis < P.Pthr, Pdis = 0; end

% ---- surplus: electrolyzer or curtailment ----
surplus = max(PavU*eta - Pev - Pch/1.0, 0);
if elzOn
    if ~Elz || surplus < P.Pelz_off, elzOn = 0; end
else
    if Elz && surplus > P.Pelz_on, elzOn = 1; end
end
Pelz = 0;
if elzOn
    Pelz = min(surplus, P.Pelz_max);
end
Pcurt = max(surplus - Pelz, 0);

% ---- structural limit of paper mode 3 (PV + battery -> bus) ----
% eq. (18) with d1 >= 0 gives  Ib/Iin <= (Vo - Vin)/Vb, i.e. the battery
% can add at most rho*Ppv when it assists the PV port.
rho = max((Vev - Vmpp)/Vmpp, 0);
Pdis5 = min(Pdis, rho*PavU);
served5 = min(Pev, (PavU + Pdis5)*eta);     % EV power in mode 5
served4 = min(Pev, Pdis*eta);               % EV power in mode 4 (PV idle)

% ---- candidate mode ----
if EVconn && Pev > 0
    if Pnet >= 0
        if Pch > 0, c = 3; else, c = 1; end
    else
        if Pdis > 0
            if pvOn && served5 >= 0.98*served4
                c = 5;              % PV + battery (PV energy is used)
            else
                c = 4;              % battery alone serves the EV better
            end
        else
            if pvOn, c = 1; else, c = 0; end
        end
    end
else
    if Pch > 0
        c = 2;
    elseif Pelz > 0
        c = 6;
    else
        c = 0;
    end
end

% ---- minimum dwell time (hysteresis in time, avoids mode chattering) ----
% EV plug / unplug events are executed immediately.
if double(EVconn) ~= evPrev
    mode = c; cnt = 0; cand = c;
end
evPrev = double(EVconn);       % keep the persistent variable double (code generation)
if c ~= mode
    if c == cand
        cnt = cnt + 1;
    else
        cand = c; cnt = 1;
    end
    if cnt >= P.dwell
        mode = c; cnt = 0;
    end
else
    cnt = 0; cand = c;
end

% the electrolyzer is fed from the DC bus only when PV supplies the bus
if ~(mode == 1 || mode == 2 || mode == 3 || mode == 6)
    Pelz = 0;
end
if mode == 5
    Pdis = Pdis5;
end

% ---- references for the selected mode ----
Ptarget = 0; Iev_ref = 0;
switch mode
    case 1
        Pserved = min(Pev, PavU*eta - Pelz);
        Ptarget = (Pserved + Pelz)/eta;
        Iev_ref = Pserved/Vev;
    case 2
        Ptarget = (Pch + Pelz)/eta;
    case 3
        Ptarget = (Pev + Pch + Pelz)/eta;
        Iev_ref = Pev/Vev;
    case 4
        Iev_ref = min(Pev, Pdis*eta)/Vev;
    case 5
        Ptarget = 1.2*Pav + 10;               % pure MPPT
        Iev_ref = min(Pev, (PavU + Pdis)*eta)/Vev;
    case 6
        Ptarget = Pelz/eta;
end
if mode == 1 || mode == 3 || mode == 2 || mode == 6
    if Ptarget >= 0.97*Pav
        Ptarget = 1.2*Pav + 10;               % nothing to curtail -> MPPT
    end
end

y = zeros(8,1);
y(1) = mode; y(2) = Ptarget; y(3) = Pch; y(4) = Pdis;
Pcurt = max(surplus - Pelz, 0)*(mode ~= 4 && mode ~= 5);
y(5) = Iev_ref; y(6) = Pelz; y(7) = Pcurt; y(8) = Pch - Pdis;
end

function Vref = tpc_mppt(u, P)
%TPC_MPPT  P&O maximum power point tracking with constant-power
%   (curtailment) operation on the right-hand side of the P-V curve.
%   u = [Vpv Ipv mode Ptarget Pav Iev Iev_ref]
%   Vref = PV voltage reference for the inner PV voltage/current loops
persistent Vr Pprev Vprev Vmpp trim
if isempty(Vr)
    Vr = P.Vpv0; Pprev = 0; Vprev = P.Vpv0; Vmpp = P.Vmpp_stc; trim = 0;
end
Vpv = u(1); Ipv = u(2); mode = u(3); Ptarget = u(4); Pav = u(5);
Iev = u(6); Iev_ref = u(7);
Ppv = Vpv*Ipv;

if mode == 0 || mode == 4
    % PV port not used: follow the open-circuit voltage (bumpless restart)
    Vr = max(Vpv, P.Vmpp_stc); Pprev = Ppv; Vprev = Vpv; trim = 0;
    Vref = Vr;
    return
end

curtail = Ptarget < 0.97*Pav;
if ~curtail
    % ---------- Perturb & Observe ----------
    dP = Ppv - Pprev; dV = Vpv - Vprev;
    if abs(dP) > P.mppt_dPmin
        if (dP > 0) == (dV > 0)
            Vr = Vr + P.mppt_dV;
        else
            Vr = Vr - P.mppt_dV;
        end
    end
    Vmpp = Vr;
    trim = 0;
else
    % ---------- constant power point (curtailment) ----------
    if mode == 1
        % EV is fed by PV only: slow trim so that the EV current is exact
        trim = trim + P.mppt_ktrim*(Iev_ref - Iev);
        trim = min(max(trim, -P.mppt_trimMax), P.mppt_trimMax);
    else
        trim = 0;
    end
    e = (Ptarget + trim) - Ppv;
    Vr = Vr - P.mppt_kcpg*e;
    Vr = max(Vr, Vmpp - 0.5);              % stay right of the MPP
end
Vr = min(max(Vr, P.Vpv_min), P.Vpv_max);
Pprev = Ppv; Vprev = Vpv;
Vref = Vr;
end

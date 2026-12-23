function y = tpc_ctrl(u, P)
%TPC_CTRL  Mode-dependent cascaded PI controllers (one set per mode, with
%   feed-forward duty from the paper's steady-state relations and bumpless
%   reset at every mode change, as in Section V of the paper).
%
%   u = [Vpv Ipv iL1 iL2 vC1 vC2 Vb Iev Vref mode Pch Pdis Iev_ref Pelz Ppv]
%   y = [d1 d2 d4 mode]
%     d1 : S1 duty                         (PV port)
%     d2 : S2 duty (mode 4) / S2+S3 duty   (mode 5)
%     d4 : S4 duty (buck into the battery, modes 2 3 6)
persistent Iv Ii1 Ie Ib Ibus prevMode d2prev
if isempty(Iv)
    Iv = 0; Ii1 = 0; Ie = 0; Ib = 0; Ibus = 0; prevMode = -1; d2prev = 0;
end
Vpv = u(1); Ipv = u(2); iL1 = u(3); iL2 = u(4); vC1 = u(5);
vC2 = max(u(6), 1); Vb = max(u(7), 1); Iev = u(8); Vref = u(9);
mode = round(u(10)); Pch = u(11); Pdis = u(12); Iev_ref = u(13);
Pelz = u(14); Ppv = u(15);
Tc = P.Tctrl;

if mode ~= prevMode            % bumpless transfer: restart all integrators
    Iv = 0; Ii1 = 0; Ie = 0; Ib = 0; Ibus = 0; d2prev = 0;
end
prevMode = mode;

d1 = 0; d2 = 0; d4 = 0;
pvOn = (mode == 1) || (mode == 2) || (mode == 3) || (mode == 5) || (mode == 6);

%% ---------- battery port (computed first: mode 5 needs d2 for d1 ff) ----
switch mode
    case 3   % PV -> EV + battery : S4 buck, EV current regulated
        eE = Iev - Iev_ref;
        Ie = sat(Ie + P.Ki_ev*Tc*eE, -P.Ib_max, P.Ib_max);
        iL2ref = sat(-Pch/Vb - (P.Kp_ev*eE + Ie), -P.Ib_max, 0);
        [d4, Ib] = ipi(iL2 - iL2ref, Vb/vC2, Ib, P);
    case {2, 6}   % EV absent: S4 (buck) regulates the DC bus, battery = slack
        eB = vC2 - P.Vbus_ref;
        Ibus = sat(Ibus + P.Ki_bus*Tc*eB, -P.Ib_max, P.Ib_max);
        iMax = 0;
        if mode == 6, iMax = P.Ib_max; end     % synchronous: bidirectional
        iL2ref = sat(-(Ppv - Pelz)*P.eta_est/Vb - (P.Kp_bus*eB + Ibus), -P.Ib_max, iMax);
        [d4, Ib] = ipi(iL2 - iL2ref, Vb/vC2, Ib, P);
    case 4   % battery -> EV : synchronous boost S2 / S4
        eE = Iev_ref - Iev;
        Ie = sat(Ie + P.Ki_ev*Tc*eE, -P.Ib_max, P.Ib_max);
        iL2ref = sat(Iev_ref*vC2/(Vb*P.eta_est) + P.Kp_ev*eE + Ie, 0, ...
                     min(P.Ib_max, 1.2*Pdis/Vb + 0.5));
        [d2, Ib] = ipi(iL2ref - iL2, 1 - Vb/vC2, Ib, P);
    case 5   % PV + battery -> EV : S2&S3 (state II), EV current regulated
        eE = Iev_ref - Iev;
        Ie = sat(Ie + P.Ki_ev*Tc*eE, -P.Ib_max, P.Ib_max);
        iL2ref = sat(Pdis/Vb + P.Kp_ev*eE + Ie, 0, ...
                     min(P.Ib_max, 1.2*Pdis/Vb + 0.5));
        d2ff = iL2ref/(max(iL1,0.2) + iL2ref);          % eq. (21) of paper
        [d2, Ib] = ipi(iL2ref - iL2, d2ff, Ib, P);
        % feasibility from eq. (18): d2/(1-d2) <= (Vo - Vin)/Vb  (d1 >= 0)
        r = max((vC2 - Vpv)/Vb, 0);
        d2 = min([d2, r/(1 + r), P.dmax - 0.15]);
end
d2prev = d2;

%% ---------- PV port: outer voltage loop -> inner L1 current loop ----------
if pvOn
    eV = Vpv - Vref;
    Iv = sat(Iv + P.Ki_v*Tc*eV, -P.Ipv_max, P.Ipv_max);
    iL1ref = sat(Ipv + P.Kp_v*eV + Iv, 0, P.Ipv_max);
    if mode == 5
        d1ff = 1 - d2 - (Vpv - d2*vC1)/vC2;
    else
        d1ff = 1 - Vpv/vC2;
    end
    [d1, Ii1] = ipi(iL1ref - iL1, d1ff, Ii1, P);
    if mode == 5
        d1 = min(d1, P.dmax - d2);
    end
end

y = zeros(4,1);
y(1) = d1; y(2) = d2; y(3) = d4; y(4) = mode;
end

%% ======================================================================
function [d, I] = ipi(e, ff, I, P)
% inner current PI with feed-forward and anti-windup
I = sat(I + P.Ki_i*P.Tctrl*e, -0.5, 0.5);
d = ff + P.Kp_i*e + I;
if d > P.dmax || d < 0
    I = I - P.Ki_i*P.Tctrl*e;          % stop integrating when saturated
end
d = sat(d, 0, P.dmax);
end

function y = sat(x, lo, hi)
y = min(max(x, lo), hi);
end

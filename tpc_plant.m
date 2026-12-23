function y = tpc_plant(u, P)
%TPC_PLANT  Switching-level model of the three-port DC-DC converter (TPC)
%   of Ahmadian, Abbasi & Kashani, IEEE Trans. Ind. Electron. 2026 (Fig. 3),
%   used as the power stage of the off-grid solar EV charger.
%
%   Ports:  PV array  -> Cin -> L1        (input port, unidirectional)
%           Station battery -> L2         (bidirectional port)
%           DC bus (C2) -> EV battery + electrolyzer (bidirectional output port)
%
%   Circuit nodes (ground = 0):
%     A : L1 / S1 drain / D1 anode
%     B : D1 cathode / D2 anode / C1(+)
%     M : C1(-) / S3 drain
%     N : L2 / S2 drain / S3 source / S4 source
%     O : D2 cathode / C2(+) / S4 drain / EV / electrolyzer
%
%   Every MOSFET = ideal switch (Ron/Roff) + body diode, diodes are
%   piecewise-linear (Vf + Rd). Node voltages are solved by nodal analysis
%   every step with diode-state iteration. L1, L2 use backward-Euler
%   companion models; Cin, C1, C2, battery SOCs and electrolyzer power are
%   integrated with forward Euler at the fixed step P.Ts.
%
%   u = [S1 S2 S3 S4 G Tc EVconn Pelz_ref]
%   y = 24 outputs (index list in TPC_params.m)

persistent x dstate Ipv_prev init acc nacc yavg
if isempty(init)
    % x = [Vpv iL1 iL2 vC1 vC2 SOCb SOCev Pelz]
    x = [P.Vpv0; 0; 0; P.vC1_0; P.vC2_0; P.SOCb0/100; P.SOCev0/100; 0];
    dstate = zeros(7,1);
    Ipv_prev = 0;
    acc = zeros(9,1); nacc = 0;
    yavg = [P.Vpv0; 0; 0; P.vC2_0; 0; P.vC1_0; 0; 0; 0];
    init = 1;
end

S1 = u(1) > 0.5; S2 = u(2) > 0.5; S3 = u(3) > 0.5; S4 = u(4) > 0.5;
G = u(5); Tc = u(6); EVconn = u(7) > 0.5; Pelz_ref = u(8);

Vpv = x(1); iL1 = x(2); iL2 = x(3); vC1 = x(4); vC2 = x(5);
SOCb = x(6); SOCev = x(7); Pelz = x(8);

%% ---------------- PV array (single-diode, Newton) ----------------
Ipv = pv_current(Vpv, G, Tc, Ipv_prev, P);
Ipv_prev = Ipv;

%% ---------------- batteries ----------------
OCVb  = P.Vb_ocv0 + P.Vb_ocvk*SOCb;            % station battery OCV
OCVev = P.Nev*(P.Vev_c0 + P.Vev_ck*SOCev);       % EV battery OCV

%% ---------------- electrolyzer (current sink at node O) ----------------
if vC2 > P.Velz_min
    Ielz = Pelz / vC2;
else
    Ielz = 0;
end

%% ---------------- nodal analysis with diode iteration ----------------
% branch table: [nodeA nodeB] (0 = ground), conductance, series EMF (A->B)
% node index: A=1 B=2 M=3 N=4 O=5
Gon = 1/P.Ron;  Goff = 1/P.Roff;
gS1 = Goff; if S1, gS1 = Gon; end
gS2 = Goff; if S2, gS2 = Gon; end
gS3 = Goff; if S3, gS3 = Gon; end
gS4 = Goff; if S4, gS4 = Gon; end

% diodes: 1 S1body(0->A) 2 D1(A->B) 3 D2(B->O) 4 S3body(N->M)
%         5 S2body(0->N) 6 S4body(N->O) 7 EV blocking (O->EV)
dA  = [0 1 2 4 0 4 5];          % anode node
dK  = [1 2 5 3 4 5 0];          % cathode node
dVf = [P.Vf_b P.Vf_D P.Vf_D P.Vf_b P.Vf_b P.Vf_b OCVev];
dRd = [P.Rd_b P.Rd_D P.Rd_D P.Rd_b P.Rd_b P.Rd_b P.Rev];
if ~EVconn
    dstate(7) = 0;
end

% inductors as backward-Euler companion models (implicit, robust when a
% node is left floating by all switches/diodes being off):
%   iL(n+1) = ihist + gL*(Vsrc - Vnode)
gL1 = P.Ts/P.L1;
gL2 = P.Ts/P.L2;
ih1 = iL1*(1 - gL1*P.RL1);
ih2 = iL2*(1 - gL2*(P.RL2 + P.Rb));

V = zeros(5,1);
for it = 1:12
    Gm = zeros(5,5); Iv = zeros(5,1);
    % --- linear branches ---
    [Gm,Iv] = stamp(Gm,Iv,1,0,gS1,0);          % S1   A-0
    [Gm,Iv] = stamp(Gm,Iv,3,4,gS3,0);          % S3   M-N
    [Gm,Iv] = stamp(Gm,Iv,4,0,gS2,0);          % S2   N-0
    [Gm,Iv] = stamp(Gm,Iv,5,4,gS4,0);          % S4   O-N
    [Gm,Iv] = stamp(Gm,Iv,2,3,1/P.Resr1,vC1);  % C1   B-M (EMF vC1)
    [Gm,Iv] = stamp(Gm,Iv,5,0,1/P.Resr2,vC2);  % C2   O-0 (EMF vC2)
    [Gm,Iv] = stamp(Gm,Iv,1,0,gL1,Vpv);        % L1 companion (PV side)
    [Gm,Iv] = stamp(Gm,Iv,4,0,gL2,OCVb);       % L2 companion (battery side)
    % --- diodes ---
    for k = 1:7
        if k == 7 && ~EVconn
            continue
        end
        if dstate(k) > 0.5
            [Gm,Iv] = stamp(Gm,Iv,dA(k),dK(k),1/dRd(k),dVf(k));
        else
            [Gm,Iv] = stamp(Gm,Iv,dA(k),dK(k),Goff,0);
        end
    end
    % --- current injections (inductor history, electrolyzer) ---
    Iv(1) = Iv(1) + ih1;
    Iv(4) = Iv(4) + ih2;
    Iv(5) = Iv(5) - Ielz;
    V = Gm \ Iv;
    % --- check diode states ---
    changed = false;
    for k = 1:7
        if k == 7 && ~EVconn
            continue
        end
        va = 0; vk = 0;
        if dA(k) > 0, va = V(dA(k)); end
        if dK(k) > 0, vk = V(dK(k)); end
        if dstate(k) > 0.5
            if (va - vk - dVf(k)) < 0
                dstate(k) = 0; changed = true;
            end
        else
            if (va - vk) > dVf(k)
                dstate(k) = 1; changed = true;
            end
        end
    end
    if ~changed
        break
    end
end

vA = V(1); vB = V(2); vM = V(3); vN = V(4); vO = V(5);
iC1 = (vB - vM - vC1)/P.Resr1;
iC2 = (vO - vC2)/P.Resr2;
Iev = 0;
if EVconn && dstate(7) > 0.5
    Iev = (vO - OCVev)/P.Rev;
end
Vbt = OCVb - P.Rb*iL2;                      % battery terminal voltage

%% ---------------- outputs ----------------
% H2 production of the PEM stack (Ncell cells, Vcell = E0 + r*I)
a = P.Ncell*P.elz_r; b = P.Ncell*P.elz_E0;
Ist = 0;
if Pelz > 0
    Ist = (-b + sqrt(b*b + 4*a*Pelz))/(2*a);
end
H2 = P.etaF*P.Ncell*Ist/(2*96485)*22.414*60;   % normal litres per minute

y = zeros(27,1);                    % (= P.ny, fixed size for code generation)
y(1)  = Vpv;          y(2)  = Ipv;        y(3)  = iL1;     y(4)  = iL2;
y(5)  = vC1;          y(6)  = vC2;        y(7)  = Vbt;     y(8)  = SOCb*100;
y(9)  = Iev;          y(10) = vO;         y(11) = SOCev*100;
y(12) = Ielz;         y(13) = H2;         y(14) = Vpv*Ipv;
y(15) = Vbt*iL2;      y(16) = vO*Iev;     y(17) = Pelz;    y(18) = OCVev;

% switching-period averaged measurements (what a DSP with an averaging /
% synchronised ADC delivers to the control loops)
acc = acc + [Vpv; iL1; iL2; vC2; Iev; vC1; Vpv*Ipv; Vbt*iL2; vO*Iev];
nacc = nacc + 1;
if nacc >= P.Nper
    yavg = acc/nacc; acc = zeros(9,1); nacc = 0;
end
y(19:27) = yavg;      % averaged [Vpv iL1 iL2 vC2 Iev vC1 Ppv Pbat Pev]

%% ---------------- state update (forward Euler) ----------------
h = P.Ts;
dVpv = (Ipv - iL1)/P.Cin;
iL1n = ih1 + gL1*(Vpv - vA);       % implicit inductor update
iL2n = ih2 + gL2*(OCVb - vN);
dvC1 = iC1/P.C1;
dvC2 = iC2/P.C2;
dSOCb  = -iL2/(P.Qb*3600);
dSOCev = Iev/(P.Qev*3600);
dPelz  = (Pelz_ref - Pelz)/P.tau_elz;

x(1) = max(x(1) + h*dVpv, 0);
x(2) = iL1n;
x(3) = iL2n;
x(4) = x(4) + h*dvC1;
x(5) = x(5) + h*dvC2;
x(6) = min(max(x(6) + h*dSOCb, 0), 1);
x(7) = min(max(x(7) + h*dSOCev, 0), 1);
x(8) = max(x(8) + h*dPelz, 0);
% PV port is unidirectional: no reverse current through L1 / D1
if x(2) < 0 && ~S1
    x(2) = 0;
end
end

%% ======================================================================
function [Gm,Iv] = stamp(Gm,Iv,a,b,g,E)
% branch a->b with conductance g and series EMF E (i = g*(Va - Vb - E))
if a > 0
    Gm(a,a) = Gm(a,a) + g;
    Iv(a)   = Iv(a) + g*E;
end
if b > 0
    Gm(b,b) = Gm(b,b) + g;
    Iv(b)   = Iv(b) - g*E;
end
if a > 0 && b > 0
    Gm(a,b) = Gm(a,b) - g;
    Gm(b,a) = Gm(b,a) - g;
end
end

function I = pv_current(V, G, Tc, I0guess, P)
% single-diode PV array current at terminal voltage V
q = 1.602176634e-19; kB = 1.380649e-23;
Tk  = Tc + 273.15;
Vt  = P.pv_n*kB*Tk/q*P.pv_Ns;
Vt0 = P.pv_n*kB*298.15/q*P.pv_Ns;
Iph = (P.pv_Isc + P.pv_kI*(Tc - 25))*G/1000;
I0  = P.pv_Isc/(exp(P.pv_Voc/Vt0) - 1)*(Tk/298.15)^3* ...
      exp(1.12*q/(P.pv_n*kB)*(1/298.15 - 1/Tk));
Vm = V/P.pv_Nser;                    % per-module voltage
Im = I0guess/P.pv_Np;
for k = 1:6
    e  = exp((Vm + Im*P.pv_Rs)/Vt);
    f  = Iph - I0*(e - 1) - (Vm + Im*P.pv_Rs)/P.pv_Rp - Im;
    df = -I0*e*P.pv_Rs/Vt - P.pv_Rs/P.pv_Rp - 1;
    Im = Im - f/df;
end
I = max(Im, 0)*P.pv_Np;
end

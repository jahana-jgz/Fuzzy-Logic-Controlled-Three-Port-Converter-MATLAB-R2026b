function [y, cmd] = tpc_ssc_meas(m, u, P)
%TPC_SSC_MEAS  Companion of the Simscape Electrical power stage.
%   Takes the sensor readings of the Simscape circuit and
%     * computes the PV array current (single-diode model) that drives the
%       PV controlled current source,
%     * integrates both battery SOCs and gives their open-circuit voltages
%       (controlled voltage sources),
%     * computes the electrolyzer current (controlled current sink) and H2,
%     * returns the same 27-element measurement vector y as tpc_plant.m, so
%       the EMS / MPPT / controllers are unchanged.
%
%   m   = [Vpv iL1 iL2 vC1 vBus Iev Vbt]  sensor readings (delayed one step)
%   u   = [G Tc EVconn Pelz_ref]
%   cmd = [Ipv OCVb OCVev_cmd Ielz]       commands to the Simscape sources

persistent SOCb SOCev Pelz Ipv_prev acc nacc yavg
if isempty(SOCb)
    SOCb = P.SOCb0/100; SOCev = P.SOCev0/100; Pelz = 0; Ipv_prev = 0;
    acc = zeros(9,1); nacc = 0;
    yavg = [P.Vpv0; 0; 0; P.vC2_0; 0; P.vC1_0; 0; 0; 0];
end
Vpv = m(1); iL1 = m(2); iL2 = m(3); vC1 = m(4); vO = m(5); Iev = m(6); Vbt = m(7);
G = u(1); Tc = u(2); EVconn = u(3) > 0.5; Pelz_ref = u(4);

% ---- PV array current at the present PV voltage ----
Ipv = pv_current(max(Vpv,0), G, Tc, Ipv_prev, P);
Ipv_prev = Ipv;

% ---- batteries ----
OCVb  = P.Vb_ocv0 + P.Vb_ocvk*SOCb;
OCVev = P.Nev*(P.Vev_c0 + P.Vev_ck*SOCev);
% EV unplugged: the EV-side voltage is raised so its series diode can never
% conduct (acts as an open connector)
OCVev_cmd = OCVev;
if ~EVconn
    OCVev_cmd = OCVev + 100;
end

% ---- electrolyzer (power-controlled load on the DC bus) ----
Ielz = 0;
if vO > P.Velz_min
    Ielz = Pelz/vO;
end
a = P.Ncell*P.elz_r; b = P.Ncell*P.elz_E0; Ist = 0;
if Pelz > 0
    Ist = (-b + sqrt(b*b + 4*a*Pelz))/(2*a);
end
H2 = P.etaF*P.Ncell*Ist/(2*96485)*22.414*60;

% ---- output vector (same layout as tpc_plant.m) ----
y = zeros(27,1);
y(1)  = Vpv;        y(2)  = Ipv;      y(3)  = iL1;    y(4)  = iL2;
y(5)  = vC1;        y(6)  = vO;       y(7)  = Vbt;    y(8)  = SOCb*100;
y(9)  = Iev;        y(10) = vO;       y(11) = SOCev*100;
y(12) = Ielz;       y(13) = H2;       y(14) = Vpv*Ipv;
y(15) = Vbt*iL2;    y(16) = vO*Iev;   y(17) = Pelz;   y(18) = OCVev;
acc = acc + [Vpv; iL1; iL2; vO; Iev; vC1; Vpv*Ipv; Vbt*iL2; vO*Iev];
nacc = nacc + 1;
if nacc >= P.Nper
    yavg = acc/nacc; acc = zeros(9,1); nacc = 0;
end
y(19:27) = yavg;

cmd = zeros(4,1);
cmd(1) = Ipv; cmd(2) = OCVb; cmd(3) = OCVev_cmd; cmd(4) = Ielz;

% ---- slow states ----
SOCb  = min(max(SOCb  - P.Ts*iL2/(P.Qb*3600), 0), 1);
SOCev = min(max(SOCev + P.Ts*Iev/(P.Qev*3600), 0), 1);
Pelz  = max(Pelz + P.Ts*(Pelz_ref - Pelz)/P.tau_elz, 0);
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
Vm = V/P.pv_Nser;
Im = I0guess/P.pv_Np;
for k = 1:6
    e  = exp((Vm + Im*P.pv_Rs)/Vt);
    f  = Iph - I0*(e - 1) - (Vm + Im*P.pv_Rs)/P.pv_Rp - Im;
    df = -I0*e*P.pv_Rs/Vt - P.pv_Rs/P.pv_Rp - 1;
    Im = Im - f/df;
end
I = max(Im, 0)*P.pv_Np;
end

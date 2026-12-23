function [Pmpp, Vmpp] = tpc_pv_table(P, Gv, Tv)
%TPC_PV_TABLE  Maximum power point of the PV array for each (G,T) pair.
q = 1.602176634e-19; kB = 1.380649e-23;
Pmpp = zeros(numel(Gv), numel(Tv));
Vmpp = zeros(numel(Gv), numel(Tv));
Vm = linspace(0, P.pv_Voc*1.1, 1200);
for i = 1:numel(Gv)
    for j = 1:numel(Tv)
        G = Gv(i); Tc = Tv(j); Tk = Tc + 273.15;
        Vt  = P.pv_n*kB*Tk/q*P.pv_Ns;
        Vt0 = P.pv_n*kB*298.15/q*P.pv_Ns;
        Iph = (P.pv_Isc + P.pv_kI*(Tc - 25))*G/1000;
        I0  = P.pv_Isc/(exp(P.pv_Voc/Vt0) - 1)*(Tk/298.15)^3* ...
              exp(1.12*q/(P.pv_n*kB)*(1/298.15 - 1/Tk));
        Im = Iph*ones(size(Vm));
        for k = 1:40
            e  = exp((Vm + Im*P.pv_Rs)/Vt);
            f  = Iph - I0*(e - 1) - (Vm + Im*P.pv_Rs)/P.pv_Rp - Im;
            df = -I0*e*P.pv_Rs/Vt - P.pv_Rs/P.pv_Rp - 1;
            Im = Im - f./df;
        end
        Pw = (Vm*P.pv_Nser).*max(Im,0)*P.pv_Np;
        [Pmpp(i,j), idx] = max(Pw);
        Vmpp(i,j) = Vm(idx)*P.pv_Nser;
    end
end
end

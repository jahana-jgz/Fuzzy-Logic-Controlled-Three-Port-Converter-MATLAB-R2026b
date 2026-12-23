function y = tpc_ems_inputs(u, P)
%TPC_EMS_INPUTS  Prepares the inputs of the fuzzy energy management system.
%   u = [G Tc EVconn Pev_dem SOCb]
%   y = [Pnet_norm SOCb Pav Vmpp]
%   Pav  : available PV power (maximum power point) estimated from the
%          irradiance / temperature sensors with the PV look-up table
%   Pnet : Pav - EV demand, normalised to the PV rating
G = u(1); Tc = u(2); EVconn = u(3); Pev = u(4); SOCb = u(5);

% bilinear interpolation in Pmpp(G,T) table
Gv = P.tabG; Tv = P.tabT;
g  = min(max(G, Gv(1)), Gv(end));
tt = min(max(Tc, Tv(1)), Tv(end));
i = 1;
for k = 1:numel(Gv)-1
    if g >= Gv(k), i = k; end
end
j = 1;
for k = 1:numel(Tv)-1
    if tt >= Tv(k), j = k; end
end
fg = (g - Gv(i))/(Gv(i+1) - Gv(i));
ft = (tt - Tv(j))/(Tv(j+1) - Tv(j));
Pav = (1-fg)*(1-ft)*P.tabPmpp(i,j)   + fg*(1-ft)*P.tabPmpp(i+1,j) + ...
      (1-fg)*ft*P.tabPmpp(i,j+1)     + fg*ft*P.tabPmpp(i+1,j+1);

Vmpp = (1-fg)*(1-ft)*P.tabVmpp(i,j)   + fg*(1-ft)*P.tabVmpp(i+1,j) + ...
       (1-fg)*ft*P.tabVmpp(i,j+1)     + fg*ft*P.tabVmpp(i+1,j+1);

Pnet = Pav - Pev*(EVconn > 0.5);
y = zeros(4,1);
y(1) = min(max(Pnet/P.Prated, -1), 1);
y(2) = SOCb;
y(3) = Pav;
y(4) = Vmpp;
end

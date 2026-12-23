function y = tpc_scenario(t, P)
%TPC_SCENARIO  Test profile: irradiance, temperature, EV connection,
%   EV charging demand and electrolyzer availability vs. time.
%   P.scn rows: [t_start  G(W/m2)  Tc(degC)  EVconn  Pev_dem(W)  ElzAvail]
%   y = [G Tc EVconn Pev_dem ElzAvail]
scn = P.scn;
k = 1;
for i = 1:size(scn,1)
    if t >= scn(i,1)
        k = i;
    end
end
y = zeros(5,1);
y(1) = scn(k,2);
y(2) = scn(k,3);
y(3) = scn(k,4);
y(4) = scn(k,5)*scn(k,4);
y(5) = scn(k,6);
end

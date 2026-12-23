function Pb_cmd = tpc_fuzzy_ems(u, P)
%TPC_FUZZY_EMS  Mamdani fuzzy EMS (same rule base as EMS_fuzzy.fis).
%   Used only as a fallback when the Fuzzy Logic Toolbox block is not
%   available. min AND, min implication, max aggregation, centroid
%   defuzzification over 101 points (MATLAB evalfis defaults).
%   u = [Pnet_norm SOCb]   ->  Pb_cmd in [-1 1]  (+ charge / - discharge)
x1 = min(max(u(1), -1), 1);
x2 = min(max(u(2), 0), 100);

mu1 = zeros(5,1);
for k = 1:5
    mu1(k) = mf(x1, P.fz_in1(k,:));
end
mu2 = zeros(5,1);
for k = 1:5
    mu2(k) = mf(x2, P.fz_in2(k,:));
end

ys  = linspace(-1, 1, 101);
agg = zeros(1,101);
for r = 1:size(P.fz_rules,1)
    w = min(mu1(P.fz_rules(r,1)), mu2(P.fz_rules(r,2)));
    if w > 0
        o = P.fz_rules(r,3);
        for n = 1:101
            agg(n) = max(agg(n), min(w, mf(ys(n), P.fz_out(o,:))));
        end
    end
end
s = sum(agg);
if s > 0
    Pb_cmd = sum(agg.*ys)/s;
else
    Pb_cmd = 0;
end
end

function m = mf(x, p)
% p = [type a b c d] ; type 1 = trimf(a,b,c), type 2 = trapmf(a,b,c,d)
a = p(2); b = p(3); c = p(4); d = p(5);
if p(1) == 1
    d = c; c = b;
end
if x <= a || x >= d
    m = 0;
    if (x == b && a == b) || (x == c && c == d)
        m = 1;
    end
elseif x < b
    m = (x - a)/(b - a);
elseif x <= c
    m = 1;
else
    m = (d - x)/(d - c);
end
end

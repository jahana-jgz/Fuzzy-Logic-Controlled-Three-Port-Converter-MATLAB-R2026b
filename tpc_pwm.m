function g = tpc_pwm(u, P)
%TPC_PWM  Gate signals following the switching look-up table (Table I).
%   u = [t d1 d2 d4 mode]       g = [S1 S2 S3 S4]
%   One saw-tooth carrier per switching period:
%     state I   : S1 on for d1*T
%     state II  : S2+S3 (mode 5) or S4 (modes 2,3,6) on for the next d*T
%     state III : all off (diodes conduct)
t = u(1); d1 = u(2); d2 = u(3); d4 = u(4); mode = round(u(5));
c = t*P.fsw; c = c - floor(c);           % carrier 0..1
g = zeros(4,1);
switch mode
    case 1                               % PV -> EV  (paper mode 1)
        g(1) = c < d1;
    case {2, 3}                          % paper modes 5 / 4 : S1 then S4
        g(1) = c < d1;
        c4 = c - d1; c4 = c4 - floor(c4);
        g(4) = c4 < d4;
    case 6                               % PV -> electrolyzer, battery = bus
        g(1) = c < d1;                   % slack: synchronous S4 / S2 so the
        c4 = c - d1; c4 = c4 - floor(c4);%  battery can sink or source
        g(4) = c4 < d4;
        g(2) = 1 - g(4);
    case 4                               % paper mode 2 : S2 / S4 sync
        g(2) = c < d2;
        g(4) = 1 - g(2);
    case 5                               % paper mode 3 : S1 then S2+S3
        g(1) = c < d1;
        s = (c >= d1) && (c < d1 + d2);
        g(2) = s; g(3) = s;
end
end

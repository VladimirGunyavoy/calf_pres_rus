function f_s = f_of_s(s,P)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% actificial function f as per Nakakumi 2008

%P_sys = [m;J;r;d;g];
m = P(1);
J = P(2);
r = P(3);
d = P(4);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

f_s = 1/m*(1-s) + (r^2)/J;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
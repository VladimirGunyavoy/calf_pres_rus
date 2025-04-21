function fric_coeff = mu(s,C)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% friction coefficient

fric_coeff = 0;

% extract values
c_1 = C(1);
c_2 = C(2);
c_3 = C(3);

% dry asphalt
% c_1 = 1.2801;
% c_2 = 23.99;
% c_3 = 0.52;

% snowy asphalt
% c_1 = 0.1946;
% c_2 = 94.129;
% c_3 = 0.0646;

% assuming
% Delta_mu = -31.4156*s^2;
Delta_mu = -0.7*s;

%% Output

fric_coeff = c_1*(1-exp(-c_2*s)) - c_3*s + Delta_mu;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
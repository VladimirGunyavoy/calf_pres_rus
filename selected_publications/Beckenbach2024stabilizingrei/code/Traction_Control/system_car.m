function x_dot = system_car(x,omega,tau_d,params_sys,a_coeffs,C_mu)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% extract states
v = x(1);
s = x(2); 

% parameters
m = params_sys(1);                % mass
J = params_sys(2);                % wheel inertia
r = params_sys(3);                % wheel radius
d = params_sys(4);                % damping coefficient
g = params_sys(5);

a_1 = a_coeffs(1);
a_2 = a_coeffs(2);
a_3 = a_coeffs(3);

% dynamics
v_dot = 1/m*(m*g*mu(s,C_mu) - tau_f(v));
s_dot = a_1*omega/v + m*g/v*f_of_s(s,params_sys)*mu(s,C_mu) -a_2/v*tau_d - a_3*omega/(v^2)*tau_f(v);


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

x_dot = [v_dot;s_dot];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
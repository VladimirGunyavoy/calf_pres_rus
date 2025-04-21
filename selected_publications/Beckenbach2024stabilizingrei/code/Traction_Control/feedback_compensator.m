function u = feedback_compensator(ref,x,params_sys,a_coeffs,C_mu,ctrl_gain)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% non adaptive controller

u = 0;

% extract states
v = x(1);
s = x(2); 
omega = x(3);

% parameters
m = params_sys(1);                % mass
J = params_sys(2);                % wheel inertia
r = params_sys(3);                % wheel radius
d = params_sys(4);                % damping coefficient
g = params_sys(5);

a_1 = a_coeffs(1);
a_2 = a_coeffs(2);
a_3 = a_coeffs(3);

k = ctrl_gain;

u_lin = -k*( s-ref );

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

u = v/a_2*( a_1*omega/v + (m*g/v)*f_of_s(s,params_sys)*mu(s,C_mu) - a_3*omega/(v^2)*tau_f(v) - u_lin );

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end

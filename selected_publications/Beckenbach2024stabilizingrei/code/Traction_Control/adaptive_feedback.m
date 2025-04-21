function u = adaptive_feedback(ref,x,theta,params_sys,a_coeffs,adapt_eps,ctrl_gain)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% adaptive controller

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

u = a_1*omega/a_2 + ( v/a_2*k + (m*g/a_2)*f_of_s(s,params_sys)*theta(4) )*( s-ref ) - (a_3*omega/(a_2*v))*theta(1) + (m*g/a_2)*f_of_s(s,params_sys)*( theta(2)*(1-exp(-adapt_eps*s)) - theta(3)*s );

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
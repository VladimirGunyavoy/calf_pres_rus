function tau_of_x = tau(ref,x,params_sys,a_coeffs,adapt_eps)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% adpation law

tau_of_x = zeros(4,1);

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

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

tau_of_x = [-a_3*omega/(v^2); (m*g/v)*f_of_s(s,params_sys)*(1-exp(-adapt_eps*s)); -(m*g/v)*f_of_s(s,params_sys)*s; (m*g/v)*f_of_s(s,params_sys)*(s-ref)]*(s-ref);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
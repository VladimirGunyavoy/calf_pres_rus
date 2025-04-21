function x_dot = system_car_pred(X,tau_d,theta,params_sys,a_coeffs,C_mu)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% system description with extended state vec and theta as input
% (more convenient than rearranging simulink model)

% extract states
v = X(1);
s = X(2);
omega = X(3);

% coefficients
% extract values
c_1 = C_mu(1);
c_2 = C_mu(2);
c_3_hat = theta(3);
C_mu_hat = [c_1;c_2;c_3_hat];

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
v_dot = 1/m*(m*g*mu(s,C_mu_hat) - theta(1));
s_dot = a_1*omega/v + m*g/v*f_of_s(s,params_sys)*mu(s,C_mu_hat) -a_2/v*tau_d - a_3*omega/(v^2)*theta(1);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

x_dot = [v_dot;s_dot];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
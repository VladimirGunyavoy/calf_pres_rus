function omega_dot = system_omega(omega,s,tau_d,params)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% parameters
m = params(1);                % mass
J = params(2);                % wheel inertia
r = params(3);                % wheel radius
d = params(4);                % damping coefficient
g = params(5);

% tyre frictional force
F_x = m*g*mu(s);

%% output

omega_dot = 1/J*( tau_d - r*F_x - d*omega );

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
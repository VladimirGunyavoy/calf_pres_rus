function brake_torque = tau_f(v)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% breaking torque / air, rolling and grade resistances

% parameters
sigma_1 = 5;    % >0
sigma_2 = 1;    % >0


%% output

brake_torque = sigma_1*v^2 + sigma_2*v;


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
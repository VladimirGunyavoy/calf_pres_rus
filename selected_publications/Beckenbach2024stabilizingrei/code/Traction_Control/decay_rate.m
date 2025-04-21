function nu = decay_rate(ref,x,ctrl_gain)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% extract states
%v = x(1);
s = x(2); 
%omega = x(3);

k = ctrl_gain;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

nu = k*( s - ref )^2;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
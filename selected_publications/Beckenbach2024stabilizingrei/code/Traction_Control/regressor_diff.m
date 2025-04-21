function phi_diff = regressor_diff(ref,x)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% extract states
v = x(1);
s = x(2); 
% omega = x(3);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% diff of [v^2; (s-ref)^2];
phi_diff= [2*v 0; 0 2*(s-ref)];


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
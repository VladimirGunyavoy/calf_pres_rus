function phi = regressor(ref,x)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% extract states
v = x(1);
s = x(2); 
% omega = x(3);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

phi= [v^2; (s-ref)^2];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
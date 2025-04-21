function r = stage_cost(ref,x,u)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% extract states
v = x(1);
s = x(2); 

% Q = diag([0; 1]);
q_s = 5;
R = .1;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

r = (s -ref)'*q_s*(s -ref) + u'*R*u;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
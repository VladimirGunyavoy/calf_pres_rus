function hatJ = critic(ref,x,w)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% extract states
% v = x(1);
% s = x(2); 
% omega = x(3);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

hatJ = w'*regressor(ref,x);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
function [u_opt,w_opt,fmin_exit] = actor_critic(ref,x,theta,w_curr,u_last,params_sys,a_coeffs,C_mu,adapt_eps,delta_t,ctrl_gain,ADP_feas_w,norm_bound_w)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% SH controller

% set accuracy of fmincon
% op = optimset('fmincon');
%op = optimset(op,'TolFun', eps, 'MaxIter',50,'Display','off');
% op = optimset(op,'MaxIter',150,'Display','iter','Algorithm','sqp');
% op = optimset(op,'MaxIter',150,'Display','on');
% warning('off')

% initilize feasible parameters
u_feas = adaptive_feedback(ref,x,theta,params_sys,a_coeffs,adapt_eps,ctrl_gain);
w_feas = ADP_feas_w;

z_feas = [u_feas;w_feas];

% relaxations terms
eps_1 = 1e-04;
eps_2 = 1e-04;
eps_3 = 1e-04;

%% optimization

[z_opt,~,exitflag] = fmincon(@(z) cost(z,ref,x,u_last,theta,params_sys,a_coeffs,C_mu,delta_t,w_curr),z_feas,[],[],[],[],[-inf;0*ones(length(w_curr),1)],[],@(z) constraint(z,ref,x,theta,params_sys,a_coeffs,C_mu,delta_t,ctrl_gain,w_curr,norm_bound_w,eps_1,eps_2,eps_3));
% z_opt = [u_feas;w_feas];
% exitflag = 0;
% debug = HJB(ref,x,z_opt(1),theta,params_sys,a_coeffs,C_mu,w_curr);


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

u_opt = z_opt(1);
w_opt = z_opt(2:end);
fmin_exit = exitflag;
% u_opt = 0;
% w_opt = zeros(2,1);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

function obj = cost(z,ref,x,u_last,theta,params_sys,a_coeffs,C_mu,delta_t,w_curr)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

U = z(1);
W = z(2:end);

r = params_sys(3);

% x_pred = [x(1);x(2)] + delta_t*system_car_pred(x,U,theta,params_sys,a_coeffs,C_mu);
% omega_pred = (x_pred(1) - x_pred(2)*x_pred(1))/r;
% X_pred = [x_pred;omega_pred];

% obj_cost = 0; 
obj_cost = HJB(ref,x,U,theta,params_sys,a_coeffs,C_mu,w_curr) + ( HJB(ref,x,U,theta,params_sys,a_coeffs,C_mu,W) )^2;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

obj = obj_cost;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end

function [c,ceq] = constraint(z,ref,x,theta,params_sys,a_coeffs,C_mu,delta_t,ctrl_gain,w_curr,norm_bound_w,eps_1,eps_2,eps_3)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

U = z(1);
W = z(2:end);

r = params_sys(3);

x_pred = [x(1);x(2)] + delta_t*system_car_pred(x,U,theta,params_sys,a_coeffs,C_mu);
omega_pred = (x_pred(1) - x_pred(2)*x_pred(1))/r;
X_pred = [x_pred;omega_pred];


% constraint 1
C_1 = critic(ref,x,W) - critic(ref,x,w_curr) - eps_1;

% constraint 2
C_2 = ACLF(ref,x) - critic(ref,x,W) - eps_2;

% constraint 3
C_3 = critic(ref,x_pred,W) - critic(ref,x,W) + delta_t/2*decay_rate(ref,x,ctrl_gain) - eps_3;

C_4 = -norm(W) + norm_bound_w(1);
C_5 = norm(W) - norm_bound_w(2);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

[c] = [C_1;C_2;C_3;C_4;C_5];
[ceq] = 0;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
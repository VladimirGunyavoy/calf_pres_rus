function [u,w,fmin_exit] = control_select(ref,x,theta,w_curr,u_last,params_sys,a_coeffs,C_mu,adapt_eps,delta_t,ctrl_gain,ctrl_mode,ADP_feas_w,norm_bound_w)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% control algorithm selection

u_opt = 0;
fmin_exit = 0;
% w_opt = zeros(2,1);
w_opt = zeros(size(regressor(ref,x)));

% control select
if ctrl_mode == 1
    u_opt = feedback_compensator(ref,x,params_sys,a_coeffs,C_mu,ctrl_gain);
elseif ctrl_mode == 3
    u_opt = adaptive_feedback(ref,x,theta,params_sys,a_coeffs,adapt_eps,ctrl_gain);
elseif ctrl_mode == 4
    [u_opt,w_opt,fmin_exit] = actor_critic(ref,x,theta,w_curr,u_last,params_sys,a_coeffs,C_mu,adapt_eps,delta_t,ctrl_gain,ADP_feas_w,norm_bound_w);
else
%     
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

u = u_opt;
w = w_opt;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
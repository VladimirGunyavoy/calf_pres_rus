function hjb = HJB(ref,x,u,theta,params_sys,a_coeffs,C_mu,w)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% HJB as redisual error

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

hjb = w'*regressor_diff(ref,[x(1);x(2)])*system_car_pred(x,u,theta,params_sys,a_coeffs,C_mu) + stage_cost(ref,x,u);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end
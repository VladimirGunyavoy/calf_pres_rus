%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% main
clear all;
close all;
clc;

%% simulation settings

% select system
% 1 - Car Traction Dynamics
% 2 - Cruise Control
settings.system = 1;

% select controller
% 0 - autonomous system u=0
% 1 - ACLF controller with known parameters
% 2 - ACLF controller with estimated parameters
% 3 - ACLF based RL with known parameters
% 4 - ACLF based RL with estimated parameters
settings.ctrl = 4;

% select critic update
% 1 - GD
% 2 - Optimization
% 3 - simulatneously with control (Optimization)
settings.critic_update = 1;

% initial state
settings.x_0 = [85;0.35];
% settings.x_0 = [10;20];

% sampling time
settings.delta = 0.01;      % traction control
% settings.delta = 0.01;      % cruise control

% simulation time
% settings.sim_time = 12;
settings.sim_time = 8;

% query point number for ode integration
settings.int_queries = 10;

% input constraint 
settings.u_lb = -5e04;      % traction
settings.u_ub = 5e04;       % traction
% settings.u_lb = -5e03;    % cruise
% settings.u_ub = 5e03;     % cruise

% recovery weight
if settings.system == 1
    settings.recovery_weight = [0 ; 0; 0.5];
else
    settings.recovery_weight = [1 ; 0; 0; 0];
end

% initial critic weight (relevant only for GD update)
settings.w_0 = settings.recovery_weight;

% GD learning rate
settings.l_c = 0.00000001;        % car tracion
% settings.l_c = 0.000005;        % cruise control

% GD inner loop count
% settings.GD_inner_loops = 10;   
settings.GD_inner_loops = 1;        

% optimization buffer size
settings.w_opt_buffer = 10;

% stage cost weight matrices
settings.Q = [0 0;0 5];   % car tracion
settings.R = 0.1;         % car tracion
% settings.Q = [1 0;0 0];     % cruise control
% settings.R = 10^(-7);           % cruise control

%% parameters
if settings.system == 1
    % from Nakakumi 2008
    params.r = 0.3;
    params.m = 300;
    params.J = 13;
    params.d = 5;
    params.g = 9.81;
    
    % dry asphalt condition
    params.c_1 = 1.2801;
    params.c_2 = 23.99;
    params.c_3 = 0.52;
    
    % braking torque parameters
    params.sigma_1 = 5;
    params.sigma_2 = 1;
    
    % reference slip
    params.lambda_ref = 0.25;
    
    % ball around reference slip \| lambda - lambda*\| <= r
    % params.ball_r = 0.01;
    params.ball_r = 0.03;
    
    % auxiliary parameter
    params.eps_sys = 20;        % eps< c_2
    params.k_feedback = 30;     
    
    % unknown parameter initial estimate
    params.init_param = 1*ones(4,1);
    
    % parameter vector (tau_f,rho,M are state dependent constructs of proof, 
    % requires derivation of the true values from existence proof)
    params.theta = [ 10; 5; params.c_3; 10];
else
    % see Ames 2014
    params.g = 9.81;
    params.m = 1650;
    
    % frictional force parameters
    params.f_0 = 0.1;
    params.f_1 = 5;
    params.f_2 = 0.25;
    
    % auxiliary parameter
    params.eps_LF = 10; 
    
    % reference velocity
    params.v_ref = 14;
    
    % ball around reference velocity \| v - v_ref\| <= r
    params.ball_r = 0.5;
    
    % leading car velocity
    params.v_0 = 14;
    
    % unknown parameter initial estimate
    params.init_param = 10*[params.f_0;params.f_1;params.f_2];
    
    % parameter vector
    params.theta = [params.f_0;params.f_1;params.f_2];
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% initialization

%----------------------------
% simultation autonomous system (debug)
% tspan = [0 settings.sim_time];
% [t,y] = ode45(@(t,x) sys_car(x,0,params),tspan,settings.x_0);
% plot(t,y(:,1),'k--')
% figure
% plot(t,y(:,2),'b--')
%----------------------------

% specify Gamma or parameter estimator
params.gamma = 10*diag(ones(size(params.init_param,1),1));
inv_gamma = inv(params.gamma);

% simuation data struct for values at sample points
sim_state_k = zeros(size(settings.x_0,1),settings.sim_time/settings.delta);
sim_state_k(:,1) = settings.x_0;
sim_input_k = zeros(1,settings.sim_time/settings.delta);
sim_theta_hat_k = zeros(size(params.init_param,1),settings.sim_time/settings.delta+1);
sim_theta_hat_k(:,1) = params.init_param;
sim_w_k = zeros(size(settings.w_0,1),settings.sim_time/settings.delta+1);
if settings.critic_update == 1
    sim_w_k(:,1) = settings.w_0;
end
sim_w_inner = zeros(size(settings.w_0,1),settings.GD_inner_loops+1);
sim_flag = zeros(1,settings.GD_inner_loops);
sim_V_c = [];

% state trajectory as coming from ode
sim_state = [];

% time steps
k = 1;

% SH closed-loop time frame
tspan = linspace(0,settings.delta,settings.int_queries);

% select initial state for SH simulation
state_init_temp = settings.x_0;

% select initial parameter estimate for simulation
theta_hat_temp = params.init_param;

% select initial critic weight
w_temp = settings.w_0;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% closed-loop simulation

% while loop
while k*settings.delta <= settings.sim_time + settings.delta
    
    % note: state_init_temp is the current state value x_k    
    
    
    %% control input selection
    
    % get sampled value of control
    if settings.system == 1
        if settings.ctrl == 0
            u_k = 0;
        elseif settings.ctrl == 1
            u_k = ACLF_Control_Car_exact(state_init_temp,params);
        elseif settings.ctrl == 2
            u_k = ACLF_Control_Car_approximate(state_init_temp,theta_hat_temp,params);
        elseif settings.ctrl == 3
            u_k = 0;
        elseif settings.ctrl == 4 && settings.critic_update ~= 3
            u_k_init = ACLF_Control_Car_approximate(state_init_temp,theta_hat_temp,params);
            [u_k,target_val,flag] = fmincon(@(u) TD_target(state_init_temp,u,w_temp,theta_hat_temp,settings,params),u_k_init,[],[],[],[],settings.u_lb,settings.u_ub,@(u) ctrl_constraint(state_init_temp,u,w_temp,theta_hat_temp,settings,params));
            sim_flag(k) = flag;

        end
    else
        if settings.ctrl == 0
            u_k = 0;
        elseif settings.ctrl == 1
            u_k = ACLF_Control_adaptive_cruise_exact(state_init_temp,params);
        elseif settings.ctrl == 2
            u_k = 0;
        elseif settings.ctrl == 3
            u_k = 0;
        elseif settings.ctrl == 4 && settings.critic_update ~= 3
            u_k_init = ACLF_Control_adaptive_cruise_exact(state_init_temp,params);
            [u_k,target_val,flag] = fmincon(@(u) TD_target(state_init_temp,u,w_temp,theta_hat_temp,settings,params),0,[],[],[],[],settings.u_lb,settings.u_ub,@(u) ctrl_constraint(state_init_temp,u,w_temp,theta_hat_temp,settings,params));
            sim_flag(k) = flag;
            if flag <=0
                u_k = ACLF_Control_adaptive_cruise_exact(state_init_temp,params);
            end

        end
        
    end
    
    % save sampled control to simulation data
    sim_input_k(:,k) = u_k;
    
    
    %% closed-loop
    
    % integrate dynamics over sampling time with sampled input
    if settings.system == 1
        [t,x] = ode45(@(t,x) sys_car(t,x,u_k,params),tspan,state_init_temp);
    else
        [t,x] = ode45(@(t,x) sys_cruise(t,x,u_k,params),tspan,state_init_temp);
    end
    x = x';
    
    
    %% get Lyapunov function value

    % at each query point, get value of LF - theta, being updated only at
    % sampling instances, is fixed
    for J = 1:size(x,2)
        if settings.system == 1
            %             [V_a,~] = ACLF_Car(x(:,J),params);
            [phi_of_x,~] = phi(x(:,J),settings,params);
            sim_V_c(1,(k-1)*settings.int_queries+ J) =  w_temp'*phi_of_x; + 0.5*(params.theta - theta_hat_temp)'*inv_gamma*(params.theta - theta_hat_temp);
        else
%             [V_a,~] = ACLF_Cruise(x(:,J),params);
            [phi_of_x,~] = phi(x(:,J),settings,params);
            sim_V_c(1,(k-1)*settings.int_queries+ J) = w_temp'*phi_of_x + 0.5*(params.theta - theta_hat_temp)'*inv_gamma*(params.theta - theta_hat_temp);
%             sim_V_c(1,(k-1)*settings.int_queries+ J) = V_a + 0.5*(params.theta - theta_hat_temp)'*inv_gamma*(params.theta - theta_hat_temp);
            
        end
    end
    
    
    %% critic weight update
    if settings.critic_update ~= 3
        % get new critic weight
        if settings.critic_update == 1
            % GD
            [phi_of_x,~] = phi(state_init_temp,settings,params);
            sim_w_inner(:,1) = w_temp;
            for I = 1:settings.GD_inner_loops
                w_temp = w_temp - settings.l_c*( w_temp'*phi_of_x - TD_target(state_init_temp,u_k,w_temp,theta_hat_temp,settings,params) )*phi_of_x;
                sim_w_inner(:,I+1) = w_temp;
            end
            
        else
            % Optimization
            w_temp = setting.w_0;
        end
        
        if settings.ctrl >= 3
            if flag <= 0
                % if decay could not be established by input
                w_temp = settings.recovery_weight;
            end
        end
    end


    % if in target ball, don't update
    if settings.system == 1 && norm(state_init_temp(2) - params.lambda_ref) <= params.ball_r
         w_temp = settings.recovery_weight;
    elseif settings.system == 2 && norm(state_init_temp(1) - params.v_ref) <= params.ball_r
         w_temp = settings.recovery_weight;
    end
    
    % save next critic weight to vector
    sim_w_k(:,k+1) = w_temp;
    
    %% parameter estimation update
    
    % get new parameter estimate in discrete dynamic
    if settings.ctrl < 3
        theta_hat_temp = theta_hat_temp + settings.delta*params.gamma*tau(state_init_temp,settings.recovery_weight,settings,params);

    else
        theta_hat_temp = theta_hat_temp + settings.delta*params.gamma*tau(state_init_temp,w_temp,settings,params);
    end
    
    % save next parameter estimate to simulation data
    sim_theta_hat_k(:,k+1) = theta_hat_temp;
    
    
    %% update state
    
    % add SH state trajectory element to vector
    sim_state = [sim_state x];
    
    
    % update state measure to be that of next sampling instance (= x_k+1)
    state_init_temp = x(:,end);
    
    k = k+1;
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% plots / figures

% get length of simulation data
t_length_state = size(sim_state,2);
t_length_input = size(sim_input_k,2);
t_length_V_c = size(sim_V_c,2);

% plot state
if settings.system == 1
%     fig = figure;
%     fig.Position = [400 400 1200 500];
%     subplot(2,3,1)
figure
    plot([0:t_length_state-1],sim_state(1,:),'b-')
    xticklabels(xticks*settings.delta/settings.int_queries)
    xlabel('time')
    ylabel('velocity')
%     subplot(2,3,2)
figure
    plot([0:t_length_state-1],sim_state(2,:),'r-')
    xticklabels(xticks*settings.delta/settings.int_queries)
    xlabel('time')
    ylabel('slip')
%     subplot(2,3,3)
figure
    plot([0:t_length_input-1],sim_input_k(1,:),'.')
    xticklabels(xticks*settings.delta)
    xlabel('time')
    ylabel('control')
%     subplot(2,3,4)
figure
    plot([0:t_length_input-1],sim_theta_hat_k(:,1:end-1),'--')
    xticklabels(xticks*settings.delta)
    xlabel('time')
    ylabel('parameter estimate')
%     subplot(2,3,5)
figure
    plot([0:t_length_input-1],sim_w_k(:,1:end-1),'--')
    xticklabels(xticks*settings.delta)
    xlabel('time')
    ylabel('critic weight')
%     subplot(2,3,6)
figure
    plot([0:t_length_V_c-1],sim_V_c(:,1:end),'-')
    xticklabels(xticks*settings.delta)
    xlabel('time')
    ylabel('V_c')
    xticklabels(xticks*settings.delta/settings.int_queries)
else
    fig = figure;
%     fig.Position = [400 400 1200 500];
%     subplot(2,3,1)
    plot([0:t_length_state-1],sim_state(1,:),'b-')
    xticklabels(xticks*settings.delta/settings.int_queries)
    xlabel('time')
    ylabel('velocity')
%     subplot(2,3,2)
    figure
    plot([0:t_length_state-1],sim_state(2,:),'r-')
    xticklabels(xticks*settings.delta/settings.int_queries)
    xlabel('time')
    ylabel('distance')
    figure
%     subplot(2,3,3)
    plot([0:t_length_input-1],sim_input_k(1,:),'.')
    xticklabels(xticks*settings.delta)
    xlabel('time')
    ylabel('control')
%     subplot(2,3,4)
figure
    plot([0:t_length_input-1],sim_theta_hat_k(:,1:end-1),'--')
    xticklabels(xticks*settings.delta)
    xlabel('time')
    ylabel('parameter estimate')
%     subplot(2,3,5)
figure
    plot([0:t_length_input-1],sim_w_k(:,1:end-1),'--')
    xticklabels(xticks*settings.delta)
    xlabel('time')
    ylabel('critic weight')
    legend('w_1','w_2','w_3','w_4')
%     subplot(2,3,6)
figure
    plot([0:t_length_V_c-1],sim_V_c(1,1:end),'-')
    xticklabels(xticks*settings.delta)
    xlabel('time')
    ylabel('V_c')
    xticklabels(xticks*settings.delta/settings.int_queries)
end


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% parameter estimation
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function tau_of_x = tau(x,w,settings,params)
% get regressor and its derivative
[~,phi_of_x_dot] = phi(x,settings,params);

tau_of_x = (w'*phi_of_x_dot*F_drift(x,settings,params))';

end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% Drift F(x) theta as used in parameter estimator
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function F_of_x = F_drift(x,settings,params)
if settings.system == 1
% as per Nakakumi 2008
v = x(1);
lambda = x(2);

% angular speed
omega = (v - lambda *v)/params.r;

% friction coefficient
Delta_mu = -0.7*lambda;
mu = params.c_1*(1 - exp(-params.c_2*lambda)) - params.c_3*lambda + Delta_mu;

% braking torque
tau_f = params.sigma_1*(v^2) + params.sigma_2*v;

% coefficients
a_1 = params.r*params.d/params.J;
a_2 = params.r/params.J;
a_3 = params.r/params.m;

% auxiliary funciton
f = (1/params.m)*(1 - lambda) + (params.r^2)/params.J;

% drift matrix /vector
Phi_of_x_1 = -a_3*omega/(v^2);
Phi_of_x_2 = (params.m*params.g/v)*f*(1 -exp(-params.eps_sys*lambda) );
Phi_of_x_3 = -(params.m*params.g/v)*f*lambda;
Phi_of_x_4 = (params.m*params.g/v)*f*(lambda - params.lambda_ref);
Phi_of_x = [Phi_of_x_1;Phi_of_x_2;Phi_of_x_3;Phi_of_x_4];

% Nakakumi use a different layout for tau so we extend F to match theory
F_of_x = [zeros(1,size(params.init_param,1));Phi_of_x'];

else
    % as per Taylor 2020
    v = x(1);
    D = x(2);
    
    F_of_x = -1/params.m*[1 v v^2; 0 0 0];
end
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% regressor
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [phi_of_x,phi_of_x_dot] = phi(x,settings,params)

if settings.system == 1
    phi_of_x = [0*x(1)^2;0*x(1)*(x(2)-params.lambda_ref);(x(2)-params.lambda_ref)^2];
    phi_of_x_dot = [0*2*x(1) 0;0*(x(2)-params.lambda_ref) 0*x(1); 0 2*(x(2)-params.lambda_ref)];
else
    phi_of_x = [(x(1) - params.v_ref)^2;0.01*(x(1) - params.v_ref)^4;0*(x(1) - params.v_ref)*x(2);0*x(2)^2];
    phi_of_x_dot = [2*(x(1) - params.v_ref) 0;0.01*4*(x(1) - params.v_ref)^3 0; 0*x(2) 0*(x(1) - params.v_ref); 0 0*2*x(2)];
end
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% target of residual error
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function J_BE = TD_target(x,u,w,theta,settings,params)

if settings.system == 1
    % train along estimated dynamics
    [phi_of_fx,~] = phi(x + settings.delta*sys_car_pred(x,u,theta,params),settings,params);
    
    % train along true dynamics
    % [phi_of_fx,~] = phi(x + settings.delta*sys_car(5,x,u,params),settings,params);
else
    [phi_of_fx,~] = phi(x + settings.delta*sys_cruise_pred(x,u,theta,params),settings,params);
end

% [~,phi_of_fx_dot] = phi(x,settings,params);
J_BE = stage_cost(x,u,settings) + w'*phi_of_fx;

% [V_a,~] = ACLF_Car(x + settings.delta*sys_car_pred(x,u,theta,params),params);
% J_BE = stage_cost(x,u,settings) + V_a;

end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% HJB
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function HJB_RH = HJB(x,u,w,theta,settings,params)

if settings.system == 1
    % train along estimated dynamics
    [~,phi_of_fx_dot] = phi(x,settings,params);
    HJB_RH = stage_cost(x,u,settings) + w'*phi_of_fx_dot*sys_car_pred(x,u,theta,params);
    
else
    [~,phi_of_fx_dot] = phi(x + settings.delta*sys_cruise_pred(x,u,theta,params),settings,params);
    HJB_RH = stage_cost(x,u,settings) + w'*phi_of_fx_dot*sys_cruise_pred(x,u,theta,params);
end

end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% stage cost
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function l_of_xu = stage_cost(x,u,settings)

l_of_xu = x'*settings.Q*x + u'*settings.R*u;

end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% objective for simultaneous optimization
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function obj = objective(z,x,w_temp,theta_hat,settings,params)
u = z(1);
w = z(2:end,1);

% minimizing u
u_min = TD_target(x,u,w_temp,theta_hat,settings,params);

% minimizing ls for w
w_min = (TD_target(x,u,w,theta_hat,settings,params))^2;


obj = u_min + w_min;
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% constraint for simultaneous optimization
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [c,ceq] = contraint_w_u(z,x,theta_hat,settings,params)
u = z(1);
w = z(2:end,1);

C1 = 0;
if settings.system == 1
    v = x(1);
    lambda = x(2);
    V_dot = params.k_feedback*(lambda - params.lambda_ref)^2;
    C1 = w'*phi_of_x_dot*sys_car_pred(x,u,theta_hat,params) + V_dot;
else
    v = x(1);
    D = x(2);
    [V_a,~] = ACLF_Cruise(x,params);
    V_dot = params.eps_LF*V_a;
    C1 = w'*phi_of_x_dot*sys_cruise_pred(x,u,theta_hat,params) + V_dot;
end


c = C1;
ceq = [];
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% Decay Constraint for Input Optimization
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [c,ceq] = ctrl_constraint(x,u,w,theta_hat,settings,params)

C1 = 0;
[~,phi_of_x_dot] = phi(x,settings,params);

if settings.system == 1
    v = x(1);
    lambda = x(2);
    V_dot = params.k_feedback*(lambda - params.lambda_ref)^2;
    C1 = w'*phi_of_x_dot*sys_car_pred(x,u,theta_hat,params) + V_dot;
else
    v = x(1);
    D = x(2);
    [V_a,~] = ACLF_Cruise(x,params);
    V_dot = params.eps_LF*V_a;
    C1 = w'*phi_of_x_dot*sys_cruise_pred(x,u,theta_hat,params) + V_dot;
end

ceq = [];
c = C1;
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%




%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Car Traction Control Problem Functions

%% ACLF Car Traction Control
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [V_a,V_a_dot] = ACLF_Car(x,params)
% as per Nakakumi 2008
v = x(1);
lambda = x(2);

V_a = 0.5*(lambda - params.lambda_ref)^2;
V_a_dot = lambda - params.lambda_ref;
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% ACLF Controller / Feedback Car Traction Control
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [u] = ACLF_Control_Car_exact(x,params)
% as per Nakakumi 2008
v = x(1);
lambda = x(2);

% angular speed
omega = (v - lambda *v)/params.r;

% friction coefficient
Delta_mu = -0.7*lambda;
mu = params.c_1*(1 - exp(-params.c_2*lambda)) - params.c_3*lambda + Delta_mu;

% braking torque
tau_f = params.sigma_1*(v^2) + params.sigma_2*v;

% coefficients
a_1 = params.r*params.d/params.J;
a_2 = params.r/params.J;
a_3 = params.r/params.m;

% auxiliary funciton
f = (1/params.m)*(1 - lambda) + (params.r^2)/params.J;

% feedback to add to compensator
u_lin = -params.k_feedback*(lambda - params.lambda_ref);

% control signal
u = (v/a_2)*(a_1*omega/v + params.m*params.g/v*f*mu - a_3*omega/(v^2)*tau_f - u_lin);
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% ACLF Controller / Feedback Car Traction Control with estimated parameters
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [u] = ACLF_Control_Car_approximate(x,theta_hat,params)
% as per Nakakumi 2008
v = x(1);
lambda = x(2);

tau_f_hat = theta_hat(1);
rho_hat = theta_hat(2);
c_3_hat = theta_hat(3);
M_hat = theta_hat(4);

% angular speed
omega = (v - lambda *v)/params.r;

% friction coefficient
Delta_mu = -0.7*lambda;
mu = params.c_1*(1 - exp(-params.c_2*lambda)) - params.c_3*lambda + Delta_mu;

% braking torque
tau_f = params.sigma_1*(v^2) + params.sigma_2*v;

% coefficients
a_1 = params.r*params.d/params.J;
a_2 = params.r/params.J;
a_3 = params.r/params.m;

% auxiliary funciton
f = (1/params.m)*(1 - lambda) + (params.r^2)/params.J;

% control signal
u = a_1/a_2*omega + (v/a_2*params.k_feedback + params.m*params.g/a_2*f*M_hat)*(lambda - params.lambda_ref) - a_3*omega/(a_2*v)*tau_f_hat + params.m*params.g/a_2*f*( rho_hat*(1 - exp(-params.eps_sys*lambda)) - c_3_hat*lambda);
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% system: car traction
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function f_of_xu = sys_car(t,x,u,params)
% as per Nakakumi 2008
v = x(1);
lambda = x(2);

% angular speed
omega = (v - lambda *v)/params.r;

% friction coefficient
Delta_mu = -0.7*lambda;
mu = params.c_1*(1 - exp(-params.c_2*lambda)) - params.c_3*lambda + Delta_mu;

% braking torque
tau_f = params.sigma_1*(v^2) + params.sigma_2*v;

% coefficients
a_1 = params.r*params.d/params.J;
a_2 = params.r/params.J;
a_3 = params.r/params.m;

% auxiliary function
f = (1/params.m)*(1 - lambda) + (params.r^2)/params.J;

% right hand side / vector field
x_1_dot = (1/params.m)*(params.m*params.g*mu - tau_f);
x_2_dot = a_1*omega/v + (params.m*params.g)/v*f*mu - a_2*(1/v)*u - a_3*omega/(v^2)*tau_f;

f_of_xu = [x_1_dot;x_2_dot];
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% system: car traction (for prediction)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function f_of_xu = sys_car_pred(x,u,theta_hat,params)
% as per Nakakumi 2008
v = x(1);
lambda = x(2);

tau_f_hat = theta_hat(1);
rho_hat = theta_hat(2);
c_3_hat = theta_hat(3);
M_hat = theta_hat(4);

% angular speed
omega = (v - lambda *v)/params.r;

% friction coefficient
Delta_mu = -0.7*lambda;
mu = params.c_1*(1 - exp(-params.c_2*lambda)) - c_3_hat*lambda + Delta_mu;

% braking torque
% tau_f = params.sigma_1*(v^2) + params.sigma_2*v;

% coefficients
a_1 = params.r*params.d/params.J;
a_2 = params.r/params.J;
a_3 = params.r/params.m;

% auxiliary funciton
f = (1/params.m)*(1 - lambda) + (params.r^2)/params.J;

% right hand side / vector field
x_1_dot = (1/params.m)*(params.m*params.g*mu - tau_f_hat);
x_2_dot = a_1*omega/v + (params.m*params.g)/v*f*mu - a_2*(1/v)*u - a_3*omega/(v^2)*tau_f_hat;

f_of_xu = [x_1_dot;x_2_dot];
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% Adaptive Cruise Control Problem Functions

%% ACLF Car Traction Control
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [V_a,V_a_dot] = ACLF_Cruise(x,params)
% as per Taylor 2020
v = x(1);
D = x(2);

V_a = (v - params.v_ref)^2;
V_a_dot = 2*(v - params.v_ref);
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% ACLF Controller / Feedback adaptive cruise
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [u] = ACLF_Control_adaptive_cruise_exact(x,params)
% as per Taylor 2020
v = x(1);
D = x(2);

% F_r
F_r = params.f_0 + params.f_1*(v + params.v_ref) + params.f_2*(v + params.v_ref)^2;

% control signal
u = -params.eps_LF*params.m/2*(v - params.v_ref) + F_r;
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% system: adaptive cruise dynamics
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function f_of_xu = sys_cruise(t,x,u,params)
% as per Taylor 2020
v = x(1);
D = x(2);

% right hand side / vector field
x_1_dot = - 1/params.m*( params.f_0 + v*params.f_1 + (v^2)*params.f_2) + 1/params.m*u;
x_2_dot = params.v_0 - v;

f_of_xu = [x_1_dot;x_2_dot];
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% system: adaptive cruise dynamics (for prediction)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function f_of_xu = sys_cruise_pred(x,u,theta_hat,params)
% as per Taylor 2020
v = x(1);
D = x(2);

f_0_hat = theta_hat(1);
f_1_hat = theta_hat(2);
f_2_hat = theta_hat(3);

% right hand side / vector field
x_1_dot = - 1/params.m*( f_0_hat + v*f_1_hat + (v^2)*f_2_hat) + 1/params.m*u;
x_2_dot = params.v_0 - v;

f_of_xu = [x_1_dot;x_2_dot];
end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

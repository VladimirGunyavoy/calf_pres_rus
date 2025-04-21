%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% main file / run
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
clc;
clear all;
close all;

plot_data = struct;
X_1 = [70:5:110];
X_2 = [0.05:0.025:0.5];
% X_1 = [80];
% X_2 = [0.35];
% X_1 = [97.5];
% X_2 = [0.225];

% for I = 4:-1:3
 for I = 3:1:4
    for L1 = 1:length(X_1)
        for L2 = 1: length(X_2)
            % Initial Condition:
X_init = [X_1(L1);X_2(L2)];
v_0 = X_init(1);
s_0 = X_init(2);
omega_0 = (v_0 -s_0*v_0)/0.3;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%% BEGIN USER SETTINGS %%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% simulation time
T_sim = 4;

% continuous (0) or sampled control (1)
sampling = 0;
% not required; "controller" fcn in Simulink with sample time

% ctrl sampling time 
delta_T = 0.01;
% info: discarded when "ctrl_sample = 0"

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% asphalt condition: 
% dry asphalt:                  0
% snowy asphalt:                1

road_mode = 0;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% control mode: choose one
% autonomous system u=0:            0
% non adaptive compensation:        1
% ADP feedback:                     2
% ACLF feedback:                    3
% ACLF-ADP hybrid:                  4

ctrl_mode = I;

% target ball radius |x|<= ball_r
% ball_r = 0.1;
ball_r = 0.025;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%% END USER SETTINGS %%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% system settings

% parameters
m = 300;                % mass
J = 13;                 % wheel inertia
r = 0.3;                % wheel radius
d = 5;                  % damping coefficient
g = 9.81;
P_sys = [m;J;r;d;g];

a_1 = r*d/J;
a_2 = r/J;
a_3 = r/m;
a_coeffs = [a_1;a_2;a_3];

% dry asphalt
c_1 = 1.2801;
c_2 = 23.99;
c_3 = 0.52;
if road_mode == 0
    
else
    % snowy asphalt
    c_1 = 0.1946;
    c_2 = 94.129;
    c_3 = 0.0646;
end
C_mu = [c_1;c_2;c_3];

% initial states
% v_0 = 100;                      % speed km/h

% omega_0 = 0;                    % angular wheel speed

% s_0 = (v_0 - r*omega_0)/v_0;    % slip

x_0 = [v_0; s_0; omega_0];

% slip set point
s_star = 0.2;

% controller gain k (as in Nakakuki 2008)
k = 30;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% adaptation setting

% initial parameters
theta_0 = [0;0;0;0];

% tuning law parameters
Gamma = diag(10*ones(4,1));

% eps < c_2
adapt_eps = 20;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%% ADP setting

% feasible parameter to recover (A)CLF 
ADP_feas_w = [0;0.5];

% learning parameter norm bound [lb;ub]
norm_bound_w = [0.1;20];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

fprintf(['\n Initial state: [%d,%d] \n'],X_init(1,1),X_init(2,1));
simOut = sim('car_traction_control');
plot_data.routine(I).cost.init_state(L1,L2) = simOut.sim_cost.Data(end,1);
% plot_data.routine(I).cost.init_state(L1,L2) = simOut.sim_cost;
plot_data.routine(I).state.init_state(L1,L2) = simOut.sim_state;
plot_data.routine(I).input.init_state(L1,L2) = simOut.sim_u;
plot_data.routine(I).param.init_state(L1,L2) = simOut.sim_param;
plot_data.routine(I).weights.init_state(L1,L2) = simOut.sim_weights;
        end
    end
end


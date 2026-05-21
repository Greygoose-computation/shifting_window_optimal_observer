%% the helper function 
%% fix the path 
addpath('data')

%% load the fixed params and data 
run('mdl_params.m');
%load('Steering_distance_data.mat');
load('Steering_distance_data_steady_state_42.mat');

%% extract the params 
m   = car.m;
Jz  = car.Jz;
f   = car.f;
b   = car.b;
C12 = car.C12;
C34 = car.C34;
N   = est.N;
 
%% prepare the data 
raw_data = T_final.SteeringAngle(100:850);
pad_data = data_prep(T_final.SteeringAngle(100:850), N); %% 
pad_data = pad_data(:);  % Ensure column vector

% *** CONVERT TO RADIANS ***
pad_data = deg2rad(pad_data);
fprintf('Steering converted to radians: [%.2f°, %.2f°] -> [%.4f, %.4f] rad\n', ...
    min(raw_data), max(raw_data), min(pad_data), max(pad_data));

%% main loop
% determine the number of loops 
total_index = length(pad_data) / N; %% number of windows

% INITIAL STATE
x_current = [30; 0; 0]; % [vx; vy; yaw_rate] % current speed of the vehicle enters here!!!!!!!!!!!!!!

%% Optimization settings
lb = -4 * ones(N, 1); %% the acceleration bound coming from the accelration limit from the predictive model( **type 1** )
ub =  4 * ones(N, 1);
ax0 = zeros(N, 1);  % Current vehicle acceleration goes here , now it is 0

options = optimoptions('fmincon',...
    'Algorithm','sqp',...
    'Display','iter',...
    'MaxIterations',1,...
    'MaxFunctionEvaluations',750,...
    'OptimalityTolerance', 0.25,...
    'ConstraintTolerance', 0.5,...
    'StepTolerance', 1e-2,...
    'UseParallel', false);

% Storage for results
ax_all = zeros(N * total_index, 1); % declare zeros fo
x_trajectory = zeros(3, total_index + 1);
x_trajectory(:, 1) = x_current;

fprintf('\nStarting optimization for %d sections...\n', total_index);




%% Main optimization loop
tic;
for i = 1:total_index
    tic
    fprintf('Section %d/%d\n', i, total_index);
    
    % Extract steering data for this segment
    delta_steering = pad_data((i-1)*N + 1 : i*N);
    
    % Distance increments
    ds_vec = 1 * ones(N, 1);  % 1m data set 
    
    % Optimize acceleration for this segment
    ax_opt = fmincon(@(ax) cost_functions(ax, x_current, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34), ...
                     ax0, [], [], [], [], lb, ub, ...
                     @(ax) mdl_constraints(ax, x_current, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34), ...
                     options);
    
    % Store results
    ax_all((i-1)*N + 1 : i*N) = ax_opt;
    
    % Update initial state for next iteration
    x_current = simulate_final_state(ax_opt, x_current, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34);
    x_trajectory(:, i+1) = x_current;
    
    % warm start - for the next stage 
    ax0 = ax_opt;
    %ax0 = zeros(N * total_index, 1);
    toc;
end

fprintf('Optimization complete!\n');
toc;
%% HELPER FUNCTION: Simulate final state for the update 
function x_final = simulate_final_state(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34)
    x = x0;
    for k = 1:N-1
        dx_ds = vehicle_model(x, delta_steering(k), ax(k), m, Jz, f, b, C12, C34);
        x = x + ds_vec(k) * dx_ds;
    end
    x_final = x;
end









%% add path 
addpath('data')

%% load the fixed params and data 
run('mdl_params.m');
% load('Steering_distance_data.mat');                    %UK Highway road --> 2.2 Km

% load('Steering_distance_data_steady_state_42.mat');   %Steady state cornering

%load('Steering_distance_data_UK_Highway_Dry.mat');
load('Steering_distance_data_circular42_new.mat');

%% extract the parameters
m   = car.m;
Jz  = car.Jz;
f   = car.f;
b   = car.b;
C12 = car.C12;
C34 = car.C34;
N   = est.N;
mu = car.meu;
Fz_f = car.Fzf;
Fz_r = car.Fzr;

%% prepare the data 
raw_data = T_final.SteeringAngle;
pad_data = data_prep(T_final.SteeringAngle, N); %% 100:850
pad_data = pad_data(:);  % Ensure column vector

% *** CONVERT TO RADIANS ***
% pad_data = deg2rad(pad_data);
% fprintf('Steering converted to radians: [%.2f°, %.2f°] -> [%.4f, %.4f] rad\n', ...
%     min(raw_data), max(raw_data), min(pad_data), max(pad_data));
% 
%% main loop
% determine the number of loops 
total_index = length(pad_data) / N; %% number of windows

%Current speed of the vehicle enters here
u = 13; %m/s

% INITIAL STATE
x_current = [u ; 0; 0]; % [vx; vy; yaw_rate]

%% Optimization settings
% ax is the long acc bound to the vehicle coming from base model (type 1)
ax = 1.47;
lb = -ax * ones(N, 1); 
ub =  ax * ones(N, 1);
ax0 = zeros(N, 1);  % Current vehicle acceleration goes here , now it is 0

options = optimoptions('fmincon',...
    'Algorithm','sqp',...
    'Display','iter',...
    'MaxIterations',5,...
    'MaxFunctionEvaluations',750,...
    'OptimalityTolerance', 0.5,...
    'ConstraintTolerance', 0.1,... 
    'StepTolerance', 1e-2,...
    'UseParallel', false);

% Storage for results
ax_all = zeros(N * total_index, 1); % declare zeros fo
x_trajectory = zeros(3, total_index + 1);
x_trajectory(:, 1) = x_current;

fprintf('\nStarting optimization for %d sections...\n', total_index);




%% Main optimization loop
%% Main optimization loop

t_total = tic;   % Total timer

for i = 1:total_index

    t_iter = tic;   % Iteration timer

    fprintf('Section %d/%d\n', i, total_index);

    % Extract steering data for this segment
    delta_steering = pad_data((i-1)*N + 1 : i*N);

    % Distance increments
    ds_vec = 1 * ones(N, 1);  % 1m dataset

    % Optimize acceleration for this segment
    ax_opt = fmincon(@(ax) cost_functions(ax, x_current,...
                     delta_steering, ds_vec, N,...
                     m, Jz, f, b, C12, C34,...
                     mu, Fz_f, Fz_r), ...
                     ax0, [], [], [], [], lb, ub,...
                     @(ax) mdl_constraints(ax, x_current,...
                     delta_steering, ds_vec, N,...
                     m, Jz, f, b, C12, C34,...
                     mu, Fz_f, Fz_r), ...
                     options);

    % Store results
    ax_all((i-1)*N + 1 : i*N) = ax_opt;

    % Update initial state
    x_current = simulate_final_state(ax_opt, x_current,...
                    delta_steering, ds_vec, N,...
                    m, Jz, f, b, C12, C34,...
                    mu, Fz_f, Fz_r);

    x_trajectory(:, i+1) = x_current;

    % Warm start
    ax0 = ax_opt;

    %% Iteration time
    iter_time = toc(t_iter);

    fprintf('Iteration %d completed in %.3f seconds\n\n', ...
             i, iter_time);

end

%% Total optimization time
total_time = toc(t_total);

fprintf('Optimization complete!\n');
fprintf('Total elapsed time: %.3f seconds\n', total_time);
%% HELPER FUNCTION: Simulate final state for the update 
function x_final = simulate_final_state(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34,mu, Fz_f, Fz_r)
    x = x0;
    for k = 1:N-1
        dx_ds = vehicle_model(x, delta_steering(k), ax(k), m, Jz, f, b, C12, C34,  mu, Fz_f, Fz_r);
        x = x + ds_vec(k) * dx_ds;
    end
    x_final = x;
end









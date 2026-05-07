%% the helper function 
%% fix the path 
addpath('data')

%% load the fixed params and data 
run('mdl_params.m');
load('Steering_distance_data.mat');

%% extract the params 
m   = car.m;
Jz  = car.Jz;
f   = car.f;
b   = car.b;
C12 = car.C12;
C34 = car.C34;
N   = est.N;
 
%% prepare the data 
raw_data = T_final.SteeringAngle;
pad_data = data_prep(T_final.SteeringAngle, N);
pad_data = pad_data(:);  % Ensure column vector

% *** CRITICAL FIX: CONVERT TO RADIANS ***
pad_data = deg2rad(pad_data);
fprintf('Steering converted to radians: [%.2f°, %.2f°] -> [%.4f, %.4f] rad\n', ...
    min(raw_data), max(raw_data), min(pad_data), max(pad_data));

%% main loop
% determine the number of loops 
total_index = length(pad_data) / N;
assert(mod(total_index, 1) == 0, 'Length must be exact multiple of N');

% INITIAL STATE
x_current = [20; 0; 0]; % [vx; vy; yaw_rate]

%% Optimization settings (OUTSIDE loop - only create once)
lb = -6 * ones(N, 1);
ub =  6 * ones(N, 1);
ax0 = zeros(N, 1);  % Initial guess for acceleration

options = optimoptions('fmincon',...
    'Algorithm','sqp',...
    'Display','iter',...
    'MaxIterations',200,...
    'MaxFunctionEvaluations',5e4,...
    'OptimalityTolerance', 0.2,...
    'ConstraintTolerance', 0.2,...
    'StepTolerance', 1e-2,...
    'UseParallel', false);

% Storage for results
ax_all = zeros(N * total_index, 1);
x_trajectory = zeros(3, total_index + 1);
x_trajectory(:, 1) = x_current;

fprintf('\nStarting optimization for %d sections...\n', total_index);

%% plot the data 
%% =========================
% PLOTTING RESULTS
%% =========================

% First, reconstruct the full trajectory from stored results
fprintf('\nReconstructing full trajectory...\n');

% Create full state trajectory
x_full = zeros(3, N * total_index);
s_vec_full = zeros(1, N * total_index);

x = x_trajectory(:, 1);  % Initial state
idx = 1;

for i = 1:total_index
    % Extract segment data
    delta_steering_seg = pad_data((i-1)*N + 1 : i*N);
    ax_seg = ax_all((i-1)*N + 1 : i*N);
    ds_vec = 1 * ones(N, 1);
    
    % Simulate forward
    for k = 1:N
        x_full(:, idx) = x;
        s_vec_full(idx) = (idx - 1) * 1;  % Assuming ds = 1m
        
        if k < N
            dx_ds = vehicle_model(x, delta_steering_seg(k), ax_seg(k), m, Jz, f, b, C12, C34);
            x = x + ds_vec(k) * dx_ds;
        end
        idx = idx + 1;
    end
end

% Extract state variables
vx_full = x_full(1, :)';
vy_full = x_full(2, :)';
r_full = x_full(3, :)';

%% =========================
% COMPUTE GLOBAL PATH (X, Y)
%% =========================

X = zeros(length(vx_full), 1);
Y = zeros(length(vx_full), 1);
psi = zeros(length(vx_full), 1);

ds = 1.0;  % Distance increment

for k = 2:length(vx_full)
    psi(k) = psi(k-1) + (r_full(k-1) / vx_full(k-1)) * ds;
    X(k) = X(k-1) + cos(psi(k-1)) * ds;
    Y(k) = Y(k-1) + sin(psi(k-1)) * ds;
end

%% =========================
% COMPUTE ADDITIONAL METRICS
%% =========================

% Slip angles
alpha_f = zeros(length(vx_full), 1);
alpha_r = zeros(length(vx_full), 1);

for k = 1:length(vx_full)
    delta_k = pad_data(k);
    alpha_f(k) = (vy_full(k) + f*r_full(k))/vx_full(k) - delta_k;
    alpha_r(k) = (vy_full(k) - b*r_full(k))/vx_full(k);
end

% Lateral acceleration
ay = zeros(length(vx_full)-1, 1);
for k = 1:length(vx_full)-1
    ay(k) = (vy_full(k+1) - vy_full(k)) * vx_full(k) / ds + r_full(k) * vx_full(k);
end

%% =========================
% CREATE PLOTS
%% =========================

figure('Position', [50 50 1600 1000], 'Color', 'w');

% 1. Optimal Acceleration
subplot(3, 4, 1)
plot(s_vec_full, ax_all, 'k-', 'LineWidth', 2);
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('a_x [m/s²]', 'FontSize', 10, 'FontWeight', 'bold');
title('Longitudinal Acceleration', 'FontSize', 11, 'FontWeight', 'bold');
xlim([0 max(s_vec_full)]);

% 2. Velocity Profile
subplot(3, 4, 2)
plot(s_vec_full, vx_full, 'b-', 'LineWidth', 2);
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('v_x [m/s]', 'FontSize', 10, 'FontWeight', 'bold');
title('Longitudinal Velocity', 'FontSize', 11, 'FontWeight', 'bold');
xlim([0 max(s_vec_full)]);
ylim([0 max(vx_full)+2]);

% 3. Lateral Velocity
subplot(3, 4, 3)
plot(s_vec_full, vy_full, 'r-', 'LineWidth', 2);
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('v_y [m/s]', 'FontSize', 10, 'FontWeight', 'bold');
title('Lateral Velocity', 'FontSize', 11, 'FontWeight', 'bold');
xlim([0 max(s_vec_full)]);

% 4. Yaw Rate
subplot(3, 4, 4)
plot(s_vec_full, r_full, 'm-', 'LineWidth', 2);
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('r [rad/s]', 'FontSize', 10, 'FontWeight', 'bold');
title('Yaw Rate', 'FontSize', 11, 'FontWeight', 'bold');
xlim([0 max(s_vec_full)]);

% 5. Steering Angle
subplot(3, 4, 5)
plot(s_vec_full, rad2deg(pad_data), 'g-', 'LineWidth', 2);
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('\delta [deg]', 'FontSize', 10, 'FontWeight', 'bold');
title('Steering Input', 'FontSize', 11, 'FontWeight', 'bold');
xlim([0 max(s_vec_full)]);

% 6. Heading Angle
subplot(3, 4, 6)
plot(s_vec_full, rad2deg(psi), 'c-', 'LineWidth', 2);
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('\psi [deg]', 'FontSize', 10, 'FontWeight', 'bold');
title('Heading Angle', 'FontSize', 11, 'FontWeight', 'bold');
xlim([0 max(s_vec_full)]);

% 7. Slip Angles
subplot(3, 4, 7)
plot(s_vec_full, rad2deg(alpha_f), 'b-', 'LineWidth', 2); hold on;
plot(s_vec_full, rad2deg(alpha_r), 'r-', 'LineWidth', 2);
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('Slip Angle [deg]', 'FontSize', 10, 'FontWeight', 'bold');
title('Tire Slip Angles', 'FontSize', 11, 'FontWeight', 'bold');
legend('Front', 'Rear', 'Location', 'best', 'FontSize', 9);
xlim([0 max(s_vec_full)]);

% 8. Lateral Acceleration
subplot(3, 4, 8)
plot(s_vec_full(1:end-1), ay, 'Color', [0.8 0.4 0], 'LineWidth', 2);
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('a_y [m/s²]', 'FontSize', 10, 'FontWeight', 'bold');
title('Lateral Acceleration', 'FontSize', 11, 'FontWeight', 'bold');
xlim([0 max(s_vec_full)]);

% 9. Vehicle Trajectory (Top View)
subplot(3, 4, [9, 10, 11, 12])
plot(X, Y, 'b-', 'LineWidth', 3);
hold on;
plot(X(1), Y(1), 'go', 'MarkerSize', 16, 'MarkerFaceColor', 'g', 'LineWidth', 2);
plot(X(end), Y(end), 'ro', 'MarkerSize', 16, 'MarkerFaceColor', 'r', 'LineWidth', 2);

% Add arrows to show direction every 50m
arrow_spacing = 50;
for k = 1:arrow_spacing:length(X)-1
    dx_arrow = X(k+1) - X(k);
    dy_arrow = Y(k+1) - Y(k);
    quiver(X(k), Y(k), dx_arrow*5, dy_arrow*5, 0, 'k', 'LineWidth', 1.5, 'MaxHeadSize', 2);
end

grid on;
axis equal;
xlabel('X [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('Y [m]', 'FontSize', 10, 'FontWeight', 'bold');
title('Vehicle Trajectory (Top View)', 'FontSize', 12, 'FontWeight', 'bold');
legend('Path', 'Start', 'Finish', 'Location', 'best', 'FontSize', 10);

sgtitle(sprintf('Vehicle Dynamics Optimization - %d Sections (N=%d per section)', total_index, N), ...
    'FontSize', 14, 'FontWeight', 'bold');

%% =========================
% SUMMARY STATISTICS
%% =========================

fprintf('\n===== OPTIMIZATION SUMMARY =====\n');
fprintf('Number of sections: %d\n', total_index);
fprintf('Horizon length per section: %d\n', N);
fprintf('Total distance: %.1f m\n', max(s_vec_full));
fprintf('\n--- Speed Statistics ---\n');
fprintf('Average speed: %.2f m/s (%.1f km/h)\n', mean(vx_full), mean(vx_full)*3.6);
fprintf('Max speed: %.2f m/s (%.1f km/h)\n', max(vx_full), max(vx_full)*3.6);
fprintf('Min speed: %.2f m/s (%.1f km/h)\n', min(vx_full), min(vx_full)*3.6);
fprintf('\n--- Acceleration Statistics ---\n');
fprintf('Max acceleration: %.2f m/s²\n', max(ax_all));
fprintf('Max braking: %.2f m/s²\n', min(ax_all));
fprintf('Mean |ax|: %.2f m/s²\n', mean(abs(ax_all)));
fprintf('\n--- Lateral Dynamics ---\n');
fprintf('Max lateral velocity: %.2f m/s\n', max(abs(vy_full)));
fprintf('Max yaw rate: %.2f rad/s (%.1f deg/s)\n', max(abs(r_full)), max(abs(r_full))*180/pi);
fprintf('Max lateral acceleration: %.2f m/s²\n', max(abs(ay)));
fprintf('\n--- Tire Slip ---\n');
fprintf('Max front slip angle: %.2f deg\n', max(abs(alpha_f))*180/pi);
fprintf('Max rear slip angle: %.2f deg\n', max(abs(alpha_r))*180/pi);
fprintf('\n--- Path Geometry ---\n');
fprintf('Path length: %.2f m\n', sum(sqrt(diff(X).^2 + diff(Y).^2)));
fprintf('Straight-line displacement: %.2f m\n', sqrt((X(end)-X(1))^2 + (Y(end)-Y(1))^2));
fprintf('Final heading: %.1f deg\n', rad2deg(psi(end)));
fprintf('================================\n');

%% =========================
% ADDITIONAL PLOTS (Optional - Individual Windows)
%% =========================

% Acceleration Phase Portrait
figure('Position', [100 100 800 600], 'Color', 'w');
scatter(vx_full, ax_all, 30, s_vec_full, 'filled');
colorbar;
xlabel('Velocity v_x [m/s]', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Acceleration a_x [m/s²]', 'FontSize', 12, 'FontWeight', 'bold');
title('Acceleration vs Velocity (colored by distance)', 'FontSize', 13, 'FontWeight', 'bold');
grid on;

% State Transitions Between Sections
figure('Position', [150 150 1000 400], 'Color', 'w');

subplot(1, 3, 1)
plot(1:total_index+1, x_trajectory(1, :), 'bo-', 'LineWidth', 2, 'MarkerSize', 8, 'MarkerFaceColor', 'b');
grid on;
xlabel('Section Number', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('v_x [m/s]', 'FontSize', 11, 'FontWeight', 'bold');
title('Velocity at Section Boundaries', 'FontSize', 12, 'FontWeight', 'bold');

subplot(1, 3, 2)
plot(1:total_index+1, x_trajectory(2, :), 'ro-', 'LineWidth', 2, 'MarkerSize', 8, 'MarkerFaceColor', 'r');
grid on;
xlabel('Section Number', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('v_y [m/s]', 'FontSize', 11, 'FontWeight', 'bold');
title('Lateral Velocity at Boundaries', 'FontSize', 12, 'FontWeight', 'bold');

subplot(1, 3, 3)
plot(1:total_index+1, x_trajectory(3, :), 'mo-', 'LineWidth', 2, 'MarkerSize', 8, 'MarkerFaceColor', 'm');
grid on;
xlabel('Section Number', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('r [rad/s]', 'FontSize', 11, 'FontWeight', 'bold');
title('Yaw Rate at Boundaries', 'FontSize', 12, 'FontWeight', 'bold');

sgtitle('State Continuity Across Optimization Sections', 'FontSize', 13, 'FontWeight', 'bold');

fprintf('\nPlotting complete!\n');


%% Main optimization loop
for i = 1:total_index
    fprintf('Section %d/%d\n', i, total_index);
    
    % Extract steering data for this segment
    delta_steering = pad_data((i-1)*N + 1 : i*N);
    
    % Distance increments (adjust if you have actual distance data)
    ds_vec = 1 * ones(N, 1);
    
    % Optimize acceleration for this segment
    ax_opt = fmincon(@(ax) cost_function(ax, x_current, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34), ...
                     ax0, [], [], [], [], lb, ub, ...
                     @(ax) constraints(ax, x_current, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34), ...
                     options);
    
    % Store results
    ax_all((i-1)*N + 1 : i*N) = ax_opt;
    
    % Update initial state for next iteration
    x_current = simulate_final_state(ax_opt, x_current, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34);
    x_trajectory(:, i+1) = x_current;
    
    % Use current solution as initial guess for next iteration (warm start)
    ax0 = ax_opt;
end

fprintf('Optimization complete!\n');

%% HELPER FUNCTION: Simulate final state
function x_final = simulate_final_state(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34)
    x = x0;
    for k = 1:N-1
        dx_ds = vehicle_model(x, delta_steering(k), ax(k), m, Jz, f, b, C12, C34);
        x = x + ds_vec(k) * dx_ds;
    end
    x_final = x;
end

%% COST FUNCTION
function J = cost_function(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34)
    x = x0;
    vx_ref = 25;  % Target speed [m/s]
    J = 0;
    
    for k = 1:N-1
        dx_ds = vehicle_model(x, delta_steering(k), ax(k), m, Jz, f, b, C12, C34);
        x = x + ds_vec(k) * dx_ds;
        
        vx = x(1);
        
        % 1. Speed tracking
        J = J + 2*(vx - vx_ref)^2 * ds_vec(k);
        
        % 2. Control effort
        J = J + 0.01 * ax(k)^2 * ds_vec(k);
        
        % 3. Smoothness
        if k > 1
            J = J + 5 * (ax(k) - ax(k-1))^2 * ds_vec(k);
        end
    end
end

%% CONSTRAINTS
function [c, ceq] = constraints(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34)
    x = x0;
    c = [];
    ceq = [];
    
    for k = 1:N-1
        dx_ds = vehicle_model(x, delta_steering(k), ax(k), m, Jz, f, b, C12, C34);
        x = x + ds_vec(k) * dx_ds;
        
        vx = x(1);
        vy = x(2);
        r  = x(3);
        
        % Inequality constraints: c <= 0
        c = [c;
             vx - 35;          % vx <= 35 m/s
            -vx + 5;           % vx >= 5 m/s
             abs(vy) - 8;      % |vy| <= 8 m/s
             abs(r) - 0.6];    % |r| <= 0.6 rad/s
    end
end

%% VEHICLE MODEL
function dx_ds = vehicle_model(x, delta, ax, m, Jz, f, b, C12, C34)
    % Space derivatives: dx/ds = (dx/dt) / vx
    
    vx = max(x(1), 0.1);  % Minimum speed to avoid singularity
    vy = x(2);
    r  = x(3);
    
    % Slip angles
    alpha_f = (vy + f*r)/vx - delta;
    alpha_r = (vy - b*r)/vx;
    
    % Tire forces (linear tire model)
    Fy_f = -C12 * alpha_f;
    Fy_r = -C34 * alpha_r;
    
    % Time derivatives (bicycle model)
    dvx_dt = r*vy + ax - (Fy_f/m)*sin(delta);
    dvy_dt = -r*vx + (Fy_r + Fy_f)/m;
    dr_dt  = (f*Fy_f - b*Fy_r)/Jz;
    
    % Convert to space derivatives
    dx_ds = [dvx_dt; dvy_dt; dr_dt] / vx;
end



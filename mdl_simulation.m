%% plot the data 
%% =========================
% PLOTTING RESULTS
%% =========================

% First, reconstruct the full trajectory from stored results
fprintf('\nReconstructing full trajectory...\n');

% Create full state trajectory
x_full = zeros(3, (N-1) * total_index);
s_vec_full = zeros(1, (N-1) * total_index);

x = x_trajectory(:, 1);  % Initial state
idx = 1;

for i = 1:total_index
    % Extract segment data
    delta_steering_seg = pad_data((i-1)*N + 1 : i*N);
    ax_seg = ax_all((i-1)*N + 1 : i*N);
    ds_vec = 1 * ones(N, 1);
    
    % Simulate forward
    for k = 1:N-1


        x_full(:, idx) = x;
        s_vec_full(idx) = (idx - 1);

        dx_ds = vehicle_model(x, delta_steering_seg(k), ax_seg(k), ...
                          m, Jz, f, b, C12, C34, mu, Fz_f, Fz_r);

        x = x + ds_vec(k) * dx_ds;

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

% Lateral acceleration from tire forces

ay = zeros(length(vx_full),1);

for k = 1:length(vx_full)

    delta_k = pad_data(k);

    alpha_f_k = (vy_full(k) + f*r_full(k))/vx_full(k) - delta_k;
    alpha_r_k = (vy_full(k) - b*r_full(k))/vx_full(k);

    Fy_f_k = -C12 * alpha_f_k;
    Fy_r_k = -C34 * alpha_r_k;

    ay(k) = (Fy_f_k*cos(delta_k) + Fy_r_k)/m;

end

%% =========================
% CREATE PLOTS
%% =========================

figure('Position', [50 50 1600 1000], 'Color', 'w');

% 1. Optimal Acceleration
subplot(3, 4, 1)
plot(s_vec_full, ax_all(1:length(s_vec_full)), 'k-', 'LineWidth', 2);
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
plot(s_vec_full, ...
     rad2deg(pad_data(1:length(s_vec_full))), ...
     'g-', 'LineWidth', 2);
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
plot(s_vec_full, rad2deg(alpha_f), 'b-', 'LineWidth', 2, 'DisplayName', 'Front'); 
hold on;
plot(s_vec_full, rad2deg(alpha_r), 'r-', 'LineWidth', 2, 'DisplayName', 'Rear');
hold off;
grid on;
xlabel('Distance [m]', 'FontSize', 10, 'FontWeight', 'bold');
ylabel('Slip Angle [deg]', 'FontSize', 10, 'FontWeight', 'bold');
title('Tire Slip Angles', 'FontSize', 11, 'FontWeight', 'bold');
%legend('show', 'Location', 'best', 'FontSize', 9);
xlim([0 max(s_vec_full)]);

% 8. Lateral Acceleration
subplot(3, 4, 8)
plot(s_vec_full, ay, 'Color', [0.8 0.4 0], 'LineWidth', 2);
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
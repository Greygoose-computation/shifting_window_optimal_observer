%% =========================
% PLOTTING RESULTS
%% =========================

fprintf('\nReconstructing full trajectory...\n');

% =========================
% RECONSTRUCT FULL STATE TRAJECTORY
% =========================

x_full = zeros(3, (N-1) * total_index);
s_vec_full = zeros(1, (N-1) * total_index);

x = x_trajectory(:,1);
idx = 1;

for i = 1:total_index

    delta_steering_seg = pad_data((i-1)*N + 1 : i*N);
    ax_seg = ax_all((i-1)*N + 1 : i*N);

    ds_vec = 1 * ones(N,1);

    for k = 1:N-1

        x_full(:,idx) = x;
        s_vec_full(idx) = idx - 1;

        dx_ds = vehicle_model( ...
                    x, ...
                    delta_steering_seg(k), ...
                    ax_seg(k), ...
                    m, Jz, f, b, ...
                    C12, C34, ...
                    mu, Fz_f, Fz_r);

        x = x + ds_vec(k) * dx_ds;

        idx = idx + 1;

    end
end

% Remove unused zeros
x_full = x_full(:,1:idx-1);
s_vec_full = s_vec_full(1:idx-1);

% =========================
% EXTRACT STATES
% =========================

vx_full = x_full(1,:)';
vy_full = x_full(2,:)';
r_full  = x_full(3,:)';

% =========================
% COMPUTE SLIP ANGLES
% =========================

alpha_f = zeros(length(vx_full),1);
alpha_r = zeros(length(vx_full),1);

for k = 1:length(vx_full)

    delta_k = pad_data(min(k,length(pad_data)));

    vx_safe = max(vx_full(k),0.1);

    alpha_f(k) = ...
        (vy_full(k) + f*r_full(k))/vx_safe ...
        - delta_k;

    alpha_r(k) = ...
        (vy_full(k) - b*r_full(k))/vx_safe;

end

% =========================
% COMPUTE LATERAL ACCELERATION
% =========================

ay = zeros(length(vx_full),1);

for k = 1:length(vx_full)

    delta_k = pad_data(min(k,length(pad_data)));

    alpha_f_k = alpha_f(k);
    alpha_r_k = alpha_r(k);

    % SAME TIRE MODEL AS OPTIMIZATION
    Fy_f_k = lambda_brush(alpha_f_k, C12, mu, Fz_f);
    Fy_r_k = lambda_brush(alpha_r_k, C34, mu, Fz_r);

    ay(k) = ...
        (Fy_f_k*cos(delta_k) + Fy_r_k)/m;

end

%% =========================
% MAIN PLOTS
%% =========================

figure('Position',[50 50 1600 1000], ...
       'Color','w');

% =========================
% 1. LONGITUDINAL ACCELERATION
% =========================

subplot(3,3,1)

plot(s_vec_full, ...
     ax_all(1:length(s_vec_full)), ...
     'k-', ...
     'LineWidth',2);

grid on;

xlabel('Distance [m]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('a_x [m/s²]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Longitudinal Acceleration', ...
        'FontSize',11, ...
        'FontWeight','bold');

xlim([0 max(s_vec_full)]);

% =========================
% 2. LONGITUDINAL VELOCITY
% =========================

subplot(3,3,2)

plot(s_vec_full, ...
     vx_full, ...
     'b-', ...
     'LineWidth',2);

grid on;

xlabel('Distance [m]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('v_x [m/s]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Longitudinal Velocity', ...
        'FontSize',11, ...
        'FontWeight','bold');

xlim([0 max(s_vec_full)]);

% =========================
% 3. LATERAL VELOCITY
% =========================

subplot(3,3,3)

plot(s_vec_full, ...
     vy_full, ...
     'r-', ...
     'LineWidth',2);

grid on;

xlabel('Distance [m]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('v_y [m/s]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Lateral Velocity', ...
        'FontSize',11, ...
        'FontWeight','bold');

xlim([0 max(s_vec_full)]);

% =========================
% 4. YAW RATE
% =========================

subplot(3,3,4)

plot(s_vec_full, ...
     r_full, ...
     'm-', ...
     'LineWidth',2);

grid on;

xlabel('Distance [m]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('r [rad/s]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Yaw Rate', ...
        'FontSize',11, ...
        'FontWeight','bold');

xlim([0 max(s_vec_full)]);

% =========================
% 5. STEERING ANGLE
% =========================

subplot(3,3,5)

plot(s_vec_full, ...
     pad_data(1:length(s_vec_full)), ...
     'g-', ...
     'LineWidth',2);

grid on;

xlabel('Distance [m]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('\delta [rad]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Steering Input', ...
        'FontSize',11, ...
        'FontWeight','bold');

xlim([0 max(s_vec_full)]);

% =========================
% 6. SLIP ANGLES
% =========================

subplot(3,3,6)

plot(s_vec_full, ...
     alpha_f, ...
     'b-', ...
     'LineWidth',2);

hold on;

plot(s_vec_full, ...
     alpha_r, ...
     'r-', ...
     'LineWidth',2);

hold off;

grid on;

xlabel('Distance [m]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('Slip Angle [rad]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Tire Slip Angles', ...
        'FontSize',11, ...
        'FontWeight','bold');

legend('Front','Rear');

xlim([0 max(s_vec_full)]);

% =========================
% 7. LATERAL ACCELERATION
% =========================

subplot(3,3,7)

plot(s_vec_full, ...
     ay, ...
     'LineWidth',2);

hold on;

yline(3,'r--','LineWidth',1.5);
yline(-3,'r--','LineWidth',1.5);

hold off;

grid on;

xlabel('Distance [m]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('a_y [m/s²]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Lateral Acceleration', ...
        'FontSize',11, ...
        'FontWeight','bold');

xlim([0 max(s_vec_full)]);

% =========================
% 8. PHASE PORTRAIT
% =========================

subplot(3,3,8)

plot(vy_full, ...
     r_full, ...
     'LineWidth',2);

grid on;

xlabel('v_y [m/s]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('r [rad/s]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Phase Portrait (v_y vs r)', ...
        'FontSize',11, ...
        'FontWeight','bold');

% =========================
% 9. ay vs vx
% =========================

subplot(3,3,9)

plot(vx_full, ...
     ay, ...
     'LineWidth',2);

grid on;

xlabel('v_x [m/s]', ...
        'FontSize',10, ...
        'FontWeight','bold');

ylabel('a_y [m/s²]', ...
        'FontSize',10, ...
        'FontWeight','bold');

title('Lateral Acceleration vs Velocity', ...
        'FontSize',11, ...
        'FontWeight','bold');

sgtitle(sprintf( ...
    'Vehicle Dynamics Optimization - %d Sections', ...
    total_index), ...
    'FontSize',14, ...
    'FontWeight','bold');

%% =========================
% SUMMARY STATISTICS
%% =========================

fprintf('\n===== OPTIMIZATION SUMMARY =====\n');

fprintf('Number of sections: %d\n', total_index);
fprintf('Horizon length per section: %d\n', N);

fprintf('\n--- Speed Statistics ---\n');

fprintf('Average speed: %.2f m/s (%.1f km/h)\n', ...
        mean(vx_full), ...
        mean(vx_full)*3.6);

fprintf('Max speed: %.2f m/s (%.1f km/h)\n', ...
        max(vx_full), ...
        max(vx_full)*3.6);

fprintf('Min speed: %.2f m/s (%.1f km/h)\n', ...
        min(vx_full), ...
        min(vx_full)*3.6);

fprintf('\n--- Acceleration Statistics ---\n');

fprintf('Max acceleration: %.2f m/s²\n', ...
        max(ax_all));

fprintf('Max braking: %.2f m/s²\n', ...
        min(ax_all));

fprintf('\n--- Lateral Dynamics ---\n');

fprintf('Max lateral velocity: %.2f m/s\n', ...
        max(abs(vy_full)));

fprintf('Max yaw rate: %.2f rad/s\n', ...
        max(abs(r_full)));

fprintf('Max lateral acceleration: %.2f m/s²\n', ...
        max(abs(ay)));

fprintf('\n--- Tire Slip ---\n');

fprintf('Max front slip angle: %.4f rad\n', ...
        max(abs(alpha_f)));

fprintf('Max rear slip angle: %.4f rad\n', ...
        max(abs(alpha_r)));

fprintf('================================\n');

fprintf('\nPlotting complete!\n');
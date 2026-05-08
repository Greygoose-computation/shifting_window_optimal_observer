function car_simulation()
    % Standalone playback of the optimized run, segment by segment.
    % Assumptions:
    % - Variables available in workspace or load from MAT:
    %   pad_data, N, ax_all, m, Jz, f, b, C12, C34, x_init (initial state),
    %   ds_vec (if constant, will be created), total_index
    % - Functions available in path:
    %   vehicle_model (same as used in optimization)

    clc;

    % -------------------------
    % Try to pull required vars. If not present, attempt to load a default MAT.
    % -------------------------
    reqVars = {'pad_data','N','ax_all','m','Jz','f','b','C12','C34'};
    missing = reqVars(~cellfun(@(v) evalin('base', sprintf('exist(''%s'',''var'')',v)), reqVars));
    if ~isempty(missing)
        % Try to load from a default file
        if exist('optimization_results.mat','file')
            fprintf('Loading variables from optimization_results.mat...\n');
            S = load('optimization_results.mat');
            for fn = fieldnames(S)'
                assignin('base', fn{1}, S.(fn{1}));
            end
        else
            error('Missing variables in workspace: %s\nPlease keep them in workspace or provide optimization_results.mat.', strjoin(missing, ', '));
        end
    end

    % Pull variables from base
    pad_data = evalin('base','pad_data');
    N        = evalin('base','N');
    ax_all   = evalin('base','ax_all');
    m        = evalin('base','m');
    Jz       = evalin('base','Jz');
    f        = evalin('base','f');
    b        = evalin('base','b');
    C12      = evalin('base','C12');
    C34      = evalin('base','C34');

    % Initial state (vx; vy; yaw_rate). If not provided, default to [20;0;0].
    if evalin('base',"exist('x_trajectory','var')") == 1
        x_init = evalin('base','x_trajectory(:,1)');
    elseif evalin('base',"exist('x_current','var')") == 1
        x_init = evalin('base','x_current');
    else
        x_init = [20; 0; 0];
    end

    % Distance increments (assume 1 m steps as in the optimizer)
    if evalin('base',"exist('ds_vec','var')") == 1
        ds_vec = evalin('base','ds_vec');
        if isscalar(ds_vec), ds_vec = ds_vec * ones(N,1); end
    else
        ds_vec = ones(N,1);
    end

    total_index = numel(pad_data) / N;
    assert(mod(total_index,1)==0, 'pad_data length must be a multiple of N');
    assert(numel(ax_all) == N*total_index, 'ax_all length mismatch with segments');

    % Optional: Track centerline for visualization (if you have it)
    % Provide arrays X_path, Y_path with length N*total_index+1, or compute.
    havePath = evalin('base',"exist('X_path','var')")==1 && evalin('base',"exist('Y_path','var')")==1;
    if havePath
        X_path = evalin('base','X_path');
        Y_path = evalin('base','Y_path');
    else
        % Fallback synthetic path: integrate heading approx from yaw_rate and ds
        % We’ll compute on the fly as we simulate.
        X_path = [];
        Y_path = [];
    end

    % Storage for complete trajectory
    X_hist = [];  % x-position along playback (for drawing)
    Y_hist = [];
    psi_hist = []; % heading (integrated yaw_rate / vx)
    vx_hist = [];
    vy_hist = [];
    r_hist  = [];

    % Initialize state
    x_current = x_init;
    % Position and heading for drawing
    pos = [0; 0];    % start at origin if no path is given
    psi = 0;

    % Graphics setup
    figure('Name','Segment-by-Segment Playback','Color','w');
    ax = gca; hold(ax,'on'); grid(ax,'on');
    axis(ax,'equal');
    xlabel(ax,'X [m]'); ylabel(ax,'Y [m]');
    title(ax,'Optimized Motion Playback (segment-by-segment)');

    % Plot path if available
    if havePath
        plot(ax, X_path, Y_path, 'k--', 'LineWidth', 1.0, 'DisplayName', 'Reference path');
    end

    carBody = plot(ax, NaN, NaN, 'b-', 'LineWidth', 2.5, 'DisplayName', 'Vehicle');
    trail   = plot(ax, NaN, NaN, 'r-', 'LineWidth', 1.0, 'DisplayName', 'Trail');

    % UI text overlay
    txt = text(ax, 0.02, 0.98, '', 'Units','normalized', 'FontSize', 12, ...
        'VerticalAlignment','top', 'BackgroundColor','w');

    legend(ax,'Location','best');

    % Vehicle dimensions for drawing
    L = f + b;  % wheelbase from your params
    W = 1.8;    % nominal body width for visualization

    % Main playback loop: segment by segment
    for i = 1:total_index
        fprintf('Replaying segment %d/%d...\n', i, total_index);

        % Extract this segment’s inputs
        idx = (i-1)*N + (1:N);
        delta_steering = pad_data(idx);
        ax_seg         = ax_all(idx);

        % Segment-wise simulation with visualization
        for k = 1:N
            % Integrate dynamics over ds
            ds = ds_vec(min(k, numel(ds_vec)));
            dx_ds = vehicle_model(x_current, delta_steering(k), ax_seg(k), m, Jz, f, b, C12, C34);
            x_next = x_current + ds * dx_ds;

            % Kinematics for drawing:
            vx = x_current(1);
            vy = x_current(2);
            r  = x_current(3); % yaw rate

            % Approximate heading-rate: dpsi/ds = r / vx  (assuming ds ~ v*dt)
            dpsi = (vx > 0.05) * (r / max(vx, 0.05)) * ds;
            psi = psi + dpsi;

            % If path is provided, we can follow its coordinates instead.
            if havePath
                % Use provided path points
                pos_idx = (i-1)*N + k;
                if pos_idx <= numel(X_path)
                    pos = [X_path(pos_idx); Y_path(pos_idx)];
                else
                    % fallback incremental
                    v_heading = [cos(psi); sin(psi)];
                    pos = pos + v_heading * ds;
                end
            else
                % Integrate position based on heading and longitudinal speed
                v_heading = [cos(psi); sin(psi)];
                pos = pos + v_heading * ds;
            end

            % Store history for plots
            X_hist(end+1,1) = pos(1);
            Y_hist(end+1,1) = pos(2);
            psi_hist(end+1,1) = psi;
            vx_hist(end+1,1) = vx;
            vy_hist(end+1,1) = vy;
            r_hist(end+1,1)  = r;

            % Update vehicle patch/lines
            [xb, yb] = vehicle_outline(pos, psi, L, W);
            set(carBody, 'XData', xb, 'YData', yb);
            set(trail, 'XData', X_hist, 'YData', Y_hist);

            % Update annotation with current section and step
            set(txt, 'String', sprintf('Section: %d/%d\nStep: %d/%d\nv_x=%.2f m/s  v_y=%.2f m/s  r=%.3f rad/s', ...
                i, total_index, k, N, vx, vy, r));

            % Adjust axes view window to follow the car
            pad = 20; % view padding in meters
            axis(ax, [pos(1)-pad, pos(1)+pad, pos(2)-pad, pos(2)+pad]);

            drawnow;
            % Optional slow down for visualization
            pause(0.01);

            % Advance
            x_current = x_next;
        end

        % After finishing the segment, hold a short pause to emphasize completion
        pause(0.2);
    end

    fprintf('Playback complete.\n');

    % Optional summary plots
    figure('Name','State Histories','Color','w');
    t = (0:numel(vx_hist)-1)';
    subplot(3,1,1); plot(t, vx_hist,'b'); grid on; ylabel('v_x [m/s]');
    subplot(3,1,2); plot(t, vy_hist,'r'); grid on; ylabel('v_y [m/s]');
    subplot(3,1,3); plot(t, r_hist,'k'); grid on; ylabel('yaw rate [rad/s]'); xlabel('Step index');

end

% -------------------------
% Helper: Vehicle outline for plotting
% -------------------------
function [xb, yb] = vehicle_outline(pos, psi, L, W)
    % Simple rectangle representing the vehicle body, centered near CG.
    % CG assumed between axles. Shift to look natural: front overhang ~L/2, rear ~L/2
    halfL = L/2;
    halfW = W/2;
    rect = [ -halfL,  -halfW;
             -halfL,   halfW;
              halfL,   halfW;
              halfL,  -halfW;
             -halfL,  -halfW ]';

    R = [cos(psi), -sin(psi);
         sin(psi),  cos(psi)];

    pts = R * rect + pos;
    xb = pts(1,:);
    yb = pts(2,:);
end
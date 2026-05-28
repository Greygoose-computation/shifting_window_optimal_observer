% %% COST FUNCTION
function J = cost_functions(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34,mu, Fz_f, Fz_r)
    x = x0;
    vx_ref = 35;  % ref speed
    J = 0;

    for k = 1:N-1
        dx_ds = vehicle_model(x, delta_steering(k), ax(k), m, Jz, f, b, C12, C34,mu, Fz_f, Fz_r);
        x = x + ds_vec(k) * dx_ds;

        vx = x(1);

        % 1. Speed tracking
        J = J + 0.1*(vx - vx_ref)^2 * ds_vec(k);

        % 2. Control effort
        J = J + 0.1 * ax(k)^2 * ds_vec(k);   % increased the cost on the control effort 5 times 

        % 3. Smoothness
        if k > 1
            J = J + 0 * (ax(k) - ax(k-1))^2 * ds_vec(k);
        end
    end
end

% function J = cost_functions(ax, x0, delta_steering, ds_vec, N, ...  %% old cost function is above, this one is new to maximize the vx, need to be validated.
%                             m, Jz, f, b, C12, C34, mu, Fz_f, Fz_r)
% 
%     x = x0;
%     J = 0;
% 
%     % weights
%     w_speed  = 5;
%     w_ax     = 1;
%     w_smooth = 10;
% 
%     for k = 1:N-1
% 
%         dx_ds = vehicle_model(x, delta_steering(k), ax(k), ...
%                               m, Jz, f, b, C12, C34, mu, Fz_f, Fz_r);
% 
%         x = x + ds_vec(k) * dx_ds;
% 
%         vx = x(1);
% 
%         % 1. maximize speed
%         J = J - w_speed * vx * ds_vec(k);   %maximize the vx so that J is reduced
% 
%         % 2. control regularization
%         J = J + w_ax * ax(k)^2 * ds_vec(k); %minimizing the ax so that the J is reduced
% 
%         % % 3. smoothness
%         % if k > 1
%         %     J = J + w_smooth * (ax(k)-ax(k-1))^2 * ds_vec(k); %minimize the rate of chnage so that J is reduced
%         % end
%     end
% 
%     % optional terminal reward
%     J = J - 20*x(1);
% 
% end
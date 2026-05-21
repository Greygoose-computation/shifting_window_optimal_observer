%% COST FUNCTION
function J = cost_functions(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34)
    x = x0;
    vx_ref = 30;  % ref speed
    J = 0;
    
    for k = 1:N-1
        dx_ds = vehicle_model(x, delta_steering(k), ax(k), m, Jz, f, b, C12, C34);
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
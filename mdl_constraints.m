function [c, ceq] = mdl_constraints(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34)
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
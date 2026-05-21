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
        
        alpha_f = (vy + f*r)/vx - delta_steering(k);
        alpha_r = (vy - b*r)/vx;

        Fy_f = -C12 * alpha_f;
        Fy_r = -C34 * alpha_r;

        ay = (Fy_f*cos(delta_steering(k)) + Fy_r)/m;
        
        vx = x(1);
        vy = x(2);
        r  = x(3);
        
        % Inequality constraints: c <= 0
        c = [c;
             vx - 50;          % vx <= 55 m/s
            -vx + 10;           % vx >= 5 m/s
            % vy - 2;           % abs vy <=2
            % -vy - 2;          % vy 
             r - 0.5;          % abs r <= 0.5
             -r - 0.5          % changed to check the effect 
             ay - 3;
             -ay - 3];        % abs ay <= 4
            
     end
end
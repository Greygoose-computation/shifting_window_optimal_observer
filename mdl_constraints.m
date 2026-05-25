function [c, ceq] = mdl_constraints(ax, x0, delta_steering, ds_vec, N, m, Jz, f, b, C12, C34, mu, Fz_f, Fz_r)
    x = x0;
    c = [];
    ceq = [];
    
    for k = 1:N-1
        dx_ds = vehicle_model(x, delta_steering(k), ax(k), m, Jz, f, b, C12, C34, mu, Fz_f, Fz_r);
        x = x + ds_vec(k) * dx_ds;
        vx = x(1);
        vy = x(2);
        r  = x(3);
        
        alpha_f = (vy + f*r)/vx - delta_steering(k);
        alpha_r = (vy - b*r)/vx;

        % Fy_f = -C12 * alpha_f;
        % Fy_r = -C34 * alpha_r;

        Fy_f = lambda_brush(alpha_f,C12,mu,Fz_f);
        Fy_r = lambda_brush(alpha_r,C34,mu,Fz_r);


        ay = (Fy_f*cos(delta_steering(k)) + Fy_r)/m;
        
    
        
        % Inequality constraints: c <= 0
        c = [c;
             vx - 40;           % vx <= 50 m/s
            -vx + 10;           % vx >= 10 m/s
                    
             r - 0.5;          
            -r - 0.5           % -0.5 <= r <= 0.5
             ay - 3;
             -ay - 3];          % -3 <=  ay  =< 3
            
     end
end
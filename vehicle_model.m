%% VEHICLE MODEL
function dx_ds = vehicle_model(x, delta, ax, m, Jz, f, b, C12, C34, mu , Fz_f, Fz_r)
    % Space derivatives: dx/ds = (dx/dt) / vx
    
    vx = max(x(1), 0.1);  % Minimum speed to avoid singularity
    vy = x(2);
    r  = x(3);
    
    % Slip angles
    alpha_f = (vy + f*r)/vx - delta;
    alpha_r = (vy - b*r)/vx;
    
    % Tire forces (linear tire model)
    % Fy_f = -C12 * alpha_f;
    % Fy_r = -C34 * alpha_r;

    %%Non Linear Tires ( Brush Model)

    Fy_f = lambda_brush(alpha_f,C12,mu,Fz_f);
    Fy_r = lambda_brush(alpha_r,C34,mu,Fz_r);
    
    % Time derivatives (bicycle model)
    dvx_dt = r*vy + ax - (Fy_f/m)*sin(delta);
    dvy_dt = -r*vx + (Fy_r + Fy_f*cos(delta))/m;
    dr_dt = (f*Fy_f*cos(delta) - b*Fy_r)/Jz;
    
    % Convert to space derivatives
    dx_ds = [dvx_dt; dvy_dt; dr_dt] / vx;
end
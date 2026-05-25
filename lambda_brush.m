function Fy = lambda_brush(alpha, Calpha, mu, Fz)

    tan_alpha = tan(alpha);

    % Numerical protection
    if abs(tan_alpha) < 1e-8
        Fy = 0;
        return;
    end

    lambda = (mu * Fz) / (2 * Calpha * abs(tan_alpha));

    if lambda < 1
        f_lambda = lambda * (2 - lambda);
    else
        f_lambda = 1;
    end

    Fy = -Calpha * tan_alpha * f_lambda;

end
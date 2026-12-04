function axes_B = reactionWheelAxes(config, useMountingError)
%REACTIONWHEELAXES Map signed wheel-axis components into body coordinates.
% Columns follow config.Wheels order. Mounting error is an active rotation
% vector expressed in B; it rotates the nominal axis by exp([delta_B x]).
%#codegen

axes_B = zeros(3, 3);

for i = 1:3
    axis_B = config.Wheels(i).nominal_axis_B;
   
    if useMountingError
        delta = config.Wheels(i).misalignment_rotvec_B_rad;
        angle = norm(delta);
    
        if angle > 1e-12
            direction = delta / angle;
            axis_B = cos(angle) * axis_B + sin(angle) * cross(direction, axis_B) ...
                + (1 - cos(angle)) * direction * (direction.' * axis_B);
        else
            axis_B = axis_B + cross(delta, axis_B);
        end
    end
    axes_B(:, i) = axis_B / norm(axis_B);
end
end

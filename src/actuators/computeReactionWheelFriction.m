function [torque_Nm, slope_Nm_s_per_rad] = computeReactionWheelFriction(speed_rad_s, config)
%COMPUTEREACTIONWHEELFRICTION Smooth rotor-stator bearing friction.
% speed_rad_s is the signed rotor speed relative to its stator.
% config is one validated ReactionWheelConfigBus payload.
% The signed resisting torque is SUBTRACTED from motor torque. The second
% output is its signed derivative with respect to relative rotor speed.
% This memoryless regularization does not represent static holding at zero.
% Friction is independent of motor drive permission.
%#codegen
torque_Nm = 0;
slope_Nm_s_per_rad = 0;
if ~config.friction_enabled
    return;
end

regularizationSpeed = config.regularization_speed_rad_s;
speedRatio = abs(speed_rad_s) / config.stribeck_speed_rad_s;
stribeckPower = speedRatio ^ config.stribeck_exponent;
stribeckDecay = exp(-stribeckPower);
lowSpeedExcess = config.static_torque_Nm - config.coulomb_torque_Nm;
frictionLevel = config.coulomb_torque_Nm + lowSpeedExcess * stribeckDecay;
direction = tanh(speed_rad_s / regularizationSpeed);

torque_Nm = frictionLevel * direction ...
    + config.viscous_coefficient_Nm_s_per_rad * speed_rad_s;

if nargout > 1
    slope_Nm_s_per_rad = frictionLevel * (1 - direction * direction) ...
        / regularizationSpeed + config.viscous_coefficient_Nm_s_per_rad;
    % The Stribeck contribution has zero limiting derivative at speed=0
    % after multiplication by tanh. Avoid both 0/0 and Inf*0 at high speed.
    if speed_rad_s ~= 0 && stribeckDecay > 0
        slope_Nm_s_per_rad = slope_Nm_s_per_rad ...
            - lowSpeedExcess * config.stribeck_exponent * stribeckDecay ...
            * stribeckPower * (direction / speed_rad_s);
    end
end
end

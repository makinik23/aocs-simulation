function config = buildReactionWheelsBusConfig(reactionWheels)
%BUILDREACTIONWHEELSBUSCONFIG Project validated wheels onto numeric bus fields.
% Retains the JSON wheel order. Metadata strings remain in Actuators; the
% friction model is represented by a uint8 identifier for Simulink.

config = struct('enabled', logical(reactionWheels.Enabled), 'Wheels', struct([]));
wheels = reactionWheels.Wheels;
for index = 1:numel(wheels)
    wheelConfig = wheelPayload(wheels(index));
    if index == 1
        config.Wheels = repmat(wheelConfig, numel(wheels), 1);
    else
        config.Wheels(index) = wheelConfig;
    end
end
end

function config = wheelPayload(wheel)
config = struct();
config.enabled = logical(wheel.Enabled);
config.nominal_axis_B = wheel.Mounting.NominalAxis_B;
config.misalignment_rotvec_B_rad = wheel.Mounting.MisalignmentRotvec_B_rad;
config.spin_inertia_kg_m2 = wheel.Rotor.SpinInertia_kg_m2;
config.initial_speed_rad_s = wheel.Rotor.InitialSpeed_rad_s;
config.time_constant_s = wheel.Drive.TimeConstant_s;
config.command_delay_s = wheel.Drive.CommandDelay_s;
config.command_sample_time_s = wheel.Drive.CommandSampleTime_s;
config.torque_scale_factor = wheel.Drive.TorqueScaleFactor;
config.torque_offset_Nm = wheel.Drive.TorqueOffset_Nm;
config.min_torque_Nm = wheel.Limits.MinTorque_Nm;
config.max_torque_Nm = wheel.Limits.MaxTorque_Nm;
config.min_speed_rad_s = wheel.Limits.MinSpeed_rad_s;
config.max_speed_rad_s = wheel.Limits.MaxSpeed_rad_s;
config.friction_enabled = logical(wheel.Friction.Enabled);
switch wheel.Friction.Model
    case "coulomb_stribeck"
        config.friction_model_id = uint8(1);
    otherwise
        error("AOCS:Config:InvalidField", ...
            "Unsupported reaction-wheel friction model '%s'.", wheel.Friction.Model);
end
config.coulomb_torque_Nm = wheel.Friction.CoulombTorque_Nm;
config.static_torque_Nm = wheel.Friction.StaticTorque_Nm;
config.viscous_coefficient_Nm_s_per_rad = wheel.Friction.ViscousCoefficient_Nm_s_per_rad;
config.stribeck_speed_rad_s = wheel.Friction.StribeckSpeed_rad_s;
config.stribeck_exponent = wheel.Friction.StribeckExponent;
config.regularization_speed_rad_s = wheel.Friction.RegularizationSpeed_rad_s;
end

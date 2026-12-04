function config = readAttitudeControlConfig(gnc)
% Quaternion PD gains. Physical torque limits belong to the actuators.
raw = optionalStructField(gnc, "attitude_control");
config.Enabled = optionalLogicalScalarField(raw, "enabled", ...
    "gnc.attitude_control.enabled", false);
config.Kp_s2 = optionalScalarField(raw, "kp_s2", ...
    "gnc.attitude_control.kp_s2", 0.0004, true);
config.Kd_s = optionalScalarField(raw, "kd_s", ...
    "gnc.attitude_control.kd_s", 0.04, true);
end

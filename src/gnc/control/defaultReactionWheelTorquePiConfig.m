function cfg = defaultReactionWheelTorquePiConfig
%DEFAULTREACTIONWHEELTORQUEPICONFIG Initial wheel torque-compensation tuning.
% These are design settings, not identified CubeWheel friction parameters.
% With J*nu_dot = motor_torque - friction, unsaturated poles follow
% s^2 + 2*zeta*wn*s + wn^2; Kp=2*zeta*wn*J and Ki=wn^2*J.
% Telemetry currently has the same 0.1 s period as GNC. Brief missed samples
% hold the correction; an excessive age/gap resets the controller.
%#codegen
cfg.Enabled = true;
cfg.NaturalFrequency_rad_s = 1.0;
cfg.DampingRatio = 1.0;
cfg.MaxCorrectionFraction = 0.25;
cfg.TelemetryTimeout_s = 0.3;
cfg.MaxSampleGap_s = 0.3;
cfg.SpeedGuardFraction = 0.98;
end

function [motorCommand, nextState, diagnostics] = reactionWheelTorquePiStep( ...
    omega_BI_B_rad_s, command, report, readStatus, wheel, sampleTime_s, ...
    currentTime_s, enabled, state, cfg)
%REACTIONWHEELTORQUEPISTEP Discrete, per-wheel torque compensation in GNC.
% Positive commanded torque acts on the rotor. The allocator command is the
% desired NET rotor torque; this function adds a motor-torque correction.
% Only nominal axis, inertia, limits and permission are read from wheel.
% No actual mounting error, friction coefficient or plant truth is used.
%
% nu_measured = Omega_relative + a_nominal_B' * omega_estimated_BI_B [rad/s].
% For a fixed axis, J*nu_dot = motor_torque - friction (nominal geometry).
% Reference r integrates the requested net torque. PI acts on e=r-nu.
% Motor/correction/speed limiting contributes a residual d=u-(request+c_raw).
% r_next=r+Ts*(request+d)/J; conditional integration prevents further windup.
% Without limiting, d=0 and the reference is independent of the correction.
%
% Explicit state, a 6-by-1 double vector, is held by a Simulink Unit Delay:
% [next reference rad/s; integral Nm; held raw correction Nm;
%  last accepted acquisition time s; last accepted uint32 sequence as double;
%  initialized flag]. uint32 sequence values are exactly representable.
% diagnostics: [nu_measured; reference; error; delivered correction Nm;
%               integral Nm; active; limited; fresh_measurement].
%
% GNC and telemetry use the same simulation clock. Delayed attitude/encoder
% alignment is not reconstructed here. A speed guard assumes constant body
% rate over one sample; the physical plant retains the final speed limiter.
%#codegen
motorCommand = command;
nextState = zeros(6, 1);
diagnostics = zeros(8, 1);

if ~isfinite(command.motor_torque_cmd_Nm)
    motorCommand.motor_torque_cmd_Nm = 0.0;
    motorCommand.drive_enabled = false;
    return
end
if ~enabled || ~cfg.Enabled || ~command.drive_enabled || ~wheel.enabled
    return
end

timeTolerance_s = 16 * eps(max(1.0, abs(currentTime_s)));
age_s = currentTime_s - report.sample_time_s;
receiptAge_s = currentTime_s - report.receive_time_s;
usable = readStatus.has_data && report.valid ...
    && all(isfinite(omega_BI_B_rad_s)) && isfinite(report.speed_rad_s) ...
    && isfinite(currentTime_s) && isfinite(report.sample_time_s) ...
    && isfinite(report.receive_time_s) ...
    && age_s >= -timeTolerance_s ...
    && age_s <= cfg.TelemetryTimeout_s + timeTolerance_s ...
    && receiptAge_s >= -timeTolerance_s ...
    && report.receive_time_s + timeTolerance_s >= report.sample_time_s;
if ~usable
    % The actuator plant still enforces its physical torque/speed limits.
    % Reset rather than integrate an invalid or stale encoder measurement.
    return
end

assert(sampleTime_s > 0 && isfinite(sampleTime_s));
J = wheel.spin_inertia_kg_m2;
assert(J > 0 && isfinite(J));
axis_B = wheel.nominal_axis_B / norm(wheel.nominal_axis_B);
bodyProjection_rad_s = axis_B.' * omega_BI_B_rad_s;
nuMeasured_rad_s = report.speed_rad_s + bodyProjection_rad_s;
sequence = double(report.sequence_id);
initialized = state(6) ~= 0 && all(isfinite(state));
fresh = readStatus.new_data && (~initialized || sequence ~= state(5));
measurementStep_s = sampleTime_s;

if fresh && initialized
    measurementStep_s = report.sample_time_s - state(4);
    if measurementStep_s <= timeTolerance_s
        % A new receipt must not make an old encoder sample a new sample.
        return
    end
    if measurementStep_s > cfg.MaxSampleGap_s + timeTolerance_s
        initialized = false;
        measurementStep_s = sampleTime_s;
    end
end
if ~initialized && ~fresh
    return
end

if initialized
    reference_rad_s = state(1);
    integral_Nm = state(2);
else
    % Bumpless initialization: the first innovation and correction are zero.
    reference_rad_s = nuMeasured_rad_s;
    integral_Nm = 0.0;
end

Kp = 2 * cfg.DampingRatio * cfg.NaturalFrequency_rad_s * J;
Ki = cfg.NaturalFrequency_rad_s^2 * J;
correctionLimit_Nm = cfg.MaxCorrectionFraction ...
    * min(abs(wheel.min_torque_Nm), abs(wheel.max_torque_Nm));
error_rad_s = 0.0;
if fresh
    error_rad_s = reference_rad_s - nuMeasured_rad_s;
    rawCorrection_Nm = Kp * error_rad_s + integral_Nm;
else
    % Keep the learned correction between receipts; do not reintegrate an
    % old measurement. The reference still follows each new GNC command.
    rawCorrection_Nm = state(3);
end
correction_Nm = clip(rawCorrection_Nm, -correctionLimit_Nm, correctionLimit_Nm);
requestedNetTorque_Nm = command.motor_torque_cmd_Nm;
rawMotorTorque_Nm = requestedNetTorque_Nm + rawCorrection_Nm;
motorTorque_Nm = clip(requestedNetTorque_Nm + correction_Nm, ...
    wheel.min_torque_Nm, wheel.max_torque_Nm);

% Predictive nominal speed guard. A conservative age envelope assumes that
% unmodelled resisting torque is within the configured correction budget.
% Hold, nominal motor response and command delay enter the lookahead. Body
% acceleration is not bounded here; the plant remains the final authority.
guardMin_rad_s = cfg.SpeedGuardFraction * wheel.min_speed_rad_s;
guardMax_rad_s = cfg.SpeedGuardFraction * wheel.max_speed_rad_s;
accelerationBound_rad_s2 = (max(abs(wheel.min_torque_Nm), abs(wheel.max_torque_Nm)) ...
    + correctionLimit_Nm) / J;
ageEnvelope_rad_s = max(0.0, age_s) * accelerationBound_rad_s2;
guardHorizon_s = sampleTime_s + wheel.time_constant_s + wheel.command_delay_s;
guardMinTorque_Nm = min(0.0, J ...
    * (guardMin_rad_s - (report.speed_rad_s - ageEnvelope_rad_s)) / guardHorizon_s);
guardMaxTorque_Nm = max(0.0, J ...
    * (guardMax_rad_s - (report.speed_rad_s + ageEnvelope_rad_s)) / guardHorizon_s);
motorTorque_Nm = clip(motorTorque_Nm, ...
    max(wheel.min_torque_Nm, guardMinTorque_Nm), ...
    min(wheel.max_torque_Nm, guardMaxTorque_Nm));

% Use the residual from the UNCLIPPED PI output. It includes all three
% constraints, so correction clipping cannot wind up the reference either.
residual_Nm = motorTorque_Nm - rawMotorTorque_Nm;
referenceTrial_rad_s = reference_rad_s ...
    + sampleTime_s * (requestedNetTorque_Nm + residual_Nm) / J;
referenceNext_rad_s = clip(referenceTrial_rad_s, ...
    bodyProjection_rad_s + guardMin_rad_s, bodyProjection_rad_s + guardMax_rad_s);
referenceResidual_Nm = J * (referenceNext_rad_s - referenceTrial_rad_s) / sampleTime_s;

integralNext_Nm = integral_Nm;
if fresh && error_rad_s * (residual_Nm + referenceResidual_Nm) >= 0
    integralNext_Nm = clip(integral_Nm + measurementStep_s * Ki * error_rad_s, ...
        -correctionLimit_Nm, correctionLimit_Nm);
end
motorCommand.motor_torque_cmd_Nm = motorTorque_Nm;
nextState(1) = referenceNext_rad_s;
nextState(2) = integralNext_Nm;
nextState(3) = rawCorrection_Nm;
if fresh
    nextState(4) = report.sample_time_s;
    nextState(5) = sequence;
else
    nextState(4:5) = state(4:5);
end
nextState(6) = 1.0;
diagnostics = [nuMeasured_rad_s; reference_rad_s; error_rad_s; ...
    motorTorque_Nm - requestedNetTorque_Nm; integral_Nm; 1.0; ...
    double(residual_Nm ~= 0 || referenceResidual_Nm ~= 0); double(fresh)];
end

function y = clip(x, lower, upper)
y = min(max(x, lower), upper);
end

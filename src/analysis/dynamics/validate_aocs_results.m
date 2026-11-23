function report = validate_aocs_results(resultsFile)
% Description:
%   Runs a local dynamics sanity check on saved simulation results. The function
%   reports total rotational energy and angular momentum norm drift. The
%   coupled momentum check requires zero external torque; the energy check
%   also requires zero net rotor torque. Rigid-only results also gate on
%   direct control torque.
%
% Arguments:
%   resultsFile - Optional MAT-file containing simulation output variable out.
%
% Outputs:
%   report - Struct with source name, energy drift, momentum drift,
%            disturbance-torque magnitude, and conservation diagnostics.

projectRoot = setupAocsPaths();

if nargin < 1 || strlength(string(resultsFile)) == 0
    defaultAOCS = loadAocsSimulationConfig(fullfile(projectRoot, "config", "AocsSimulationConfig.json"), projectRoot);
    resultsFile = defaultAOCS.Results.File;
end

loaded = load(resultsFile);
out = loaded.out;

if isfield(loaded, "AOCS")
    AOCS = loaded.AOCS;
else
    error("AOCS:Validation:MissingConfiguration", ...
        "The result file must contain its original AOCS configuration.");
end

state = extractAocsState(out);
invariants = computeLoggedAocsInvariants(out, AOCS, state);
maxDisturbanceTorque = maxLoggedDisturbanceTorque(out, AOCS);
maxControlTorque = 0;
if ismember('tau_control_B_Nm',out.logsout.getElementNames)
    control = out.logsout.get('tau_control_B_Nm').Values;
    maxControlTorque = max(vecnorm(loggedSignalMatrix(control.Data,3,'tau_control_B_Nm'),2,2));
elseif ~isfield(AOCS, "ReactionWheelsConfig") && ...
        isfield(AOCS,'Control') && AOCS.Control.Enabled
    error("AOCS:Validation:MissingTorqueLog", ...
        "Enabled attitude control requires a tau_control_B_Nm log.");
end
isCoupled = isfield(AOCS, "ReactionWheelsConfig");
isTorqueFree = maxDisturbanceTorque < 1e-14 && ...
    (isCoupled || maxControlTorque < 1e-14);
maxNetRotorTorque = 0;
if isCoupled
    element = out.logsout.get('rw_net_rotor_torque_Nm');
    if isempty(element)
        error("AOCS:Validation:MissingRotorTorqueLog", ...
            "Coupled energy validation requires rw_net_rotor_torque_Nm.");
    end
    rotor = element.Values;
    rotorData = loggedSignalMatrix(rotor.Data, 3, "rw_net_rotor_torque_Nm");
    rotorTime = double(rotor.Time(:));
    bodyTime = invariants.Time;
    if size(rotorData,1) ~= numel(rotorTime) || numel(rotorTime) < 2 || ...
            any(~isfinite(rotorTime)) || any(diff(rotorTime) <= 0) || ...
            any(~isfinite(rotorData), "all") || ...
            bodyTime(1) < rotorTime(1) || bodyTime(end) > rotorTime(end)
        error("AOCS:Validation:InvalidRotorTorqueLog", ...
            "rw_net_rotor_torque_Nm must be finite and cover the body-rate interval.");
    end
    % Use every logged motor sample; interpolation could hide a short pulse.
    withinInterval = rotorTime >= bodyTime(1) & rotorTime <= bodyTime(end);
    maxNetRotorTorque = max(vecnorm(rotorData(withinInterval,:), 2, 2));
end
isEnergyConservationCase = isTorqueFree && maxNetRotorTorque < 1e-14;

energyError = max(abs(invariants.E_rot - invariants.E_rot(1)));
momentumError = max(abs(invariants.H_norm - invariants.H_norm(1)));

fprintf("\n");
fprintf("Diagnostic source : %s (%s)\n", char(state.Source), char(invariants.Model));
fprintf("Energy drift      : %.3e\n", energyError);
fprintf("Momentum drift    : %.3e\n", momentumError);
fprintf("Max disturbance   : %.3e N*m\n", maxDisturbanceTorque);
fprintf("Max control torque: %.3e N*m\n", maxControlTorque);
fprintf("Max net rotor torque: %.3e N*m\n", maxNetRotorTorque);
fprintf("\n");

if isEnergyConservationCase
    if energyError < AOCS.Numerics.MaxAllowedEnergyDrift
        disp("Energy conserved.")
    else
        error("AOCS:Validation:EnergyDrift", "Torque-free energy drift exceeds the configured limit.");
    end

else
    disp("Energy conservation is diagnostic: external, direct control, or net rotor torque is nonzero.")
end

if isTorqueFree
    if momentumError < AOCS.Numerics.MaxAllowedHnormDrift
        disp("Angular momentum conserved.")
    else
        error("AOCS:Validation:MomentumDrift", "Torque-free momentum drift exceeds the configured limit.");
    end
else
    disp("Momentum conservation is diagnostic: external or direct control torque is nonzero.")
end

report = struct();
report.Source = state.Source;
report.EnergyDrift = energyError;
report.MomentumDrift = momentumError;
report.MaxDisturbanceTorque = maxDisturbanceTorque;
report.MaxControlTorque = maxControlTorque;
report.MaxNetRotorTorque = maxNetRotorTorque;
report.TorqueFree = isTorqueFree;
report.EnergyConservationCase = isEnergyConservationCase;
report.InvariantModel = invariants.Model;
report.EnergyConserved = isEnergyConservationCase && energyError < AOCS.Numerics.MaxAllowedEnergyDrift;
report.MomentumConserved = isTorqueFree && momentumError < AOCS.Numerics.MaxAllowedHnormDrift;
end

function maxTorque = maxLoggedDisturbanceTorque(out, AOCS)
% Description:
%   Returns the maximum modeled body disturbance torque from logs when
%   available. Missing evidence is an error, never a torque-free assumption.
%
% Arguments:
%   out - Simulink.SimulationOutput from a plant simulation.
%   AOCS - Validated configuration struct.
%
% Outputs:
%   maxTorque - Maximum body disturbance torque norm [N*m].

if ~ismember('logsout', out.who)
    error("AOCS:Validation:MissingTorqueLog", "Cannot classify torque-free motion without logsout.");
end
logsout = out.logsout;
if ~ismember('M_dist_B_Nm', logsout.getElementNames)
    error("AOCS:Validation:MissingTorqueLog", "Cannot classify torque-free motion without M_dist_B_Nm.");
end
element = logsout.getElement("M_dist_B_Nm");

torqueData = loggedSignalMatrix(element.Values.Data, 3, "M_dist_B_Nm");
totalDisturbanceTorque = torqueData + AOCS.Environment.M_ext_B(:).';
maxTorque = max(vecnorm(totalDisturbanceTorque, 2, 2));
end

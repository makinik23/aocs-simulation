function invariants = computeLoggedAocsInvariants(out, AOCS, state)
%COMPUTELOGGEDAOCSINVARIANTS Total body-plus-wheel momentum and energy.
% Wheel speeds are relative to the body, in configured wheel order. The
% inertia I_B is the locked-rotor spacecraft inertia [kg*m^2].

omega = loggedSignalMatrix(state.omega_b.Data, 3, "omega_b");
t = double(state.omega_b.Time(:));
if size(omega, 1) ~= numel(t) || isempty(t) || any(~isfinite(t)) || ...
        any(diff(t) <= 0) || any(~isfinite(omega), "all")
    error("AOCS:Analysis:InvalidBodyLog", "omega_b requires finite, strictly increasing samples.");
end

if ~isfield(AOCS, "ReactionWheelsConfig")
    invariants = computeAocsInvariants(omega, AOCS.Spacecraft.I_B);
    invariants.Model = "rigid_body";
    invariants.Time = t;
    return
end

logs = out.logsout;
element = logs.get("rw_speed_rad_s");
if isempty(element)
    error("AOCS:Analysis:MissingWheelLog", ...
        "Coupled momentum and energy require rw_speed_rad_s.");
end
wheel = element.Values;
tw = double(wheel.Time(:));
speed = loggedSignalMatrix(wheel.Data, 3, "rw_speed_rad_s");
if size(speed, 1) ~= numel(tw) || numel(tw) < 2 || ...
        any(~isfinite(tw)) || any(diff(tw) <= 0) || any(~isfinite(speed), "all")
    error("AOCS:Analysis:InvalidWheelLog", ...
        "rw_speed_rad_s requires finite, strictly increasing samples.");
end
tol = 32 * eps(max(1, max(abs([t; tw]))));
if t(1) < tw(1)-tol || t(end) > tw(end)+tol
    error("AOCS:Analysis:WheelLogCoverage", ...
        "rw_speed_rad_s does not cover the full omega_b time interval.");
end
tQuery = min(max(t, tw(1)), tw(end));
speed = interp1(tw, speed, tQuery, "linear");

config = AOCS.ReactionWheelsConfig;
if numel(config.Wheels) ~= 3
    error("AOCS:Analysis:WheelConfiguration", "Exactly three wheels are required.");
end
A_B = reactionWheelAxes(config, true);
D = diag([config.Wheels.spin_inertia_kg_m2]);
I_B = AOCS.Spacecraft.I_B;
wheelMomentum = (A_B * D * speed.').';
bodyMomentum = (I_B * omega.').';

invariants = struct();
invariants.H_B = bodyMomentum + wheelMomentum;
invariants.E_rot = 0.5 * sum(omega .* bodyMomentum, 2) + ...
    sum(omega .* wheelMomentum, 2) + 0.5 * sum((speed * D) .* speed, 2);
invariants.H_norm = vecnorm(invariants.H_B, 2, 2);
invariants.Model = "body_and_reaction_wheels";
invariants.Time = t;
end

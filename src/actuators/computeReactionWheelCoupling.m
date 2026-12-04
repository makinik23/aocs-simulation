function [bodyTorque_B, rotorAcceleration, reference, limited, infeasible, momentum_B, energy_J] = ...
    computeReactionWheelCoupling(omega_B, speed, motorTorque, rotorTorque, driveEnabled, request, externalTorque_B, inertia_B, config)
%COMPUTEREACTIONWHEELCOUPLING Internal RW dynamics, native 6DOF torque port.
% inertia_B is TOTAL LOCKED inertia about system COM, including all wheels.
% omega_B is body/inertial rate in B; speed is rotor/stator rate [rad/s].
% motorTorque and rotorTorque=motorTorque-friction act on rotors [N*m].
% Fixed, balanced axisymmetric rotors; no independent body-rate integrator.
%
% bodyTorque_B is the effective RW torque [N*m] for an unchanged 6DOF block
% using inertia_B. The external torque is added ONCE outside ReactionWheels.
% Its use in this internal derivative solve does not add it to the output.
% K and b, relative-speed protection and all wheel state stay inside RW.
%#codegen
axes_B = reactionWheelAxes(config, true);
spinInertia = zeros(3, 1);
for i = 1:3
    spinInertia(i) = config.Wheels(i).spin_inertia_kg_m2;
end
relativeMomentum = spinInertia .* speed;
wheelMomentum_B = axes_B * relativeMomentum;
momentum_B = inertia_B * omega_B + wheelMomentum_B;
effectiveInertia_B = inertia_B - axes_B * diag(spinInertia) * axes_B.';
freeTorque_B = externalTorque_B - cross(omega_B, momentum_B);
bodyAcceleration_B = effectiveInertia_B \ (freeTorque_B - axes_B * rotorTorque);
rotorAcceleration = rotorTorque ./ spinInertia - axes_B.' * bodyAcceleration_B;

% With I_B already containing locked wheels, -A*rotorTorque alone is not
% the correct 6DOF input correction. Account for relative momentum change
% and transport of that momentum by the rotating body frame.
bodyTorque_B = -(axes_B * (spinInertia .* rotorAcceleration)) ...
    - cross(omega_B, wheelMomentum_B);

torqueToAcceleration = diag(1 ./ spinInertia) ...
    + axes_B.' * (effectiveInertia_B \ axes_B);
accelerationBias = -(axes_B.' * (effectiveInertia_B \ freeTorque_B));
[reference, limited, infeasible] = limitReactionWheelReferences( ...
    request, speed, motorTorque, rotorTorque, driveEnabled, ...
    torqueToAcceleration, accelerationBias, config);
energy_J = 0.5 * (omega_B.' * inertia_B * omega_B) ...
    + omega_B.' * wheelMomentum_B ...
    + 0.5 * sum(spinInertia .* speed .* speed);
end

function [reference, limited, infeasible] = limitReactionWheelReferences( ...
    request, speed, motorTorque, rotorTorque, driveEnabled, torqueToAcceleration, accelerationBias, config)
%LIMITREACTIONWHEELREFERENCES Local coupled three-drive speed governor.
% All speeds are relative rotor/stator; all motor torques act on rotors.
% Plant: speedDot=b+K*u; T*motorTorqueDot=reference-motorTorque.
% A small, toolbox-free QP projects the requested reference onto motor limits
% and second-order relative-speed barrier inequalities. The local prediction
% freezes b and uses the instantaneous signed friction slope; lambda_i=1/T_i.
% No rotor or motor state reset.
% This is a nominal local drive governor, not a universal hard-speed guarantee
% against arbitrary external/body acceleration or finite-step nonlinear changes.
% If the envelope is infeasible, torque capability/disable remain hard, speed
% constraints become soft, and the per-wheel infeasible output is asserted.
%#codegen
timeConstant = zeros(3, 1);
minimumSpeed = zeros(3, 1); maximumSpeed = zeros(3, 1);
minimumTorque = zeros(3, 1); maximumTorque = zeros(3, 1);
scale = zeros(3, 1);
frictionSlope = zeros(3, 1);
for i = 1:3
    wheel = config.Wheels(i);
    timeConstant(i) = wheel.time_constant_s;
    minimumSpeed(i) = wheel.min_speed_rad_s;
    maximumSpeed(i) = wheel.max_speed_rad_s;
    scale(i) = max(abs(wheel.min_torque_Nm), abs(wheel.max_torque_Nm));
    [~, frictionSlope(i)] = computeReactionWheelFriction(speed(i), wheel);
    if driveEnabled(i)
        minimumTorque(i) = wheel.min_torque_Nm;
        maximumTorque(i) = wheel.max_torque_Nm;
    end
end
lambda = 1 ./ timeConstant;
velocity = accelerationBias + torqueToAcceleration * rotorTorque;
lowerJerk = -2 * lambda .* velocity - lambda.^2 .* (speed - minimumSpeed);
upperJerk = -2 * lambda .* velocity + lambda.^2 .* (maximumSpeed - speed);
referenceToJerk = torqueToAcceleration * diag(lambda);
% d(net torque)/dt = lambda.*(reference-motorTorque) - frictionSlope.*velocity.
% The Stribeck slope can be negative; retain its sign in both inequalities.
frictionJerk = torqueToAcceleration * (frictionSlope .* velocity);
% Dimensionless decision x_i=reference_i / scale_i improves conditioning.
matrix = zeros(12, 3); bound = zeros(12, 1);
matrix(1:3, :) = referenceToJerk * diag(scale);
matrix(4:6, :) = -matrix(1:3, :);
bound(1:3) = referenceToJerk * motorTorque + upperJerk + frictionJerk;
bound(4:6) = -referenceToJerk * motorTorque - lowerJerk - frictionJerk;
for i = 1:6
    rowNorm = norm(matrix(i, :));
    matrix(i, :) = matrix(i, :) / rowNorm;
    bound(i) = bound(i) / rowNorm;
end
matrix(7:9, :) = eye(3); matrix(10:12, :) = -eye(3);
bound(7:9) = maximumTorque ./ scale;
bound(10:12) = -minimumTorque ./ scale;
target = request ./ scale;
[decision, feasible] = projectThreeTorques(target, matrix, bound);
% Physical torque bounds and disabled references always take priority.
reference = min(max(decision .* scale, minimumTorque), maximumTorque);
limited = abs(reference - request) > 1e-10 * scale;
jerk = referenceToJerk * (reference - motorTorque) - frictionJerk;
jerkTolerance = 1e-10 * max(ones(3, 1), max(abs(lowerJerk), abs(upperJerk)));
infeasible = jerk < lowerJerk - jerkTolerance | jerk > upperJerk + jerkTolerance;
% The first-order barrier inequalities define a sufficient certificate
% domain, not necessary physical viability. Report when the current state is
% outside that domain even if the QP can command a safe recovery.
velocityTolerance = 1e-10 * max(ones(3, 1), abs(velocity));
infeasible = infeasible | velocity > lambda .* (maximumSpeed - speed) + velocityTolerance ...
    | velocity < -lambda .* (speed - minimumSpeed) - velocityTolerance ...
    | speed > maximumSpeed | speed < minimumSpeed;
if ~feasible && ~any(infeasible)
    infeasible(:) = true;
end
end

function [best, feasible] = projectThreeTorques(target, matrix, bound)
% Euclidean projection: enumerate at most three independent active faces.
% Fixed 12 constraints, bounded loops, no Optimization Toolbox dependency.
tolerance = 1e-10;
best = target; bestCost = inf; feasible = false;
if all(matrix * target <= bound + tolerance)
    feasible = true;
    return;
end
for i = 1:12
    active = matrix(i, :);
    multiplier = (active * target - bound(i)) / (active * active.');
    candidate = target - active.' * multiplier;
    if multiplier >= -tolerance
        [best, bestCost, feasible] = accept(candidate, target, matrix, bound, best, bestCost, feasible);
    end
    for j = i+1:12
        pair = matrix([i, j], :); gram2 = pair * pair.';
        if rcond(gram2) > 1e-12
            multipliers2 = gram2 \ (pair * target - bound([i, j]));
            candidate = target - pair.' * multipliers2;
            if all(multipliers2 >= -tolerance)
                [best, bestCost, feasible] = accept(candidate, target, matrix, bound, best, bestCost, feasible);
            end
        end
        for k = j+1:12
            triple = matrix([i, j, k], :); gram3 = triple * triple.';
            if rcond(gram3) > 1e-12
                multipliers3 = gram3 \ (triple * target - bound([i, j, k]));
                candidate = target - triple.' * multipliers3;
                if all(multipliers3 >= -tolerance)
                    [best, bestCost, feasible] = accept(candidate, target, matrix, bound, best, bestCost, feasible);
                end
            end
        end
    end
end
if ~feasible
    % Minimize squared speed-envelope violation with hard motor bounds.
    lower = -bound(10:12); upper = bound(7:9);
    best = min(max(target, lower), upper);
    speedMatrix = matrix(1:6, :); speedBound = bound(1:6);
    regularization = 1e-6;
    step = 1 / (sum(sum(speedMatrix.^2)) + regularization);
    for iteration = 1:64
        violation = max(speedMatrix * best - speedBound, 0);
        gradient = speedMatrix.' * violation + regularization * (best - target);
        best = min(max(best - step * gradient, lower), upper);
    end
end
end

function [best, cost, feasible] = accept(candidate, target, matrix, bound, best, cost, feasible)
if all(matrix * candidate <= bound + 1e-10)
    distance = sum((candidate - target).^2);
    if distance < cost
        best = candidate; cost = distance; feasible = true;
    end
end
end

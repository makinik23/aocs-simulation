function ReactionWheelStateBus = createReactionWheelStateBus(targetWorkspace)
% Description:
%   Defines physical truth for one reaction wheel. Named Out Bus Element
%   blocks assemble the WheelState output in each wheel subsystem.
%
% Arguments:
%   targetWorkspace - Optional workspace selector. Use "base" to assign the
%                     bus object to the MATLAB base workspace; "none" does not assign.
%
% Outputs:
%   ReactionWheelStateBus - Simulink.Bus object for one wheel state.

if nargin < 1
    targetWorkspace = "base";
end
targetWorkspace = string(targetWorkspace);

elems(1) = busElement("speed_rad_s", "double", "rad/s", ...
    "Rotor angular speed relative to its stator");
elems(2) = busElement("net_rotor_torque_Nm", "double", "N*m", ...
    "Motor torque minus signed bearing friction, acting on the rotor");
elems(3) = busElement("motor_torque_Nm", "double", "N*m", ...
    "Actual motor torque after drive dynamics");
elems(4) = busElement("friction_torque_Nm", "double", "N*m", ...
    "Signed bearing friction subtracted from motor torque");
elems(5) = busElement("drive_enabled", "boolean", "1", ...
    "Effective configuration and command drive permission");
elems(6) = busElement("torque_limited", "boolean", "1", ...
    "Torque amplitude limit changed the request");

ReactionWheelStateBus = Simulink.Bus;
ReactionWheelStateBus.Description = "Individual wheel physical truth, not measured telemetry";
ReactionWheelStateBus.Elements = elems;

if targetWorkspace == "base"
    assignin("base", "ReactionWheelStateBus", ReactionWheelStateBus);
end
end

function elem = busElement(name, dataType, unit, description)
% Description:
%   Creates one explicitly typed scalar wheel-state element.

elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = 1;
elem.DataType = dataType;
elem.Unit = unit;
elem.Description = description;
end

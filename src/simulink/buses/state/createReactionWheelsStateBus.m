function ReactionWheelsStateBus = createReactionWheelsStateBus(targetWorkspace)
% Description:
%   Defines physical truth for three wheel drives. Wheel_Z, Wheel_X, and
%   Wheel_Y occupy configuration slots 1, 2, and 3 for the default mounting.
%   Governor flags are 3-by-1 vectors in the same order. This is simulation
%   truth, not measured or estimated wheel telemetry.
%
% Arguments:
%   targetWorkspace - Optional workspace selector. Use "base" to assign the
%                     bus object to the MATLAB base workspace; "none" does not assign.
%
% Outputs:
%   ReactionWheelsStateBus - Simulink.Bus object for wheel-group state.

if nargin < 1
    targetWorkspace = "base";
end
targetWorkspace = string(targetWorkspace);

elems(1) = busElement("Wheel_Z", 1, "Bus: ReactionWheelStateBus", "", ...
    "Wheel state in configuration slot 1");
elems(2) = busElement("Wheel_X", 1, "Bus: ReactionWheelStateBus", "", ...
    "Wheel state in configuration slot 2");
elems(3) = busElement("Wheel_Y", 1, "Bus: ReactionWheelStateBus", "", ...
    "Wheel state in configuration slot 3");
elems(4) = busElement("speed_limited", [3 1], "boolean", "1", ...
    "Coupled local speed governor changed the motor reference");
elems(5) = busElement("speed_limit_infeasible", [3 1], "boolean", "1", ...
    "Local relative-speed envelope cannot be certified with current state and available motor torque");

ReactionWheelsStateBus = Simulink.Bus;
ReactionWheelsStateBus.Description = ...
    "ReactionWheels physical truth and drive-limit status in configured wheel order";
ReactionWheelsStateBus.Elements = elems;

if targetWorkspace == "base"
    assignin("base", "ReactionWheelsStateBus", ReactionWheelsStateBus);
end
end

function elem = busElement(name, dimensions, dataType, unit, description)
% Description:
%   Creates one explicitly typed wheel-group state element.

elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = dimensions;
elem.DataType = dataType;
if unit ~= ""
    elem.Unit = unit;
end
elem.Description = description;
end

function ReactionWheelsConfigBus = createReactionWheelsConfigBus(targetWorkspace)
% Description:
%   Defines the configuration contract for three reaction wheels.
%
% Arguments:
%   targetWorkspace - Optional workspace selector. Use "base" to assign the
%                     bus object to the MATLAB base workspace; "none" does not assign.
%
% Outputs:
%   ReactionWheelsConfigBus - Simulink.Bus object for the wheel group.

if nargin < 1
    targetWorkspace = "base";
end
targetWorkspace = string(targetWorkspace);

elems(1) = busElement("enabled", 1, "boolean", "1", ...
    "ReactionWheels group drive permission; disabling it does not remove the physical rotors");
elems(2) = busElement("Wheels", [3 1], "Bus: ReactionWheelConfigBus", "", ...
    "Three individual reaction-wheel configurations");

ReactionWheelsConfigBus = Simulink.Bus;
ReactionWheelsConfigBus.Description = ...
    "Three-wheel ReactionWheels group configuration";
ReactionWheelsConfigBus.Elements = elems;

if targetWorkspace == "base"
    assignin("base", "ReactionWheelsConfigBus", ReactionWheelsConfigBus);
end
end

function elem = busElement(name, dimensions, dataType, unit, description)
% Description:
%   Creates one explicitly typed wheel-group configuration element.

elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = dimensions;
elem.DataType = dataType;
if unit ~= ""
    elem.Unit = unit;
end
elem.Description = description;
end

function ReactionWheelCommandBus = createReactionWheelCommandBus(targetWorkspace)
% Description:
%   Defines one wheel drive command. Positive torque acts on the rotor
%   along its positive actual spin axis.
%
% Arguments:
%   targetWorkspace - Optional workspace selector. Use "base" to assign the
%                     bus object to the MATLAB base workspace; "none" does not assign.
%
% Outputs:
%   ReactionWheelCommandBus - Simulink.Bus object for one wheel command.

if nargin < 1
    targetWorkspace = "base";
end
targetWorkspace = string(targetWorkspace);

elems(1) = busElement("motor_torque_cmd_Nm", 1, "double", "N*m", ...
    "Requested motor torque acting on the rotor");
elems(2) = busElement("drive_enabled", 1, "boolean", "1", ...
    "Operational drive permission, combined with group and individual config permissions");

ReactionWheelCommandBus = Simulink.Bus;
ReactionWheelCommandBus.Description = "One reaction-wheel motor command and drive permission";
ReactionWheelCommandBus.Elements = elems;

if targetWorkspace == "base"
    assignin("base", "ReactionWheelCommandBus", ReactionWheelCommandBus);
end
end

function elem = busElement(name, dimensions, dataType, unit, description)
% Description:
%   Creates one explicitly typed reaction-wheel command element.

elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = dimensions;
elem.DataType = dataType;
elem.Unit = unit;
elem.Description = description;
end

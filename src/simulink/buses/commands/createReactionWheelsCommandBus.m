function ReactionWheelsCommandBus = createReactionWheelsCommandBus(targetWorkspace)
% Description:
%   Defines commands for three wheel drives in ReactionWheelsConfig.Wheels
%   order. The default slots Wheel_Z, Wheel_X, Wheel_Y are nominally aligned
%   with +Z_B, +X_B, +Y_B. Positive torque acts on the rotor along its
%   positive actual spin axis.
%
% Arguments:
%   targetWorkspace - Optional workspace selector. Use "base" to assign the
%                     bus object to the MATLAB base workspace; "none" does not assign.
%
% Outputs:
%   ReactionWheelsCommandBus - Simulink.Bus object for three wheel commands.

if nargin < 1
    targetWorkspace = "base";
end
targetWorkspace = string(targetWorkspace);

elems(1) = busElement("Wheel_Z", "Wheel command in configuration slot 1");
elems(2) = busElement("Wheel_X", "Wheel command in configuration slot 2");
elems(3) = busElement("Wheel_Y", "Wheel command in configuration slot 3");

ReactionWheelsCommandBus = Simulink.Bus;
ReactionWheelsCommandBus.Description = ...
    "Wheel commands in configured order, default Z-X-Y";
ReactionWheelsCommandBus.Elements = elems;

if targetWorkspace == "base"
    assignin("base", "ReactionWheelsCommandBus", ReactionWheelsCommandBus);
end
end

function elem = busElement(name, description)
% Description:
%   Creates one wheel-command bus element in its configuration slot.

elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = 1;
elem.DataType = "Bus: ReactionWheelCommandBus";
elem.Description = description;
end

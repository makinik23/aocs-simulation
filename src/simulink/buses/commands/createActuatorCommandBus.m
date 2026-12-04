function ActuatorCommandBus = createActuatorCommandBus(targetWorkspace)
% Description:
%   Defines actuator-specific commands leaving GNC. ReactionWheels contains
%   signed motor torque requests in configured wheel order. Future actuator
%   families receive separate, explicitly typed fields; a magnetic dipole
%   command must not be interpreted as a wheel torque.
%
% Arguments:
%   targetWorkspace - Optional workspace selector. Use "base" to assign the
%                     bus object to the MATLAB base workspace; "none" does not assign.
%
% Outputs:
%   ActuatorCommandBus - Simulink.Bus object for actuator commands.

if nargin < 1
    targetWorkspace = "base";
end
targetWorkspace = string(targetWorkspace);

elems(1) = busElement("ReactionWheels", "Bus: ReactionWheelsCommandBus", ...
    "Commands routed exclusively to the reaction-wheel drives");

ActuatorCommandBus = Simulink.Bus;
ActuatorCommandBus.Description = ...
    "GNC output with a distinct typed command for each actuator family";
ActuatorCommandBus.Elements = elems;

if targetWorkspace == "base"
    assignin("base", "ActuatorCommandBus", ActuatorCommandBus);
end
end

function elem = busElement(name, dataType, description)
% Description:
%   Creates one explicitly typed actuator-command family element.

elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = 1;
elem.DataType = dataType;
elem.Description = description;
end

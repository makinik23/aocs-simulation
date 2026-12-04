function ReactionWheelsMeasurementBus = createReactionWheelsMeasurementBus(targetWorkspace)
%CREATEREACTIONWHEELSMEASUREMENTBUS Group encoder measurements in wheel order.
% Wheel_Z, Wheel_X, Wheel_Y correspond to configuration slots 1, 2, 3.
if nargin < 1
    targetWorkspace = "base";
end
createReactionWheelMeasurementBus(targetWorkspace);
elems(1) = busElement("Wheel_Z");
elems(2) = busElement("Wheel_X");
elems(3) = busElement("Wheel_Y");
ReactionWheelsMeasurementBus = Simulink.Bus;
ReactionWheelsMeasurementBus.Description = "Three reaction wheel encoder measurements";
ReactionWheelsMeasurementBus.Elements = elems;
if string(targetWorkspace) == "base"
    assignin("base", "ReactionWheelsMeasurementBus", ReactionWheelsMeasurementBus);
end
end

function elem = busElement(name)
elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = 1;
elem.DataType = "Bus: ReactionWheelMeasurementBus";
end

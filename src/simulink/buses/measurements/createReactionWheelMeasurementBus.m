function ReactionWheelMeasurementBus = createReactionWheelMeasurementBus(targetWorkspace)
%CREATEREACTIONWHEELMEASUREMENTBUS Define ideal wheel encoder telemetry.
% speed_rad_s is rotor speed relative to its stator. sample_time_s is the
% acquisition time, not a driver receipt timestamp. No friction truth is exposed.
if nargin < 1
    targetWorkspace = "base";
end
elems(1) = busElement("speed_rad_s", "double", "rad/s", "Measured rotor/stator speed");
elems(2) = busElement("sample_time_s", "double", "s", "Measurement acquisition time");
elems(3) = busElement("valid", "boolean", "1", "Encoder measurement is valid");
ReactionWheelMeasurementBus = Simulink.Bus;
ReactionWheelMeasurementBus.Description = "One reaction wheel encoder measurement";
ReactionWheelMeasurementBus.Elements = elems;
if string(targetWorkspace) == "base"
    assignin("base", "ReactionWheelMeasurementBus", ReactionWheelMeasurementBus);
end
end

function elem = busElement(name, dataType, unit, description)
elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = 1;
elem.DataType = dataType;
elem.Unit = unit;
elem.Description = description;
end

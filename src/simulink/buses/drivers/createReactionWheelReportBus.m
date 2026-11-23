function ReactionWheelReportBus = createReactionWheelReportBus(targetWorkspace)
%CREATEREACTIONWHEELREPORTBUS Define one received wheel encoder report.
% sample_time_s is acquisition time; receive_time_s is driver receipt time.
if nargin < 1
    targetWorkspace = "base";
end
elems(1) = busElement("speed_rad_s", "double", "rad/s", "Measured rotor/stator speed");
elems(2) = busElement("sample_time_s", "double", "s", "Measurement acquisition time");
elems(3) = busElement("valid", "boolean", "1", "Encoder measurement is valid");
elems(4) = busElement("receive_time_s", "double", "s", "Driver receipt time");
elems(5) = busElement("sequence_id", "uint32", "1", "Receipt sequence identifier");
ReactionWheelReportBus = Simulink.Bus;
ReactionWheelReportBus.Description = "One received reaction wheel encoder report";
ReactionWheelReportBus.Elements = elems;
if string(targetWorkspace) == "base"
    assignin("base", "ReactionWheelReportBus", ReactionWheelReportBus);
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

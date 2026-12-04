function ReactionWheelsReportBus = createReactionWheelsReportBus(targetWorkspace)
%CREATEREACTIONWHEELSREPORTBUS Group received wheel reports in slot order.
if nargin < 1
    targetWorkspace = "base";
end
createReactionWheelReportBus(targetWorkspace);
elems(1) = busElement("Wheel_Z", "ReactionWheelReportBus");
elems(2) = busElement("Wheel_X", "ReactionWheelReportBus");
elems(3) = busElement("Wheel_Y", "ReactionWheelReportBus");
ReactionWheelsReportBus = Simulink.Bus;
ReactionWheelsReportBus.Description = "Received reports from three reaction wheels";
ReactionWheelsReportBus.Elements = elems;
if string(targetWorkspace) == "base"
    assignin("base", "ReactionWheelsReportBus", ReactionWheelsReportBus);
end
end

function elem = busElement(name, busType)
elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = 1;
elem.DataType = "Bus: " + busType;
end

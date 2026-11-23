function ReactionWheelsReadStatusBus = createReactionWheelsReadStatusBus(targetWorkspace)
%CREATEREACTIONWHEELSREADSTATUSBUS Group wheel driver read-status snapshots.
if nargin < 1
    targetWorkspace = "base";
end
createDriverReadStatusBus(targetWorkspace);
elems(1) = busElement("Wheel_Z", "DriverReadStatusBus");
elems(2) = busElement("Wheel_X", "DriverReadStatusBus");
elems(3) = busElement("Wheel_Y", "DriverReadStatusBus");
ReactionWheelsReadStatusBus = Simulink.Bus;
ReactionWheelsReadStatusBus.Description = "Read-status snapshots from three reaction wheel drivers";
ReactionWheelsReadStatusBus.Elements = elems;
if string(targetWorkspace) == "base"
    assignin("base", "ReactionWheelsReadStatusBus", ReactionWheelsReadStatusBus);
end
end

function elem = busElement(name, busType)
elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = 1;
elem.DataType = "Bus: " + busType;
end

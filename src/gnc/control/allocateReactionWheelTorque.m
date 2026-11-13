function command = allocateReactionWheelTorque(bodyTorque_B_Nm, config)
%ALLOCATEREACTIONWHEELTORQUE Allocate a body torque request in GNC.
% bodyTorque_B_Nm is the requested spacecraft torque in body coordinates.
% command contains scalar rotor torque requests and drive permissions for
% Wheel_Z, Wheel_X, Wheel_Y (configuration slots 1, 2, 3 respectively).
% Allocation uses nominal, flight-software-known mounting axes; physical
% mounting errors and drive limitations remain in the actuator plant.
%#codegen
nominalAxes_B = reactionWheelAxes(config, false);

torque_Nm = -(nominalAxes_B \ bodyTorque_B_Nm);

command.Wheel_Z.motor_torque_cmd_Nm = torque_Nm(1);
command.Wheel_Z.drive_enabled = true;
command.Wheel_X.motor_torque_cmd_Nm = torque_Nm(2);
command.Wheel_X.drive_enabled = true;
command.Wheel_Y.motor_torque_cmd_Nm = torque_Nm(3);
command.Wheel_Y.drive_enabled = true;

end

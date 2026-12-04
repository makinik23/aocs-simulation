function ReactionWheelConfigBus = createReactionWheelConfigBus(targetWorkspace)
% Description:
%   Defines the physical rotor and drive configuration for one reaction wheel.
%
% Arguments:
%   targetWorkspace - Optional workspace selector. Use "base" to assign the
%                     bus object to the MATLAB base workspace; "none" does not assign.
%
% Outputs:
%   ReactionWheelConfigBus - Simulink.Bus object for one reaction wheel.

if nargin < 1
    targetWorkspace = "base";
end
targetWorkspace = string(targetWorkspace);

elems(1) = busElement("enabled", 1, "boolean", "1", ...
    "Drive permission; disabling the drive does not remove the physical rotor");
elems(2) = busElement("nominal_axis_B", [3 1], "double", "1", ...
    "Nominal rotor spin axis expressed in spacecraft body frame B");
elems(3) = busElement("misalignment_rotvec_B_rad", [3 1], "double", "rad", ...
    "Mounting misalignment rotation vector expressed in body frame B; not Euler angles");
elems(4) = busElement("spin_inertia_kg_m2", 1, "double", "kg*m^2", ...
    "Rotor moment of inertia about its spin axis");
elems(5) = busElement("initial_speed_rad_s", 1, "double", "rad/s", ...
    "Initial rotor angular speed relative to the wheel stator");
elems(6) = busElement("time_constant_s", 1, "double", "s", ...
    "Drive torque response time constant");
elems(7) = busElement("command_delay_s", 1, "double", "s", ...
    "Delay applied to commanded drive torque");
elems(8) = busElement("command_sample_time_s", 1, "double", "s", ...
    "Sample interval of commanded drive torque");
elems(9) = busElement("torque_scale_factor", 1, "double", "1", ...
    "Multiplicative factor applied to commanded drive torque");
elems(10) = busElement("torque_offset_Nm", 1, "double", "N*m", ...
    "Additive drive torque offset; positive torque acts on the rotor");
elems(11) = busElement("min_torque_Nm", 1, "double", "N*m", ...
    "Minimum drive torque acting on the rotor");
elems(12) = busElement("max_torque_Nm", 1, "double", "N*m", ...
    "Maximum drive torque acting on the rotor");
elems(13) = busElement("min_speed_rad_s", 1, "double", "rad/s", ...
    "Minimum rotor angular speed relative to the wheel stator");
elems(14) = busElement("max_speed_rad_s", 1, "double", "rad/s", ...
    "Maximum rotor angular speed relative to the wheel stator");
elems(15) = busElement("friction_enabled", 1, "boolean", "1", ...
    "Enable rotor-stator friction model");
elems(16) = busElement("friction_model_id", 1, "uint8", "1", ...
    "Rotor-stator friction model identifier; 1 = Coulomb-Stribeck");
elems(17) = busElement("coulomb_torque_Nm", 1, "double", "N*m", ...
    "Coulomb friction torque magnitude opposing rotor speed relative to stator");
elems(18) = busElement("static_torque_Nm", 1, "double", "N*m", ...
    "Stribeck friction torque level near zero relative rotor speed");
elems(19) = busElement("viscous_coefficient_Nm_s_per_rad", 1, "double", "N*m*s/rad", ...
    "Viscous friction coefficient for rotor speed relative to stator");
elems(20) = busElement("stribeck_speed_rad_s", 1, "double", "rad/s", ...
    "Characteristic relative rotor speed of the Stribeck transition");
elems(21) = busElement("stribeck_exponent", 1, "double", "1", ...
    "Dimensionless exponent shaping the Stribeck transition");
elems(22) = busElement("regularization_speed_rad_s", 1, "double", "rad/s", ...
    "Positive numerical speed scale smoothing friction torque through zero speed");

ReactionWheelConfigBus = Simulink.Bus;
ReactionWheelConfigBus.Description = ...
    "One reaction wheel's rotor, mounting, drive, limits, and friction configuration";
ReactionWheelConfigBus.Elements = elems;

if targetWorkspace == "base"
    assignin("base", "ReactionWheelConfigBus", ReactionWheelConfigBus);
end
end

function elem = busElement(name, dimensions, dataType, unit, description)
% Description:
%   Creates one explicitly typed reaction-wheel configuration element.

elem = Simulink.BusElement;
elem.Name = name;
elem.Dimensions = dimensions;
elem.DataType = dataType;
elem.Unit = unit;
elem.Description = description;
end

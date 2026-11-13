function config = readReactionWheelsConfig(actuators)
%READREACTIONWHEELSCONFIG Validate wheel parameters and resolve SI vectors.
% The wheel order is retained from JSON. Axes are expressed in spacecraft
% body frame B; misalignment is a rotation vector in B, not Euler angles.
% Missing reaction-wheel configuration represents a disabled, empty assembly.

config = struct('Enabled', false, 'Wheels', struct([]));
raw = optionalStructField(actuators, "reaction_wheels");
if isempty(raw)
    return;
end

path = "actuators.reaction_wheels";
config.Enabled = logicalScalarField(raw, "enabled", path + ".enabled");
wheels = requireField(raw, "wheels", path + ".wheels");
if isempty(wheels)
    if config.Enabled || ~(isnumeric(wheels) || isstruct(wheels) || iscell(wheels))
        error("AOCS:Config:InvalidField", ...
            "Config field %s.wheels must contain wheels when enabled.", path);
    end
    return;
end
if ~(isstruct(wheels) || iscell(wheels)) || ~isvector(wheels)
    error("AOCS:Config:InvalidField", ...
        "Config field %s.wheels must be an array of objects.", path);
end

ids = strings(numel(wheels), 1);
for index = 1:numel(wheels)
    if iscell(wheels)
        wheel = wheels{index};
    else
        wheel = wheels(index);
    end
    wheelConfig = readWheel(wheel, path + ".wheels(" + index + ")");
    if index == 1
        config.Wheels = repmat(wheelConfig, numel(wheels), 1);
    else
        config.Wheels(index) = wheelConfig;
    end
    ids(index) = wheelConfig.Id;
end
if numel(unique(ids)) ~= numel(ids)
    error("AOCS:Config:InvalidField", ...
        "Config field %s.wheels must have unique wheel IDs.", path);
end
end

function config = readWheel(raw, path)
if ~isstruct(raw) || ~isscalar(raw)
    error("AOCS:Config:InvalidField", "Config field %s must be an object.", path);
end

config = struct();
config.Id = readString(raw, "id", path);
config.Manufacturer = readString(raw, "manufacturer", path);
config.Model = readString(raw, "model", path);
config.Enabled = logicalScalarField(raw, "enabled", path + ".enabled");

mounting = readObject(raw, "mounting", path);
axis = readVector(mounting, "nominal_axis_B", path + ".mounting");
if abs(norm(axis) - 1.0) > 1e-12
    error("AOCS:Config:InvalidField", ...
        "Config field %s.mounting.nominal_axis_B must be a unit vector.", path);
end
config.Mounting.NominalAxis_B = axis;
config.Mounting.MisalignmentRotvec_B_rad = ...
    readVector(mounting, "misalignment_rotvec_B_rad", path + ".mounting");

rotor = readObject(raw, "rotor", path);
config.Rotor.SpinInertia_kg_m2 = readNumber(rotor, "spin_inertia_kg_m2", path + ".rotor", "positive");
config.Rotor.InitialSpeed_rad_s = readNumber(rotor, "initial_speed_rad_s", path + ".rotor");

drive = readObject(raw, "drive", path);
config.Drive.TimeConstant_s = readNumber(drive, "time_constant_s", path + ".drive", "positive");
config.Drive.CommandDelay_s = readNumber(drive, "command_delay_s", path + ".drive", "nonnegative");
config.Drive.CommandSampleTime_s = readNumber(drive, "command_sample_time_s", path + ".drive", "positive");
config.Drive.TorqueScaleFactor = readNumber(drive, "torque_scale_factor", path + ".drive", "positive");
config.Drive.TorqueOffset_Nm = readNumber(drive, "torque_offset_Nm", path + ".drive");

limits = readObject(raw, "limits", path);
config.Limits.MinTorque_Nm = readNumber(limits, "min_torque_Nm", path + ".limits");
config.Limits.MaxTorque_Nm = readNumber(limits, "max_torque_Nm", path + ".limits", "positive");
config.Limits.MinSpeed_rad_s = readNumber(limits, "min_speed_rad_s", path + ".limits");
config.Limits.MaxSpeed_rad_s = readNumber(limits, "max_speed_rad_s", path + ".limits", "positive");
if config.Limits.MinTorque_Nm >= 0 || config.Limits.MinSpeed_rad_s >= 0
    error("AOCS:Config:InvalidField", ...
        "Config field %s.limits must allow negative and positive torque and speed.", path);
end
if config.Rotor.InitialSpeed_rad_s < config.Limits.MinSpeed_rad_s || ...
        config.Rotor.InitialSpeed_rad_s > config.Limits.MaxSpeed_rad_s
    error("AOCS:Config:InvalidField", ...
        "Config field %s.rotor.initial_speed_rad_s must be within the speed limits.", path);
end

friction = readObject(raw, "friction", path);
config.Friction.Enabled = logicalScalarField(friction, "enabled", path + ".friction.enabled");
config.Friction.Model = enumStringField(friction, "model", path + ".friction.model", "coulomb_stribeck");
config.Friction.CoulombTorque_Nm = readNumber(friction, "coulomb_torque_Nm", path + ".friction", "nonnegative");
config.Friction.StaticTorque_Nm = readNumber(friction, "static_torque_Nm", path + ".friction", "nonnegative");
config.Friction.ViscousCoefficient_Nm_s_per_rad = ...
    readNumber(friction, "viscous_coefficient_Nm_s_per_rad", path + ".friction", "nonnegative");
config.Friction.StribeckSpeed_rad_s = readNumber(friction, "stribeck_speed_rad_s", path + ".friction", "positive");
config.Friction.StribeckExponent = readNumber(friction, "stribeck_exponent", path + ".friction", "positive");
config.Friction.RegularizationSpeed_rad_s = ...
    readNumber(friction, "regularization_speed_rad_s", path + ".friction", "positive");
if config.Friction.StaticTorque_Nm < config.Friction.CoulombTorque_Nm
    error("AOCS:Config:InvalidField", ...
        "Config field %s.friction.static_torque_Nm must be at least coulomb_torque_Nm.", path);
end
end

function value = readObject(parent, name, path)
value = requireStruct(parent, name, path + "." + name);
if ~isscalar(value)
    error("AOCS:Config:InvalidField", ...
        "Config field %s.%s must be a scalar object.", path, name);
end
end

function value = readString(parent, name, path)
value = strtrim(stringScalarField(parent, name, path + "." + name));
if strlength(value) == 0
    error("AOCS:Config:InvalidField", ...
        "Config field %s.%s must be non-empty.", path, name);
end
end

function value = readVector(parent, name, path)
value = requireField(parent, name, path + "." + name);
if ~isnumeric(value) || ~isreal(value) || ~isvector(value) || ...
        numel(value) ~= 3 || any(~isfinite(value(:)))
    error("AOCS:Config:InvalidField", ...
        "Config field %s.%s must be a finite real three-element numeric vector.", path, name);
end
value = double(value(:));
end

function value = readNumber(parent, name, path, range)
if nargin < 4
    range = "finite";
end
value = requireField(parent, name, path + "." + name);
if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ~isfinite(value)
    error("AOCS:Config:InvalidField", ...
        "Config field %s.%s must be a finite real numeric scalar.", path, name);
end
if (range == "positive" && value <= 0) || (range == "nonnegative" && value < 0)
    error("AOCS:Config:InvalidField", ...
        "Config field %s.%s must be %s.", path, name, range);
end
value = double(value);
end

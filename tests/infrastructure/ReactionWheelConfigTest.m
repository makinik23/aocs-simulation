classdef ReactionWheelConfigTest < matlab.unittest.TestCase
	properties (TestParameter)
		invalidCase = struct( ...
			'blankId', struct('path', 'id', 'value', '   '), ...
			'booleanInertia', struct('path', 'rotor.spin_inertia_kg_m2', 'value', true), ...
			'stringInertia', struct('path', 'rotor.spin_inertia_kg_m2', 'value', '2e-6'), ...
			'zeroInertia', struct('path', 'rotor.spin_inertia_kg_m2', 'value', 0), ...
			'zeroAxis', struct('path', 'mounting.nominal_axis_B', 'value', [0 0 0]), ...
			'nonunitAxis', struct('path', 'mounting.nominal_axis_B', 'value', [2 0 0]), ...
			'shortAxis', struct('path', 'mounting.nominal_axis_B', 'value', [1 0]), ...
			'zeroTimeConstant', struct('path', 'drive.time_constant_s', 'value', 0), ...
			'negativeDelay', struct('path', 'drive.command_delay_s', 'value', -0.01), ...
			'zeroSampleTime', struct('path', 'drive.command_sample_time_s', 'value', 0), ...
			'zeroTorqueScale', struct('path', 'drive.torque_scale_factor', 'value', 0), ...
			'positiveMinTorque', struct('path', 'limits.min_torque_Nm', 'value', 1e-4), ...
			'negativeMaxSpeed', struct('path', 'limits.max_speed_rad_s', 'value', -1), ...
			'initialSpeedOutOfRange', struct('path', 'rotor.initial_speed_rad_s', 'value', 2000), ...
			'negativeCoulomb', struct('path', 'friction.coulomb_torque_Nm', 'value', -1e-6), ...
			'staticLessThanCoulomb', struct('path', 'friction.static_torque_Nm', 'value', 1e-6), ...
			'zeroStribeckSpeed', struct('path', 'friction.stribeck_speed_rad_s', 'value', 0), ...
			'zeroStribeckExponent', struct('path', 'friction.stribeck_exponent', 'value', 0), ...
			'zeroRegularizationSpeed', struct('path', 'friction.regularization_speed_rad_s', 'value', 0), ...
			'negativeRegularizationSpeed', struct('path', 'friction.regularization_speed_rad_s', 'value', -0.1), ...
			'nonfiniteRegularizationSpeed', struct('path', 'friction.regularization_speed_rad_s', 'value', Inf), ...
			'unknownFrictionModel', struct('path', 'friction.model', 'value', 'unknown'));
	end

	methods (TestClassSetup)
		function paths(~)
			root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
			addpath(root);
			setupAocsPaths(root, true);
		end
	end

	methods (Test)
		function masterWheelOrderAndAxes(testCase)
			config = loadAocsSimulationConfig();
			wheels = config.Actuators.ReactionWheels.Wheels;

			testCase.verifyTrue(config.Actuators.ReactionWheels.Enabled);
			testCase.verifySize(wheels, [3 1]);
			testCase.verifyEqual(string({wheels.Id}), ["RW1" "RW2" "RW3"]);
			testCase.verifyEqual(wheels(1).Mounting.NominalAxis_B, [0; 0; 1], AbsTol=1e-12);
			testCase.verifyEqual(wheels(2).Mounting.NominalAxis_B, [1; 0; 0], AbsTol=1e-12);
			testCase.verifyEqual(wheels(3).Mounting.NominalAxis_B, [0; 1; 0], AbsTol=1e-12);
		end

		function singleWheelMapsEveryFieldAndAcceptsRowVectors(testCase)
			wheel = referenceWheel();
			wheel.id = 'TEST_RW';
			wheel.manufacturer = 'Example';
			wheel.model = 'Model A';
			wheel.enabled = false;
			wheel.mounting.nominal_axis_B = [0 1 0];
			wheel.mounting.misalignment_rotvec_B_rad = [0.01 0.02 0.03];
			wheel.rotor.initial_speed_rad_s = 12;
			wheel.drive.torque_scale_factor = 0.9;
			wheel.drive.torque_offset_Nm = 1e-7;
			wheel.friction.enabled = false;
			file = writeOverride(testCase, struct('enabled', true, 'wheels', wheel));

			config = loadAocsSimulationConfig(file);
			actual = config.Actuators.ReactionWheels.Wheels;

			testCase.verifyTrue(config.Actuators.ReactionWheels.Enabled);
			testCase.verifySize(actual, [1 1]);
			testCase.verifyEqual(actual.Id, "TEST_RW");
			testCase.verifyEqual(actual.Manufacturer, "Example");
			testCase.verifyEqual(actual.Model, "Model A");
			testCase.verifyFalse(actual.Enabled);
			testCase.verifyEqual(actual.Mounting.NominalAxis_B, [0; 1; 0], AbsTol=1e-12);
			testCase.verifyEqual(actual.Mounting.MisalignmentRotvec_B_rad, [0.01; 0.02; 0.03], AbsTol=1e-12);
			testCase.verifyEqual(actual.Rotor.SpinInertia_kg_m2, wheel.rotor.spin_inertia_kg_m2, AbsTol=1e-15);
			testCase.verifyEqual(actual.Rotor.InitialSpeed_rad_s, 12, AbsTol=1e-12);
			testCase.verifyEqual(actual.Drive.TimeConstant_s, wheel.drive.time_constant_s, AbsTol=1e-12);
			testCase.verifyEqual(actual.Drive.CommandDelay_s, wheel.drive.command_delay_s, AbsTol=1e-12);
			testCase.verifyEqual(actual.Drive.CommandSampleTime_s, wheel.drive.command_sample_time_s, AbsTol=1e-12);
			testCase.verifyEqual(actual.Drive.TorqueScaleFactor, 0.9, AbsTol=1e-12);
			testCase.verifyEqual(actual.Drive.TorqueOffset_Nm, 1e-7, AbsTol=1e-15);
			testCase.verifyEqual(actual.Limits.MinTorque_Nm, wheel.limits.min_torque_Nm, AbsTol=1e-15);
			testCase.verifyEqual(actual.Limits.MaxTorque_Nm, wheel.limits.max_torque_Nm, AbsTol=1e-15);
			testCase.verifyEqual(actual.Limits.MinSpeed_rad_s, wheel.limits.min_speed_rad_s, AbsTol=1e-10);
			testCase.verifyEqual(actual.Limits.MaxSpeed_rad_s, wheel.limits.max_speed_rad_s, AbsTol=1e-10);
			testCase.verifyFalse(actual.Friction.Enabled);
			testCase.verifyEqual(actual.Friction.Model, "coulomb_stribeck");
			testCase.verifyEqual(actual.Friction.CoulombTorque_Nm, wheel.friction.coulomb_torque_Nm, AbsTol=1e-15);
			testCase.verifyEqual(actual.Friction.StaticTorque_Nm, wheel.friction.static_torque_Nm, AbsTol=1e-15);
			testCase.verifyEqual(actual.Friction.ViscousCoefficient_Nm_s_per_rad, wheel.friction.viscous_coefficient_Nm_s_per_rad, AbsTol=1e-18);
			testCase.verifyEqual(actual.Friction.StribeckSpeed_rad_s, wheel.friction.stribeck_speed_rad_s, AbsTol=1e-12);
			testCase.verifyEqual(actual.Friction.StribeckExponent, wheel.friction.stribeck_exponent, AbsTol=1e-12);
			testCase.verifyEqual(actual.Friction.RegularizationSpeed_rad_s, wheel.friction.regularization_speed_rad_s, AbsTol=1e-12);
		end

		function inheritedOverrideReplacesWholeWheelArray(testCase)
			wheel = referenceWheel();
			wheel.id = 'ONLY_ONE';
			file = writeOverride(testCase, struct('enabled', true, 'wheels', wheel));

			config = loadAocsSimulationConfig(file);

			testCase.verifySize(config.Actuators.ReactionWheels.Wheels, [1 1]);
			testCase.verifyEqual(config.Actuators.ReactionWheels.Wheels.Id, "ONLY_ONE");
		end

		function disabledGroupAllowsEmptyWheels(testCase)
			file = writeOverride(testCase, struct('enabled', false, 'wheels', []));

			config = loadAocsSimulationConfig(file);

			testCase.verifyFalse(config.Actuators.ReactionWheels.Enabled);
			testCase.verifyEmpty(config.Actuators.ReactionWheels.Wheels);
		end

		function absentActuatorsProduceDisabledEmptyGroup(testCase)
			raw = rmfield(loadAocsSimulationConfig().Raw, 'actuators');
			file = writeFullConfig(testCase, raw);

			config = loadAocsSimulationConfig(file);

			testCase.verifyFalse(config.Actuators.ReactionWheels.Enabled);
			testCase.verifyEmpty(config.Actuators.ReactionWheels.Wheels);
		end

		function absentReactionWheelsProduceDisabledEmptyGroup(testCase)
			raw = loadAocsSimulationConfig().Raw;
			raw.actuators = rmfield(raw.actuators, 'reaction_wheels');
			file = writeFullConfig(testCase, raw);

			config = loadAocsSimulationConfig(file);

			testCase.verifyFalse(config.Actuators.ReactionWheels.Enabled);
			testCase.verifyEmpty(config.Actuators.ReactionWheels.Wheels);
		end

		function invalidWheelFieldReportsInvalidField(testCase, invalidCase)
			wheel = setNestedField(referenceWheel(), invalidCase.path, invalidCase.value);
			file = writeOverride(testCase, struct('enabled', true, 'wheels', wheel));

			testCase.verifyError(@() loadAocsSimulationConfig(file), 'AOCS:Config:InvalidField');
		end

		function missingWheelFieldReportsMissingField(testCase)
			wheel = referenceWheel();
			wheel.drive = rmfield(wheel.drive, 'time_constant_s');
			file = writeOverride(testCase, struct('enabled', true, 'wheels', wheel));

			testCase.verifyError(@() loadAocsSimulationConfig(file), 'AOCS:Config:MissingField');
		end

		function duplicateIdsAreRejected(testCase)
			wheel = referenceWheel();
			file = writeOverride(testCase, struct('enabled', true, 'wheels', [wheel wheel]));

			testCase.verifyError(@() loadAocsSimulationConfig(file), 'AOCS:Config:InvalidField');
		end

		function enabledGroupRejectsEmptyWheels(testCase)
			file = writeOverride(testCase, struct('enabled', true, 'wheels', []));

			testCase.verifyError(@() loadAocsSimulationConfig(file), 'AOCS:Config:InvalidField');
		end

		function arraySubobjectIsRejected(testCase)
			wheel = referenceWheel();
			wheel.drive = [wheel.drive wheel.drive];
			file = writeOverride(testCase, struct('enabled', true, 'wheels', wheel));

			testCase.verifyError(@() loadAocsSimulationConfig(file), 'AOCS:Config:InvalidField');
		end
	end
end

function wheel = referenceWheel()
	root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
	raw = jsondecode(fileread(fullfile(root, 'config', 'reaction_wheels.json')));
	wheel = raw.actuators.reaction_wheels.wheels(1);
end

function file = writeOverride(testCase, reactionWheels)
	root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
	file = string(tempname) + '.json';
	testCase.addTeardown(@() delete(file));
	value = struct('extends', fullfile(root, 'config', 'AocsSimulationConfig.json'), ...
		'actuators', struct('reaction_wheels', reactionWheels));
	writeAocsJson(file, value);
end

function file = writeFullConfig(testCase, raw)
	file = string(tempname) + '.json';
	testCase.addTeardown(@() delete(file));
	writeAocsJson(file, raw);
end

function value = setNestedField(value, path, replacement)
	parts = split(string(path), '.');
	value = setNestedParts(value, parts, replacement);
end

function value = setNestedParts(value, parts, replacement)
	name = char(parts(1));
	if isscalar(parts)
		value.(name) = replacement;
	else
		value.(name) = setNestedParts(value.(name), parts(2:end), replacement);
	end
end

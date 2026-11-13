classdef ReactionWheelsConfigBusTest < matlab.unittest.TestCase
	methods (TestClassSetup)
		function paths(~)
			root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
			addpath(root);
			setupAocsPaths(root, true);
		end
	end

	methods (Test)
		function defaultPayloadPreservesWheelOrderAndPhysicalValues(testCase)
			config = loadAocsSimulationConfig();
			payload = config.ReactionWheelsConfig;
			legacy = config.Actuators.ReactionWheels;

			testCase.verifyTrue(islogical(payload.enabled));
			testCase.verifyTrue(payload.enabled);
			testCase.verifySize(payload.Wheels, [3 1]);
			testCase.verifyEqual(string({legacy.Wheels.Id}), ["RW1" "RW2" "RW3"]);
			testCase.verifyEqual([payload.Wheels.nominal_axis_B], [0 1 0; 0 0 1; 1 0 0]);
			testCase.verifyEqual(payload.Wheels(1).spin_inertia_kg_m2, 2.128e-6, AbsTol=1e-15);
			testCase.verifyEqual(payload.Wheels(1).max_torque_Nm, 2.3e-4, AbsTol=1e-15);
			testCase.verifyEqual(payload.Wheels(1).friction_model_id, uint8(1));
			testCase.verifyClass(payload.Wheels(1).friction_model_id, 'uint8');
			testCase.verifyEqual([payload.Wheels.regularization_speed_rad_s], [0.1 0.1 0.1], AbsTol=1e-12);
			testCase.verifyEqual(legacy.Wheels(1).Manufacturer, "CubeSpace");
		end

		function payloadMatchesBothBusSchemas(testCase)
			wheelBus = createReactionWheelConfigBus('none');
			groupBus = createReactionWheelsConfigBus('none');
			payload = loadAocsSimulationConfig().ReactionWheelsConfig;
			wheel = payload.Wheels(1);

			testCase.verifyEqual({groupBus.Elements.Name}', fieldnames(payload));
			testCase.verifyEqual({wheelBus.Elements.Name}', fieldnames(wheel));
			testCase.verifyEqual(string({groupBus.Elements.DataType}), ...
				["boolean" "Bus: ReactionWheelConfigBus"]);
			testCase.verifyEqual(groupBus.Elements(2).Dimensions, [3 1]);
			testCase.verifyEqual(string(wheelBus.Elements(1).DataType), "boolean");
			testCase.verifyEqual(string(wheelBus.Elements(15).DataType), "boolean");
			testCase.verifyEqual(string(wheelBus.Elements(16).DataType), "uint8");
			testCase.verifyTrue(all(string({wheelBus.Elements([2:14 17:22]).DataType}) == "double"));
			testCase.verifyEqual(string(wheelBus.Elements(22).Name), "regularization_speed_rad_s");
			testCase.verifyEqual(string(wheelBus.Elements(22).Unit), "rad/s");
			testCase.verifyEqual(wheelBus.Elements(2).Dimensions, [3 1]);
			testCase.verifyEqual(wheelBus.Elements(3).Dimensions, [3 1]);
			testCase.verifyEqual(string(wheelBus.Elements(4).Unit), "kg*m^2");
			testCase.verifyEqual(string(wheelBus.Elements(5).Unit), "rad/s");
			testCase.verifyEqual(string(wheelBus.Elements(12).Unit), "N*m");
		end

		function registeredBusesCreateCompatibleTypedTemplate(testCase)
			createAocsBuses();
			template = Simulink.Bus.createMATLABStruct('ReactionWheelsConfigBus');
			payload = loadAocsSimulationConfig().ReactionWheelsConfig;

			testCase.verifyEqual(fieldnames(payload), fieldnames(template));
			testCase.verifySize(template.Wheels, [3 1]);
			testCase.verifyEqual(fieldnames(payload.Wheels), fieldnames(template.Wheels));
			assertPayloadMatchesTemplate(testCase, payload, template);
		end

		function reorderedWheelsKeepDistinctDriveAndFrictionValues(testCase)
			root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
			raw = jsondecode(fileread(fullfile(root, 'config', 'reaction_wheels.json')));
			wheels = raw.actuators.reaction_wheels.wheels([3 1 2]);
			wheels(1).drive.torque_scale_factor = 0.81;
			wheels(2).drive.torque_scale_factor = 0.92;
			wheels(3).drive.torque_scale_factor = 1.03;
			wheels(1).friction.coulomb_torque_Nm = 1e-6;
			wheels(2).friction.coulomb_torque_Nm = 2e-6;
			wheels(3).friction.coulomb_torque_Nm = 3e-6;
			file = writeOverride(testCase, struct('enabled', true, 'wheels', wheels));

			config = loadAocsSimulationConfig(file);
			drives = [wheels.drive];
			frictions = [wheels.friction];
			mountings = [wheels.mounting];

			testCase.verifyEqual(string({config.Actuators.ReactionWheels.Wheels.Id}), ...
				["RW3" "RW1" "RW2"]);
			testCase.verifyEqual([config.ReactionWheelsConfig.Wheels.torque_scale_factor], ...
				[drives.torque_scale_factor], AbsTol=1e-12);
			testCase.verifyEqual([config.ReactionWheelsConfig.Wheels.coulomb_torque_Nm], ...
				[frictions.coulomb_torque_Nm], AbsTol=1e-15);
			testCase.verifyEqual([config.ReactionWheelsConfig.Wheels.nominal_axis_B], ...
				reshape([mountings.nominal_axis_B], 3, []));
		end

		function disabledGroupRetainsNumericWheelParameters(testCase)
			wheel = referenceWheel();
			file = writeOverride(testCase, struct('enabled', false, 'wheels', wheel));

			config = loadAocsSimulationConfig(file);

			testCase.verifyFalse(config.ReactionWheelsConfig.enabled);
			testCase.verifySize(config.ReactionWheelsConfig.Wheels, [1 1]);
			testCase.verifyEqual(config.ReactionWheelsConfig.Wheels.spin_inertia_kg_m2, ...
				wheel.rotor.spin_inertia_kg_m2, AbsTol=1e-15);
			testCase.verifyEqual(config.Actuators.ReactionWheels.Wheels.Id, "RW1");
		end

		function loaderAcceptsOneWheelButSetupRejectsFixedBusMismatch(testCase)
			file = writeOverride(testCase, struct('enabled', true, 'wheels', referenceWheel()));

			config = loadAocsSimulationConfig(file);

			testCase.verifySize(config.ReactionWheelsConfig.Wheels, [1 1]);
			testCase.verifyError(@() setupAocsSimulation(file, false), ...
				'AOCS:Simulink:InvalidReactionWheelCount');
		end

		function setupReturnsTypedParameterWithoutPublishing(testCase)
			preserveBaseParameter(testCase);
			clearBaseParameter();

			[aocs, variables] = setupAocsSimulation('', false);

			testCase.verifyClass(variables.AOCS_ReactionWheelsConfig, 'Simulink.Parameter');
			testCase.verifyEqual(string(variables.AOCS_ReactionWheelsConfig.DataType), ...
				"Bus: ReactionWheelsConfigBus");
			testCase.verifyEqual(string(variables.AOCS_ReactionWheelsConfig.CoderInfo.StorageClass), ...
				"Auto");
			testCase.verifyEqual(variables.AOCS_ReactionWheelsConfig.Value, aocs.ReactionWheelsConfig);
			testCase.verifyEqual(evalin('base', "exist('AOCS_ReactionWheelsConfig','var')"), 0);
		end

		function setupPublishesTypedParameter(testCase)
			preserveBaseParameter(testCase);
			clearBaseParameter();

			[aocs, variables] = setupAocsSimulation('', true);
			published = evalin('base', 'AOCS_ReactionWheelsConfig');

			testCase.verifyClass(published, 'Simulink.Parameter');
			testCase.verifyEqual(published.Value, aocs.ReactionWheelsConfig);
			testCase.verifyEqual(published.Value, variables.AOCS_ReactionWheelsConfig.Value);
		end
	end
end

function assertPayloadMatchesTemplate(testCase, payload, template)
	for index = 1:numel(payload.Wheels)
		fields = fieldnames(payload.Wheels(index));
		for fieldIndex = 1:numel(fields)
			name = fields{fieldIndex};
			testCase.verifyEqual(class(payload.Wheels(index).(name)), ...
				class(template.Wheels(index).(name)));
			testCase.verifySize(payload.Wheels(index).(name), ...
				size(template.Wheels(index).(name)));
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

function preserveBaseParameter(testCase)
	if evalin('base', "exist('AOCS_ReactionWheelsConfig','var')")
		prior = evalin('base', 'AOCS_ReactionWheelsConfig');
		testCase.addTeardown(@() assignin('base', 'AOCS_ReactionWheelsConfig', prior));
	else
		testCase.addTeardown(@() clearBaseParameter());
	end
end

function clearBaseParameter()
	evalin('base', 'clear AOCS_ReactionWheelsConfig');
end

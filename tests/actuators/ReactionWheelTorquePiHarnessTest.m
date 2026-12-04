classdef ReactionWheelTorquePiHarnessTest < matlab.unittest.TestCase
	% Persistent closed-loop PI harness. Slot order Z,X,Y; body order X,Y,Z.
	% Numerical thresholds below are regression budgets, not mission requirements.
	properties (Access = private)
		Root
		Owner
		Harness = 'ReactionWheelTorquePiHarness'
		Variables
	end

	properties (TestParameter)
		SpinSign = {1, -1}
	end

	methods (TestClassSetup)
		function openPersistentHarness(testCase)
			testCase.Root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
			addpath(testCase.Root);
			setupAocsPaths(testCase.Root, true);
			[~, testCase.Variables] = setupAocsSimulation('', false);
			testCase.assertTrue(isfile(fullfile(testCase.Root, 'tests', 'harnesses', ...
				'ReactionWheelTorquePiHarness.slx')));
			load_system(fullfile(testCase.Root, 'models', 'aocs_plant.slx'));
			testCase.Owner = Simulink.ID.getFullName('aocs_plant:6550');
			testCase.addTeardown(@() closeHarnessAndModel(testCase.Owner, testCase.Harness, 'aocs_plant'));
			sltest.harness.open(testCase.Owner, testCase.Harness);
			plantWheels = Simulink.ID.getFullName('aocs_plant:5619');
			testCase.assertEqual(string(get_param(plantWheels, 'ReferencedSubsystem')), "reaction_wheels");
			harnessWheels = find_system(testCase.Harness, 'SearchDepth', 4, 'Name', 'ReactionWheels');
			testCase.assertNumElements(harnessWheels, 1);
			testCase.assertEqual(string(get_param(harnessWheels{1}, 'ReferencedSubsystem')), "reaction_wheels");
		end
	end

	methods (Test)
		function learnedFrictionImprovesNetTrackingForBothSpinDirections(testCase, SpinSign)
			cfg = testCase.nominalConfig(SpinSign * [100, 100, 100]);
			request = repmat(SpinSign * [30, 30, 30] * 1e-6, 2, 1);

			on = testCase.runCase(cfg, [0; 30], request);
			off = testCase.runCase(cfg, [0; 30], request, [0; 0]);
			tailOn = on.dt >= 10;
			tailOff = off.t >= 10;
			onRms = sqrt(mean((on.net(on.t >= 10, :) - on.request(on.t >= 10, :)).^2, 1));
			offRms = sqrt(mean((off.net(tailOff, :) - off.request(tailOff, :)).^2, 1));

			testCase.verifyLessThan(onRms, 0.2 * offRms);
			testCase.verifyGreaterThan(SpinSign * median(on.diag.Z(tailOn, 4)), 0);
			testCase.verifyGreaterThan(SpinSign * median(on.diag.X(tailOn, 4)), 0);
		end

		function compensationRecoversAcrossZeroSpeed(testCase)
			cfg = testCase.nominalConfig([5, -5, 3]);
			request = repmat([-8, 8, -6] * 1e-6, 2, 1);

			on = testCase.runCase(cfg, [0; 20], request);
			off = testCase.runCase(cfg, [0; 20], request, [0; 0]);
			onRms = sqrt(mean((on.net(on.t >= 12, :) - on.request(on.t >= 12, :)).^2, 1));
			offRms = sqrt(mean((off.net(off.t >= 12, :) - off.request(off.t >= 12, :)).^2, 1));

			testCase.verifyLessThan(on.speedAtDiag(end, :) .* [1, -1, 1], zeros(1, 3));
			testCase.verifyLessThan(onRms, 0.2 * offRms);
			fprintf('PI zero-crossing tail RMS [uNm], on: %s; off: %s.\n', ...
				mat2str(1e6 * onRms, 6), mat2str(1e6 * offRms, 6));
		end

		function bodyMotionDoesNotCreateFictitiousFrictionCorrection(testCase)
			cfg = testCase.nominalConfig([80, -60, 40]);
			cfg = setFriction(cfg, false);
			external = [0, 2e-4, -3e-4, 1e-4; 2, -1e-4, 2e-4, -2e-4; ...
				4, 3e-4, -1e-4, 2e-4];

			r = testCase.runCase(cfg, [0; 4], zeros(2, 3), [], [], [], external, ...
				[0.013; -0.021; 0.008]);
			z = r.diag.Z;
			x = r.diag.X;
			y = r.diag.Y;
			fresh = z(:, 8) > 0.5 & r.dt > 0.1;
			expected = [r.speedAtDiag(fresh, 1) + r.omegaAtDiag(fresh, 3), ...
				r.speedAtDiag(fresh, 2) + r.omegaAtDiag(fresh, 1), ...
				r.speedAtDiag(fresh, 3) + r.omegaAtDiag(fresh, 2)];

			testCase.verifyEqual([z(fresh, 1), x(fresh, 1), y(fresh, 1)], expected, AbsTol=1e-8);
			testCase.verifyLessThan(max(abs([z(r.dt > 0.5, 4); x(r.dt > 0.5, 4); ...
				y(r.dt > 0.5, 4)]), [], 'all'), 1e-10);
		end

		function staleTelemetryBypassesAndRecoveryIsBumpless(testCase)
			cfg = testCase.nominalConfig([100, 100, 100]);
			receive = [0, 1, 1, 1; 8, 0, 0, 0; 10, 1, 1, 1];
			request = repmat([30, 30, 30] * 1e-6, 2, 1);

			r = testCase.runCase(cfg, [0; 12], request, [], receive);
			stale = r.dt >= 8.5 & r.dt < 10;
			recovered = find(r.dt >= 10 & r.diag.Z(:, 8) > 0.5, 1);

			testCase.verifyTrue(any(stale));
			testCase.verifyEqual(r.diag.Z(stale, 6), zeros(nnz(stale), 1));
			testCase.verifyEqual(r.commandAtDiag(stale, :), r.requestAtDiag(stale, :), AbsTol=1e-10);
			testCase.verifyNotEmpty(recovered);
			testCase.verifyEqual(r.diag.Z(recovered, 4), 0, AbsTol=1e-10);
		end

		function shortReceiptGapHoldsCorrectionAndIntegral(testCase)
			cfg = testCase.nominalConfig([100, 100, 100]);
			receive = [0, 1, 1, 1; 8, 0, 0, 0; 8.2, 1, 1, 1];

			r = testCase.runCase(cfg, [0; 10], repmat([30, 30, 30] * 1e-6, 2, 1), [], receive);
			gap = r.dt >= 8.05 & r.dt < 8.2;
			z = r.diag.Z;

			testCase.verifyTrue(any(gap));
			testCase.verifyEqual(z(gap, 5), repmat(z(find(gap, 1) - 1, 5), nnz(gap), 1), AbsTol=1e-10);
			testCase.verifyEqual(z(gap, 4), repmat(z(find(gap, 1), 4), nnz(gap), 1), AbsTol=1e-10);
			testCase.verifyEqual(z(gap, 8), zeros(nnz(gap), 1));
		end

		function saturationPreventsWindupAndRecovers(testCase)
			cfg = testCase.nominalConfig([100, 100, 100]);
			request = [0, 500e-6, -500e-6, 500e-6; 4, 0, 0, 0];
			limits = [cfg.Wheels.max_torque_Nm];

			r = testCase.runCase(cfg, [0; 12], request);
			integrals = [r.diag.Z(:, 5), r.diag.X(:, 5), r.diag.Y(:, 5)];
			tail = r.t >= 10;

			testCase.verifyLessThanOrEqual(max(abs(r.command), [], 1), limits + 1e-10);
			testCase.verifyLessThanOrEqual(max(abs(integrals), [], 'all'), 57.5e-6 + 1e-10);
			testCase.verifyTrue(all(isfinite(r.net), 'all'));
			testCase.verifyLessThan(sqrt(mean(r.net(tail, :).^2, 1)), [20, 20, 20] * 1e-6);
		end

		function speedGuardBlocksOutwardTorqueButPermitsBraking(testCase, SpinSign)
			cfg = testCase.nominalConfig(SpinSign * [1, 1, 1]);
			cfg = setNearSpeedGuard(cfg, SpinSign);
			request = [0, SpinSign * [100, 100, 100] * 1e-6; ...
				0.8, -SpinSign * [100, 100, 100] * 1e-6];

			r = testCase.runCase(cfg, [0; 1.5], request);
			outward = r.dt > 0.2 & r.dt < 0.8;
			braking = r.dt > 1.0;

			testCase.verifyLessThanOrEqual(max(SpinSign * r.commandAtDiag(outward, :), [], 'all'), 1e-8);
			testCase.verifyTrue(any(r.diag.Z(outward, 7) > 0.5));
			testCase.verifyLessThan(median(SpinSign * r.commandAtDiag(braking, :), 1), zeros(1, 3));
		end
	end

	methods (Access = private)
		function cfg = nominalConfig(testCase, initialSpeed)
			cfg = testCase.Variables.AOCS_ReactionWheelsConfig.Value;
			for k = 1:3
				cfg.Wheels(k).misalignment_rotvec_B_rad = zeros(3, 1);
				cfg.Wheels(k).initial_speed_rad_s = initialSpeed(k);
			end
		end

		function r = runCase(testCase, cfg, times, request, enable, receive, drive, external, omega0)
			if nargin < 5 || isempty(enable), enable = [0, 1]; end
			if nargin < 6 || isempty(receive), receive = [0, 1, 1, 1]; end
			if nargin < 7 || isempty(drive), drive = [0, 1, 1, 1]; end
			if nargin < 8 || isempty(external), external = [0, 0, 0, 0]; end
			if nargin < 9 || isempty(omega0), omega0 = zeros(3, 1); end
			variables = testCase.Variables;
			variables.AOCS_ReactionWheelsConfig = Simulink.Parameter(cfg);
			variables.AOCS_ReactionWheelsConfig.DataType = 'Bus: ReactionWheelsConfigBus';
			plant = variables.AOCS_Config.Value;
			plant.I_B = diag([0.012, 0.014, 0.004]);
			plant.M_ext_B = zeros(3, 1);
			variables.AOCS_Config = Simulink.Parameter(plant);
			variables.AOCS_Config.DataType = 'Bus: ConfigBus';
			input = Simulink.SimulationInput(testCase.Harness);
			names = fieldnames(variables);
			for k = 1:numel(names)
				input = input.setVariable(names{k}, variables.(names{k}));
			end
			input = input.setVariable('PIHarness_Request', timedRows(request, times(end), 3), Workspace=testCase.Harness);
			input = input.setVariable('PIHarness_Enable', timedRows(enable, times(end), 1), Workspace=testCase.Harness);
			input = input.setVariable('PIHarness_Receive', timedRows(receive, times(end), 3), Workspace=testCase.Harness);
			input = input.setVariable('PIHarness_Drive', timedRows(drive, times(end), 3), Workspace=testCase.Harness);
			input = input.setVariable('PIHarness_External', timedRows(external, times(end), 3), Workspace=testCase.Harness);
			input = input.setVariable('PIHarness_Omega0', omega0, Workspace=testCase.Harness);
			input = input.setModelParameter('StopTime', num2str(times(end)), ...
				'SolverType', 'Variable-step', 'Solver', 'ode45', 'MaxStep', '0.005', ...
				'RelTol', '1e-8', 'AbsTol', '1e-10');

			out = sim(input);
			state = unwrap(out.get('pi_harness_state'));
			command = unwrap(out.get('pi_harness_command'));
			omega = unwrap(out.get('pi_harness_omega'));
			[r.dt, r.diag.Z] = signalRows(out.get('rw_pi_Z'), 8);
			[~, r.diag.X] = signalRows(out.get('rw_pi_X'), 8);
			[~, r.diag.Y] = signalRows(out.get('rw_pi_Y'), 8);
			r.t = state.Wheel_Z.speed_rad_s.Time(:);
			r.net = [sample(state.Wheel_Z.net_rotor_torque_Nm, r.t), ...
				sample(state.Wheel_X.net_rotor_torque_Nm, r.t), ...
				sample(state.Wheel_Y.net_rotor_torque_Nm, r.t)];
			r.request = sample(out.get('pi_harness_requested'), r.t);
			r.command = [sample(command.Wheel_Z.motor_torque_cmd_Nm, r.t), ...
				sample(command.Wheel_X.motor_torque_cmd_Nm, r.t), ...
				sample(command.Wheel_Y.motor_torque_cmd_Nm, r.t)];
			r.commandAtDiag = sampleRows(r.t, r.command, r.dt, 'previous');
			r.requestAtDiag = sampleRows(r.t, r.request, r.dt, 'previous');
			r.speedAtDiag = [sample(state.Wheel_Z.speed_rad_s, r.dt, 'linear'), ...
				sample(state.Wheel_X.speed_rad_s, r.dt, 'linear'), ...
				sample(state.Wheel_Y.speed_rad_s, r.dt, 'linear')];
			r.omegaAtDiag = sample(omega, r.dt, 'linear');
		end
	end
end

function cfg = setNearSpeedGuard(cfg, signOfSpin)
	for k = 1:3
		cfg.Wheels(k).initial_speed_rad_s = signOfSpin * 0.99 * cfg.Wheels(k).max_speed_rad_s;
	end
end

function rows = timedRows(values, finalTime, width)
	if size(values, 2) == width + 1
		rows = values;
	elseif size(values, 2) == width
		if size(values, 1) == 1
			rows = [0, values; finalTime, values];
		else
			rows = [linspace(0, finalTime, size(values, 1)).', values];
		end
	else
		error('AOCS:Tests:BadHarnessInput', 'Expected %d value columns or timestamp plus values.', width);
	end
end

function cfg = setFriction(cfg, enabled)
	for k = 1:3
		cfg.Wheels(k).friction_enabled = enabled;
	end
end

function value = unwrap(value)
	if isa(value, 'Simulink.SimulationData.Signal'), value = value.Values; end
end

function [time, data] = signalRows(signal, width)
	signal = unwrap(signal);
	time = signal.Time(:);
	data = loggedSignalMatrix(signal.Data, width, signal.Name);
	[time, index] = unique(time, 'last');
	data = data(index, :);
end

function data = sample(signal, time, method)
	if nargin < 3, method = 'previous'; end
	signal = unwrap(signal);
	[t, x] = signalRows(signal, numel(signal.Data) / numel(signal.Time));
	data = sampleRows(t, x, time, method);
end

function data = sampleRows(time, values, target, method)
	[time, index] = unique(time(:), 'last');
	values = values(index, :);
	if numel(time) == 1
		data = repmat(values, numel(target), 1);
	else
		data = interp1(time, values, target(:), method, 'extrap');
	end
end

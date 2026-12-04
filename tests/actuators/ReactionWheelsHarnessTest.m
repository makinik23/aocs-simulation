classdef ReactionWheelsHarnessTest < matlab.unittest.TestCase
	% Persistent physical-plant tests; run with runtests("tests/actuators").
	% B is body-fixed; rates are rad/s and torques N*m. I_B includes locked
	% rotors. Configuration/command slots are Z, X, Y; body vectors are X,Y,Z.

	properties (Access = private)
		Root
		Owner
		Harness = 'ReactionWheelsHarness'
		Variables
	end

	properties (TestParameter)
		Slot = {1, 2, 3}
	end

	methods (TestClassSetup)
		function openPersistentHarness(testCase)
			testCase.Root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
			addpath(testCase.Root);
			setupAocsPaths(testCase.Root, true);
			[~, testCase.Variables] = setupAocsSimulation('', false);
			testCase.assertTrue(isfile(fullfile(testCase.Root, 'tests', 'harnesses', ...
				'ReactionWheelsHarness.slx')));
			load_system(fullfile(testCase.Root, 'models', 'reaction_wheels.slx'));
			testCase.Owner = 'reaction_wheels';
			testCase.addTeardown(@() closeHarnessAndModel(testCase.Owner, testCase.Harness, 'reaction_wheels'));

			sltest.harness.open(testCase.Owner, testCase.Harness);
			cut = find_system(testCase.Harness, 'SearchDepth', 1, 'Name', 'ReactionWheels');
			testCase.assertNumElements(cut, 1);
			testCase.assertEqual(string(get_param(cut{1}, 'ReferencedSubsystem')), "reaction_wheels");
		end
	end

	methods (Test)
		function axisSignAndMotorLagMatchAnalyticSolution(testCase, Slot)
			[cfg, inertia] = testCase.idealConfig();
			command = zeros(1, 3);
			levels = [40, -70, 110] * 1e-6;
			command(Slot) = levels(Slot);

			r = testCase.runCase(cfg, inertia, [0; 1.2], [command; command]);
			wheel = cfg.Wheels(Slot);
			elapsed = r.t; % No transport-delay block is implemented in the current RW plant.
			motor = command(Slot) * (1 - exp(-elapsed / wheel.time_constant_s));
			impulse = command(Slot) * (elapsed - wheel.time_constant_s * ...
				(1 - exp(-elapsed / wheel.time_constant_s)));
			axis = find(wheel.nominal_axis_B);
			bodyRate = -impulse / (inertia(axis, axis) - wheel.spin_inertia_kg_m2);
			rotorRate = impulse / wheel.spin_inertia_kg_m2 - bodyRate;

			testCase.verifyEqual(r.motor(:, Slot), motor, AbsTol=2e-10);
			testCase.verifyEqual(r.omega(:, axis), bodyRate, AbsTol=2e-8);
			testCase.verifyEqual(r.speed(:, Slot), rotorRate, AbsTol=2e-5);
			others = setdiff(1:3, Slot);
			testCase.verifyEqual(r.speed(:, others), zeros(numel(r.t), 2), AbsTol=1e-10);
			testCase.verifyEqual(r.omega(:, setdiff(1:3, axis)), zeros(numel(r.t), 2), AbsTol=1e-10);
			testCase.verifyFalse(any(r.torqueLimited, 'all'));
		end

		function distinctCommandsPreserveBusOrderAndCoupledBalances(testCase)
			cfg = testCase.Variables.AOCS_ReactionWheelsConfig.Value;
			initialSpeed = [70, -40, 25];
			for k = 1:3
				cfg.Wheels(k).friction_enabled = false;
				cfg.Wheels(k).initial_speed_rad_s = initialSpeed(k);
			end
			inertia = diag([0.012, 0.014, 0.004]);
			command = [40, -70, 110] * 1e-6;
			external = [2, -3, 1] * 1e-6;

			r = testCase.runCase(cfg, inertia, [0; 1; 2], ...
				[command; -command; zeros(1, 3)], [0.013; -0.021; 0.008], ...
				true(3, 3), repmat(external, 3, 1));

			testCase.verifyEqual(r.motor(find(r.t >= 0.4, 1), :), command, AbsTol=2e-10);
			testCase.verifyBalances(r, cfg, inertia, external);
		end

		function passiveFrictionDissipatesEnergyAndConservesMomentum(testCase)
			cfg = testCase.Variables.AOCS_ReactionWheelsConfig.Value;
			initialSpeed = [5, -4, 2];
			for k = 1:3
				cfg.Wheels(k).initial_speed_rad_s = initialSpeed(k);
				cfg.Wheels(k).friction_enabled = true;
			end
			inertia = diag([0.012, 0.014, 0.004]);

			r = testCase.runCase(cfg, inertia, [0; 4], zeros(2, 3), ...
				[0.013; -0.021; 0.008], false(2, 3));
			[~, energy] = physicalQuantities(r, cfg, inertia);
			lossPower = sum(r.speed .* r.friction, 2);

			testCase.verifyGreaterThanOrEqual(min(lossPower), -1e-14);
			testCase.verifyLessThan(energy(end), energy(1) - 1e-6);
			testCase.verifyLessThanOrEqual(max(diff(energy)), 1e-11);
			testCase.verifyEqual(r.motor, zeros(size(r.motor)), AbsTol=1e-14);
			testCase.verifyBalances(r, cfg, inertia, zeros(1, 3));
		end

		function positiveAndNegativeTorqueSaturateWithFlags(testCase)
			[cfg, inertia] = testCase.idealConfig();
			command = [500, -600, 700] * 1e-6;

			r = testCase.runCase(cfg, inertia, [0; 0.5; 1], [command; -command; -command]);
			upper = [cfg.Wheels.max_torque_Nm];
			lower = [cfg.Wheels.min_torque_Nm];

			testCase.verifyLessThanOrEqual(max(r.motor, [], 1), upper + 1e-10);
			testCase.verifyGreaterThanOrEqual(min(r.motor, [], 1), lower - 1e-10);
			testCase.verifyEqual(r.motor(find(r.t >= 0.4, 1), :), ...
				[upper(1), lower(2), upper(3)], AbsTol=2e-10);
			testCase.verifyEqual(r.motor(end, :), ...
				[lower(1), upper(2), lower(3)], AbsTol=2e-10);
			testCase.verifyTrue(all(r.torqueLimited(r.t >= 0.2, :), 'all'));
		end

		function speedGovernorAllowsBrakingAndReversal(testCase)
			[cfg, inertia] = testCase.idealConfig();
			initialSpeed = [11.8, -11.8, 11.8];
			for k = 1:3
				cfg.Wheels(k).min_speed_rad_s = -12;
				cfg.Wheels(k).max_speed_rad_s = 12;
				cfg.Wheels(k).initial_speed_rad_s = initialSpeed(k);
			end
			outward = [200, -200, 200] * 1e-6;

			r = testCase.runCase(cfg, inertia, [0; 0.5; 1.5], [outward; -outward; -outward]);

			numericalSpeedTol = 1e-7; % rad/s; distinct from the governor's strict diagnostic.
			testCase.verifyLessThanOrEqual(max(r.speed, [], 1), 12 + numericalSpeedTol);
			testCase.verifyGreaterThanOrEqual(min(r.speed, [], 1), -12 - numericalSpeedTol);
			testCase.verifyTrue(any(r.speedLimited(r.t < 0.5, :), 'all'));
			testCase.verifyLessThan(r.speed(end, [1, 3]), [0, 0]);
			testCase.verifyGreaterThan(r.speed(end, 2), 0);
			% The strict governor can report ~1e-10 rad/s boundary roundoff.
			% Require a valid envelope away from that numerical boundary layer.
			testCase.verifyFalse(any(logical(r.infeasible) & ...
				(abs(r.speed) < 12 - numericalSpeedTol), 'all'));
		end

		function outsideSpeedEnvelopeRaisesInfeasibleFlag(testCase)
			[cfg, inertia] = testCase.idealConfig();
			cfg.Wheels(1).initial_speed_rad_s = cfg.Wheels(1).max_speed_rad_s + 1;

			r = testCase.runCase(cfg, inertia, [0; 0.05], zeros(2, 3));

			testCase.verifyTrue(logical(r.infeasible(1, 1)));
			testCase.verifyEqual(r.speed(1, 1), cfg.Wheels(1).initial_speed_rad_s, AbsTol=1e-10);
			testCase.verifyTrue(all(isfinite(r.speed), 'all'));
		end

		function disableDecaysMotorButLeavesFrictionActive(testCase)
			cfg = testCase.Variables.AOCS_ReactionWheelsConfig.Value;
			for k = 1:3
				cfg.Wheels(k).initial_speed_rad_s = 20;
			end
			inertia = diag([0.012, 0.014, 0.004]);

			r = testCase.runCase(cfg, inertia, [0; 0.4; 1], ...
				repmat([40, 70, 110] * 1e-6, 3, 1), zeros(3, 1), ...
				[true(1, 3); false(2, 3)]);

			testCase.verifyGreaterThan(r.motor(find(r.t >= 0.401, 1), :), zeros(1, 3));
			testCase.verifyEqual(r.motor(end, :), zeros(1, 3), AbsTol=1e-10);
			testCase.verifyGreaterThan(r.friction(end, :), zeros(1, 3));
			testCase.verifyFalse(any(r.driveEnabled(r.t > 0.5, :), 'all'));
			testCase.verifyBalances(r, cfg, inertia, zeros(1, 3));
		end

		function telemetryContainsSampledEncoderSpeeds(testCase)
			[cfg, inertia] = testCase.idealConfig();

			r = testCase.runCase(cfg, inertia, [0; 0.5], repmat([40, -70, 110] * 1e-6, 2, 1));
			names = {'Wheel_Z', 'Wheel_X', 'Wheel_Y'};
			period = testCase.Variables.AOCS_GNCConfig.Value.sample_time_s;
			for k = 1:3
				measurement = r.measurement.(names{k});
				stamp = measurement.sample_time_s.Data(:);
				expected = interp1(r.t, r.speed(:, k), stamp, 'linear');

				testCase.verifyTrue(all(measurement.valid.Data(:)));
				testCase.verifyEqual(stamp / period, round(stamp / period), AbsTol=1e-10);
				testCase.verifyEqual(measurement.speed_rad_s.Data(:), expected, AbsTol=1e-5);
			end
		end
	end

	methods (Access = private)
		function [cfg, inertia] = idealConfig(testCase)
			cfg = testCase.Variables.AOCS_ReactionWheelsConfig.Value;
			for k = 1:3
				cfg.Wheels(k).misalignment_rotvec_B_rad = zeros(3, 1);
				cfg.Wheels(k).initial_speed_rad_s = 0;
				cfg.Wheels(k).friction_enabled = false;
				cfg.Wheels(k).torque_scale_factor = 1;
				cfg.Wheels(k).torque_offset_Nm = 0;
			end
			inertia = diag([0.012, 0.014, 0.004]);
		end

		function r = runCase(testCase, cfg, inertia, times, command, omega0, enabled, external)
			if nargin < 6, omega0 = zeros(3, 1); end
			if nargin < 7, enabled = true(numel(times), 3); end
			if nargin < 8, external = zeros(numel(times), 3); end
			dataset = Simulink.SimulationData.Dataset;
			dataset = addHarnessInput(dataset, 'TorqueCommand_ZXY_Nm', command, times);
			dataset = addHarnessInput(dataset, 'DriveEnabled_ZXY', enabled, times);
			dataset = addHarnessInput(dataset, 'ExternalTorque_B_Nm', external, times);
			variables = testCase.Variables;
			variables.AOCS_ReactionWheelsConfig = Simulink.Parameter(cfg);
			variables.AOCS_ReactionWheelsConfig.DataType = 'Bus: ReactionWheelsConfigBus';
			plantConfig = variables.AOCS_Config.Value;
			plantConfig.I_B = inertia;
			plantConfig.M_ext_B = zeros(3, 1);
			variables.AOCS_Config = Simulink.Parameter(plantConfig);
			variables.AOCS_Config.DataType = 'Bus: ConfigBus';
			input = Simulink.SimulationInput(testCase.Harness).setExternalInput(dataset);
			names = fieldnames(variables);
			for k = 1:numel(names)
				input = input.setVariable(names{k}, variables.(names{k}));
			end
			input = input.setVariable('RW_HarnessOmega0', omega0, Workspace=testCase.Harness);
			input = input.setModelParameter('StopTime', num2str(times(end)), ...
				'SolverType', 'Variable-step', 'Solver', 'ode45', 'MaxStep', '0.00025', ...
				'RelTol', '1e-8', 'AbsTol', '1e-10', 'SaveOutput', 'on', ...
				'OutputSaveName', 'yout', 'SaveFormat', 'Dataset');

			output = sim(input);

			state = output.logsout.get('rw_state').Values;
			r.t = state.Wheel_Z.speed_rad_s.Time(:);
			r.omega = harnessOutputRows(output, 'Omega_BI_B_rad_s', 3, r.t);
			r.torque = harnessOutputRows(output, 'BodyTorque_B_Nm', 3, r.t);
			r.measurement = busOutput(output, 'Measurement');
			fields = {'speed_rad_s', 'motor_torque_Nm', 'friction_torque_Nm', ...
				'net_rotor_torque_Nm', 'torque_limited', 'drive_enabled'};
			keys = {'speed', 'motor', 'friction', 'net', 'torqueLimited', 'driveEnabled'};
			wheels = {'Wheel_Z', 'Wheel_X', 'Wheel_Y'};
			for f = 1:numel(fields)
				for k = 1:3
					method = 'linear';
					if f >= 5, method = 'previous'; end
					r.(keys{f})(:, k) = sampleRows(state.(wheels{k}).(fields{f}), r.t, 1, method);
				end
			end
			r.speedLimited = sampleRows(state.speed_limited, r.t, 3, 'previous');
			r.infeasible = sampleRows(state.speed_limit_infeasible, r.t, 3, 'previous');
		end

		function verifyBalances(testCase, r, cfg, inertia, external)
			[momentum, energy, axes, spinInertia] = physicalQuantities(r, cfg, inertia);
			transport = cross(r.omega, momentum, 2);
			momentumResidual = momentum - momentum(1, :) + ...
				cumtrapz(r.t, transport - external);
			rotorResidual = (r.speed - r.speed(1, :) + ...
				(r.omega - r.omega(1, :)) * axes) .* spinInertia - cumtrapz(r.t, r.net);
			power = sum(r.omega .* external, 2) + sum(r.speed .* r.net, 2);
			energyResidual = energy - energy(1) - cumtrapz(r.t, power);

			% Numerical budgets for ode45 (0.25 ms maximum step) plus trapezoidal
			% quadrature across 20 ms motor transients; not mission requirements.
			% Step refinement 1/0.5/0.25 ms gave energy residuals
			% 1.07e-7/2.65e-8/6.63e-9 J in the coupled driven case.
			testCase.verifyLessThan(max(abs(momentumResidual), [], 'all'), 2e-9);
			testCase.verifyLessThan(max(abs(rotorResidual), [], 'all'), 2e-9);
			testCase.verifyLessThan(max(abs(energyResidual)), 2e-8);
		end
	end
end

function values = busOutput(output, name)
	% Match the root port path when Simulink uses the upstream signal name.
	for k = 1:output.yout.numElements
		element = output.yout{k};
		if string(element.Name) == name || ...
			endsWith(string(element.BlockPath.getBlock(1)), "/" + name)
			values = element.Values;
			return;
		end
	end
	error('AOCS:Tests:MissingHarnessOutput', 'Missing harness output %s.', name);
end

function [momentum, energy, axes, spinInertia] = physicalQuantities(r, cfg, inertia)
	% Rodrigues rotation independently reconstructs actual mounting axes.
	axes = zeros(3);
	for k = 1:3
		delta = cfg.Wheels(k).misalignment_rotvec_B_rad;
		skew = [0, -delta(3), delta(2); delta(3), 0, -delta(1); -delta(2), delta(1), 0];
		axis = expm(skew) * cfg.Wheels(k).nominal_axis_B;
		axes(:, k) = axis / norm(axis);
	end
	spinInertia = [cfg.Wheels.spin_inertia_kg_m2];
	wheelMomentum = (r.speed .* spinInertia) * axes.';
	momentum = r.omega * inertia.' + wheelMomentum;
	energy = 0.5 * sum((r.omega * inertia) .* r.omega, 2) + ...
		sum(r.omega .* wheelMomentum, 2) + 0.5 * sum(r.speed.^2 .* spinInertia, 2);
end

function values = sampleRows(signal, time, width, method)
	data = loggedSignalMatrix(signal.Data, width, signal.Name);
	[uniqueTime, index] = unique(signal.Time(:), 'last');
	if numel(uniqueTime) == 1
		values = repmat(data(index, :), numel(time), 1);
	else
		values = interp1(uniqueTime, double(data(index, :)), time, method, 'extrap');
	end
end

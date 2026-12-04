classdef PlantReadinessTest < matlab.unittest.TestCase
	methods (TestClassSetup)
		function paths(testCase)
			root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
			addpath(root);
			setupAocsPaths(root,true);
			requireDtm2020Native();
			testCase.addTeardown(@() closeLoadedSystem('aocs_plant'));
		end
	end

	methods (Test)
		function scopedRunRecordsEvidenceAndBalancesTorqueFreeMotion(testCase)
			original = setupAocsSimulation();
			load_system(original.Model.File);
			stopTime = get_param(original.Model.Name, 'StopTime');
			file = string(tempname) + '.json';
			testCase.addTeardown(@() delete(file));
			payload = struct('extends', fullfile(projectRoot(), 'config', ...
				'scenarios', 'no_disturbance_torques.json'), ...
				'simulation', struct('stop_time_s', 2), ...
				'results', struct('file', 'readiness_torque_free.mat'));
			writeAocsJson(file,payload);
			[out, config, directory] = run_aocs_simulation(file);

			testCase.verifyEqual(config.Sim.StopTime_s, 2);
			testCase.verifyEqual(evalin('base','AOCS'), original);
			testCase.verifyEqual(get_param(original.Model.Name,'StopTime'),stopTime);
			testCase.verifyTrue(isfile(fullfile(directory,'simulation.mat')));

			metadata = jsondecode(fileread(fullfile(directory,'metadata.json')));

			testCase.verifyEqual(string(metadata.Status),"completed");
			testCase.verifyNotEmpty(metadata.SourceSHA256);

			diagnostics = validate_aocs_results(fullfile(directory,'simulation.mat'));
			state = extractAocsState(out);
			invariants = computeLoggedAocsInvariants(out, config, state);
			speed = out.logsout.get('rw_speed_rad_s').Values;
			netTorque = out.logsout.get('rw_net_rotor_torque_Nm').Values;
			time_s = double(netTorque.Time(:));
			rotorSpeed = interp1(double(speed.Time(:)), ...
				loggedSignalMatrix(speed.Data, 3, 'rw_speed_rad_s'), time_s, 'linear');
			rotorTorque = loggedSignalMatrix(netTorque.Data, 3, 'rw_net_rotor_torque_Nm');
			% No external work: dE/dt = Omega'*(motor torque - friction).
			% I_B includes locked rotors; invariants already include the cross term.
			work_J = cumtrapz(time_s, sum(rotorSpeed .* rotorTorque, 2));
			workAtBodyTimes_J = interp1(time_s, work_J, invariants.Time, 'linear');
			balanceResidual_J = invariants.E_rot - invariants.E_rot(1) - workAtBodyTimes_J;

			testCase.verifyTrue(diagnostics.TorqueFree);
			testCase.verifyTrue(all(isfinite(balanceResidual_J)));
			testCase.verifyLessThan(max(abs(balanceResidual_J)), ...
				config.Numerics.MaxAllowedEnergyDrift);
			testCase.verifyTrue(diagnostics.MomentumConserved);
		end
	end
end

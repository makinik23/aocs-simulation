classdef QuaternionPdControllerTest < matlab.unittest.TestCase
	% Tests the actual block controller against rigid-body error dynamics.

	methods (Test, TestTags = ["Integration", "FullPlant"])
		function compensatedErrorDynamicsAndEquilibrium(testCase)
			setupAocsPaths([],true);
			[aocs,variables] = setupAocsSimulation('',false);
			load_system(aocs.Model.File);
			h = 'quaternion_pd_block_test';
			new_system(h);
			cleanup = onCleanup(@() close_system(h,0)); %#ok<NASGU>

			set_param(h,'Solver','FixedStepDiscrete','FixedStep','0.1','StopTime','0.1');
			add_block([char(aocs.Model.Name) '/GNC/Attitude Control/PD/Controller'],[h '/Controller']);

			names = {'qe','ew','wr','estimate','ar'};
			for k=1:5
				block=[h '/' names{k}];

				add_block('simulink/Sources/Constant',block,'Value',names{k},'VectorParams1D','off');

				if k==4, set_param(block,'OutDataTypeStr','Bus: AttitudeEstimateBus'); end

				add_line(h,[names{k} '/1'],sprintf('Controller/%d',k));
			end
			add_block('simulink/Sinks/To Workspace',[h '/Torque'], ...
				'VariableName','tau','SaveFormat','Timeseries');
			add_line(h,'Controller/1','Torque/1');

			J=aocs.Spacecraft.I_B;
			for k=1:3
				estimate=Simulink.Bus.createMATLABStruct('AttitudeEstimateBus');
				if k==1
					qe=[1;0;0;0];
					wr=zeros(3,1);
					ar=zeros(3,1);
					ew=zeros(3,1);
				elseif k==2
					qe=[1;0;0;0];
					wr=[.01;-.03;.02];
					ar=[.001;-.002;.003];
					ew=zeros(3,1);
				else
					qe=angle2quat(.7,-.4,.9)';
					wr=[.01;-.03;.02];
					ar=[.001;-.002;.003];
					ew=[.02;.03;-.04];
				end
				C=quat2dcm(qe');
				w=ew+C*wr;
				estimate.omega_BI_B_rad_s=w;
				input=Simulink.SimulationInput(h);
				fields=fieldnames(variables);
				for j=1:numel(fields), input=input.setVariable(fields{j},variables.(fields{j})); end
				values={qe,ew,wr,estimate,ar};
				for j=1:5, input=input.setVariable(names{j},values{j}); end

				output=sim(input);

				ts=output.tau;
				tau=reshape(getdatasamples(ts,numel(ts.Time)),3,1);

				% Euler's plant dynamics and the rotating-reference transport law.
				wdot=J\(tau-cross(w,J*w));
				errorDerivative=wdot+cross(ew,C*wr)-C*ar;
				expected=-2*aocs.Control.Kp_s2*qe(2:4)-aocs.Control.Kd_s*ew;

				testCase.verifyEqual(errorDerivative,expected,'AbsTol',1e-12);

				if k==1, testCase.verifyEqual(tau,zeros(3,1),'AbsTol',1e-14); end
			end
		end

		function controllerIsOptInAndRejectsInvalidGain(testCase)
			root=setupAocsPaths([],true);
			aocs=loadAocsSimulationConfig('',root);

			testCase.verifyFalse(aocs.Control.Enabled);

			raw=aocs.Raw;
			raw.gnc.attitude_control.kp_s2=-1;
			file=[tempname '.json'];
			cleanup=onCleanup(@() delete(file)); %#ok<NASGU>
			writeAocsJson(file,raw);

			testCase.verifyError(@() loadAocsSimulationConfig(file,root),'AOCS:Config:InvalidField');
		end

		function controllerGatingUsesHealthAndReference(testCase)
			setupAocsPaths([],true);
			[aocs,variables] = setupAocsSimulation('',false);
			load_system(aocs.Model.File);
			h='quaternion_pd_gating_test';
			new_system(h);
			cleanup=onCleanup(@() close_system(h,0)); %#ok<NASGU>
			set_param(h,'Solver','FixedStepDiscrete','FixedStep','0.1','StopTime','0.1');
			add_block([char(aocs.Model.Name) '/GNC/Attitude Control'],[h '/Control']);
			plantWorkspace=get_param(char(aocs.Model.Name),'ModelWorkspace');
			observerCfg=getVariable(plantWorkspace,'ObserverCfg');
			observerCfg.Enabled=false;
			add_block('simulink/Ports & Subsystems/Function-Call Generator',[h '/Tick'],'sample_time','0.1');
			add_line(h,'Tick/1','Control/Trigger');
			names={'health','estimate','reference','qref','wref','aref'};
			inputNames={'AttitudeHealth','AttitudeEstimate','ReferenceVectors', ...
				'QuaternionReference','OmegaReference','AlphaReference'};
			busTypes={'AttitudeHealthBus','AttitudeEstimateBus','ReferenceVectorBus'};
			for k=1:numel(names)
				block=[h '/' names{k}];
				add_block('simulink/Sources/Constant',block,'Value',names{k},'VectorParams1D','off');
				if k<=3, set_param(block,'OutDataTypeStr',['Bus: ' busTypes{k}]); end
				port=get_param([h '/Control/' inputNames{k}],'Port');
				add_line(h,[names{k} '/1'],['Control/' port]);
			end
			add_block('simulink/Sinks/To Workspace',[h '/Torque'], ...
				'VariableName','tau','SaveFormat','Timeseries');
			add_line(h,'Control/1','Torque/1');
			estimate=Simulink.Bus.createMATLABStruct('AttitudeEstimateBus');
			estimate.q_BI=[cosd(5);sind(5);0;0];
			estimate.omega_BI_B_rad_s=zeros(3,1);
			health=Simulink.Bus.createMATLABStruct('AttitudeHealthBus');
			reference=Simulink.Bus.createMATLABStruct('ReferenceVectorBus');
			variables.AOCS=aocs;
			values={health,estimate,reference,[1;0;0;0],zeros(3,1),zeros(3,1)};
			for k=1:4
				variables.AOCS.Control.Enabled=k~=2;
				health.control_usable=k~=3;
				reference.valid=double(k~=4);
				values{1}=health;
				values{3}=reference;
				input=Simulink.SimulationInput(h);
				fields=fieldnames(variables);
				for j=1:numel(fields), input=input.setVariable(fields{j},variables.(fields{j})); end
				input=input.setVariable('ObserverCfg',observerCfg);
				for j=1:numel(names), input=input.setVariable(names{j},values{j}); end

				output=sim(input);

				ts=output.tau;
				actual=reshape(getdatasamples(ts,numel(ts.Time)),3,1);
				expected=zeros(3,1);
				if k==1
					expected=-aocs.Spacecraft.I_B*aocs.Control.Kp_s2*(2*estimate.q_BI(2:4));
				end

				testCase.verifyEqual(actual,expected,'AbsTol',1e-13);
			end
		end
	end
end

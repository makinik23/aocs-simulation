function summary = run_rw_pi_frequency_case(caseName, campaignDirectory)
    %RUN_RW_PI_FREQUENCY_CASE Measure one resumable RW PI experiment.
    %   Runs aocs_plant without saving any model or changing solver settings.
    %   Gain variants use a recorded, process-local configuration factory.
    %   Each completed injection is saved before diagnostic postprocessing.
    %   Time is in s, torque in N m, and angular speed in rad/s.

    root = setupAocsPaths();
    if nargin < 2
        campaignDirectory = fullfile(root, 'results', 'analysis', 'rw_pi_campaign_20261202');
    end
    caseName = char(caseName);
    folder = fullfile(campaignDirectory, caseName);
    if ~isfolder(folder)
        mkdir(folder);
    end
    diary(fullfile(folder, 'console.log'));
    diaryCleanup = onCleanup(@() diary('off'));
    mdl = 'aocs_plant';
    assert(~bdIsLoaded(mdl), 'Run each case in a fresh MATLAB process.');
    modelCleanup = onCleanup(@() closeModels(mdl));
    settings = caseSettings(caseName);

    %% Protect production sources and isolate compilation artifacts

    sourcePaths = {'models/aocs_plant.slx', 'models/reaction_wheels.slx', ...
        'src/gnc/control/reactionWheelTorquePiStep.m', ...
        'src/gnc/control/defaultReactionWheelTorquePiConfig.m', ...
        'src/actuators/computeReactionWheelCoupling.m', ...
        'src/actuators/computeReactionWheelFriction.m', ...
        'src/actuators/reactionWheelAxes.m', ...
        'src/actuators/limitReactionWheelReferences.m', ...
        'config/simulation.json', 'config/reaction_wheels.json'};
    sourceHashes = sourceHash(root, sourcePaths);
    Simulink.fileGenControl('set', 'CacheFolder', fullfile(folder, 'cache'), ...
        'CodeGenFolder', fullfile(folder, 'codegen'), 'createDir', true);

    %% Apply only experiment configuration and a private gain override

    [AOCS, raw] = prepareCase(root, folder, settings);

    % Keep the returned path guard alive until all acquisition jobs finish.
    [piConfig, factoryPath, pathCleanup] = installGainOverride(root, folder, settings); %#ok<ASGLU>

    %% Verify the saved solver and identify production measurement signals

    load_system(AOCS.Model.File);
    solver = solverSettings(mdl);
    applyAocsSimulationSettings(mdl, AOCS);
    assert(isequal(solver, solverSettings(mdl)), 'Saved solver settings would change.');
    axesNames = {'X', 'Y', 'Z'};
    piIDs = [6678, 6695, 6708];
    Simulink.sdi.setRecordData(true);
    markDiagnostics(mdl, axesNames, piIDs);

    %% Use a coherent even period, including an alternating Nyquist component

    [wave, time] = periodicInput(settings);
    manifest = struct('Case', caseName, 'Settings', settings, 'SourcePaths', {sourcePaths}, ...
        'SourceSHA256', {sourceHashes}, 'Solver', solver, 'MATLABVersion', version, ...
        'PIConfig', piConfig, 'OverrideFactorySHA256', char(aocsFileHash(factoryPath)), ...
        'RunnerSHA256', char(aocsFileHash([mfilename('fullpath') '.m'])), ...
        'InputAxisOrder', {axesNames}, 'SimulationTimePerRun_s', time(end), ...
        'Experiment', raw);
    manifestFile = fullfile(folder, 'manifest.json');
    if isfile(manifestFile)
        old = jsondecode(fileread(manifestFile));
        assert(isequal(string(old.SourceSHA256(:)), string(sourceHashes(:))), ...
            'Production source differs from the cached case.');
        assert(strcmp(jsonencode(old.Settings), jsonencode(jsondecode(jsonencode(settings)))), ...
            'Cached experiment settings differ.');
    end
    writeAocsJson(manifestFile, manifest);
    save(fullfile(folder, 'waveform.mat'), 'wave', 'time', 'settings');
    copyfile([mfilename('fullpath') '.m'], fullfile(folder, 'run_rw_pi_frequency_case.m'));
    jobs = buildJobs(settings, axesNames);

    fprintf('CASE_PLAN %s runs=%d duration/run=%.3fs bins=%d range=%.9g..%.9g rad/s\n', ...
        caseName, numel(jobs), time(end), numel(settings.ExcitedBins), ...
        2 * pi / (settings.PeriodSamples * settings.SampleTime_s), pi / settings.SampleTime_s);

    %% Save each independent injection and check the gains actually executed

    experiment = struct('Folder', folder, 'Time', time, 'Wave', wave, ...
        'Model', mdl, 'Axes', {axesNames}, 'Settings', settings, ...
        'Case', caseName, 'PIConfig', piConfig, ...
        'WheelConfig', AOCS.ReactionWheelsConfig);
    protection = struct('Solver', solver, 'SourceHashes', {sourceHashes}, ...
        'Root', root, 'SourcePaths', {sourcePaths});
    for j = 1:numel(jobs)
        acquireJob(j, jobs, experiment, protection);
    end

    summary = struct('Case', caseName, 'CompletedRuns', numel(jobs), ...
        'SourcesUnchanged', isequal(sourceHashes, sourceHash(root, sourcePaths)), ...
        'SolverUnchanged', isequal(solver, solverSettings(mdl)), 'Settings', settings);
    assert(summary.SourcesUnchanged && summary.SolverUnchanged);
    writeAocsJson(fullfile(folder, 'complete.json'), summary);
    fprintf('CASE_DONE %s\n', caseName);
end

function [AOCS, raw] = prepareCase(root, folder, settings)
    %PREPARECASE Create the case configuration and publish its workspace variables.
    base = loadAocsSimulationConfig(fullfile(root, 'config', 'AocsSimulationConfig.json'), root);
    raw = base.Raw;
    raw.initial_conditions.omega_BI_B_rad_s = zeros(3, 1);
    raw.actuators.reaction_wheels.wheels(2).rotor.initial_speed_rad_s = settings.InitialSpeed_rad_s;
    raw.gnc.attitude_control.enabled = false;
    raw.environment.disturbances.enabled = false;
    caseFile = fullfile(folder, 'experiment.json');
    writeAocsJson(caseFile, raw);
    [AOCS, variables] = setupAocsSimulation(caseFile, false);
    assert(AOCS.GNC.SampleTime_s == settings.SampleTime_s);
    for name = string(fieldnames(variables)).'
        assignin('base', name, variables.(name));
    end
end

function [piConfig, factoryPath, pathCleanup] = installGainOverride(root, folder, settings)
    %INSTALLGAINOVERRIDE Install the process local PI gain factory and retain path cleanup.
    originalFactory = fileread(fullfile(root, 'src', 'gnc', 'control', ...
        'defaultReactionWheelTorquePiConfig.m'));
    overrideFolder = fullfile(folder, 'override');
    if ~isfolder(overrideFolder)
        mkdir(overrideFolder);
    end
    needle = 'cfg.NaturalFrequency_rad_s = 1.0;';
    assert(count(originalFactory, needle) == 1);
    factory = strrep(originalFactory, needle, ...
        sprintf('cfg.NaturalFrequency_rad_s = %.17g;', settings.NaturalFrequency_rad_s));
    factoryPath = fullfile(overrideFolder, 'defaultReactionWheelTorquePiConfig.m');
    fid = fopen(factoryPath, 'w');
    assert(fid >= 0);
    fprintf(fid, '%s', factory);
    fclose(fid);
    oldPath = path;
    pathCleanup = onCleanup(@() path(oldPath));
    addpath(overrideFolder, '-begin');
    clear defaultReactionWheelTorquePiConfig
    assert(strcmp(which('defaultReactionWheelTorquePiConfig'), factoryPath));
    piConfig = defaultReactionWheelTorquePiConfig();
    assert(piConfig.NaturalFrequency_rad_s == settings.NaturalFrequency_rad_s);
end

function markDiagnostics(mdl, axesNames, piIDs)
    %MARKDIAGNOSTICS Stream the existing production PI diagnostic ports.
    for k = 1:3
        p = Simulink.ID.getFullName(sprintf('%s:%d', mdl, piIDs(k)));
        Simulink.sdi.markSignalForStreaming(p, 3, 'on');
        ports = get_param(p, 'PortHandles');
        set_param(ports.Outport(3), 'DataLoggingNameMode', 'Custom', ...
            'DataLoggingName', ['rw_campaign_' axesNames{k}]);
    end
end

function jobs = buildJobs(settings, axesNames)
    %BUILDJOBS Enumerate the reference and axis excitation runs.
    jobs = struct('Key', 'reference', 'Axis', 1, 'Amplitude', settings.ReferenceAmplitude_Nm);
    for axis = settings.InjectionAxes
        for a = 1:2
            levels = {'full', 'half'};
            jobs(end + 1) = struct('Key', [axesNames{axis} '_' levels{a}], ...
                'Axis', axis, 'Amplitude', settings.Amplitudes_Nm(a)); %#ok<AGROW>
        end
    end
end

function acquireJob(j, jobs, experiment, protection)
    %ACQUIREJOB Resume or measure one injection and save its diagnostics.
    job = jobs(j);
    file = fullfile(experiment.Folder, ['raw_' job.Key '.mat']);
    input = zeros(numel(experiment.Time), 3);
    input(:, job.Axis) = job.Amplitude * experiment.Wave;
    if isfile(file)
        cached = load(file, 'run');
        assert(isequal(cached.run.Time, experiment.Time) && isequal(cached.run.Input, input));
        assert(isfield(cached.run, 'Diagnostics'), 'Cached run has incomplete diagnostics.');
        fprintf('REUSE %s/%s\n', experiment.Case, job.Key);
        return;
    end
    drive = [experiment.Model '/Actuators/ReactionWheels/Wheels/RW_' experiment.Axes{job.Axis} '/Drive'];
    io = linio([drive '/TorqueScale'], 1, 'input');
    for k = 1:3
        io(k + 1) = linio([experiment.Model '/Actuators/ReactionWheels/Wheels/RW_' ...
            experiment.Axes{k} '/Drive/CalibratedRequest'], 1, 'output');
    end
    excitation = timeseries(input(:, job.Axis), experiment.Time);
    excitation.DataInfo.Interpolation.Name = 'Zero-order hold';
    before = Simulink.sdi.getAllRunIDs;
    rng(experiment.Settings.Seed, 'twister');
    wall = tic;
    heartbeat = timer('ExecutionMode', 'fixedSpacing', 'Period', 30, ...
        'TimerFcn', @(~, ~) progress(experiment.Model, experiment.Case, job.Key, wall));
    heartbeatCleanup = onCleanup(@() stopHeartbeat(heartbeat));
    fprintf('START %s/%s amplitude=%.9g Nm\n', experiment.Case, job.Key, job.Amplitude);
    start(heartbeat);
    [rawFRD, simout] = frestimate(experiment.Model, io, excitation);
    clear heartbeatCleanup
    run = struct('Time', experiment.Time, 'Input', input, 'Output', zeros(numel(experiment.Time), 3), ...
        'AxisIndex', job.Axis, 'Amplitude_Nm', job.Amplitude, 'Key', job.Key, ...
        'WallTime_s', toc(wall), 'RawFRD', rawFRD);
    assert(isequal(size(simout), [3, 1]), 'Unexpected FRE output dimensions.');
    for k = 1:3
        indices = round(double(simout{k}.Time(:)) / experiment.Settings.SampleTime_s) + 1;
        assert(numel(unique(indices)) == numel(indices));
        assert(all(abs(double(simout{k}.Time(:)) - experiment.Time(indices)) < 1e-7));
        column = nan(numel(experiment.Time), 1);
        column(indices) = double(simout{k}.Data(:));
        assert(all(isfinite(column)));
        run.Output(:, k) = column;
    end
    save(file, 'run', '-v7.3');
    run.Diagnostics = diagnostics(before);
    run.GainVerification = verifyGains(run.Diagnostics, experiment.PIConfig, experiment.WheelConfig);
    save(file, 'run', '-v7.3');
    assert(isequal(protection.Solver, solverSettings(experiment.Model)));
    assert(isequal(protection.SourceHashes, sourceHash(protection.Root, protection.SourcePaths)));
    fprintf('END %s/%s wall=%.3fs samples=%d\n', ...
        experiment.Case, job.Key, run.WallTime_s, numel(experiment.Time));
    writeAocsJson(fullfile(experiment.Folder, 'progress.json'), ...
        struct('CompletedJobs', j, 'TotalJobs', numel(jobs), 'LastJob', job.Key));
end

function settings = caseSettings(name)
    %CASESETTINGS Keep all experiment choices explicit and archived
    settings = struct('SampleTime_s', 0.1, 'Warmup_s', 60, ...
        'PeriodSamples', 2000, 'Periods', 3, 'RetainedPeriods', 2, 'Seed', 0, ...
        'InitialSpeed_rad_s', 100, 'NaturalFrequency_rad_s', 1, ...
        'Amplitudes_Nm', [1e-6, 0.5e-6], 'ReferenceAmplitude_Nm', 1e-15, ...
        'InjectionAxes', 1);
    switch name
        case 'nominal_extended'
            settings.PeriodSamples = 4000;
            settings.InjectionAxes = 1:3;
        case 'negative'
            settings.InitialSpeed_rad_s = -100;
        case 'near_zero'
            settings.InitialSpeed_rad_s = 0;
            settings.Amplitudes_Nm = [1e-7, 0.5e-7];
        case 'slow_pi'
            settings.NaturalFrequency_rad_s = 0.5;
        case 'fast_pi'
            settings.NaturalFrequency_rad_s = 2;
        case 'pilot'
            settings.NaturalFrequency_rad_s = 0.5;
            settings.PeriodSamples = 20;
            settings.Periods = 2;
            settings.Warmup_s = 40;
            settings.RetainedPeriods = 1;
        otherwise
            error('Unknown experiment case: %s', name);
    end
    N = settings.PeriodSamples;
    settings.ExcitedBins = unique([1:20, round(logspace(log10(20), log10(N / 2), 90)), ...
        ceil(N * 0.1 / (2 * pi)):2:floor(N * 0.5 / pi), ...
        round(0.95 * N / 2):2:N / 2, N / 2]);
    settings.ExcitedBins = settings.ExcitedBins(settings.ExcitedBins <= N / 2);
end

function [wave, time] = periodicInput(settings)
    %PERIODICINPUT Build a real multisine with exact, nonzero Nyquist input
    N = settings.PeriodSamples;
    assert(mod(N, 2) == 0);
    rng(settings.Seed, 'twister');
    n = (0:N - 1).';
    onePeriod = zeros(N, 1);
    for bin = settings.ExcitedBins
        if bin == N / 2
            onePeriod = onePeriod + (-1) .^ n;
        else
            onePeriod = onePeriod + cos(2 * pi * bin * n / N + 2 * pi * rand());
        end
    end
    onePeriod = onePeriod - mean(onePeriod);
    onePeriod = onePeriod / max(abs(onePeriod));
    warmup = round(settings.Warmup_s / settings.SampleTime_s);
    wave = [zeros(warmup, 1); repmat(onePeriod, settings.Periods, 1); onePeriod(1)];
    time = (0:numel(wave) - 1).' * settings.SampleTime_s;
end

function signals = diagnostics(before)
    %DIAGNOSTICS Read existing PI outputs without adding instrumentation
    signals = struct('Name', {}, 'Time', {}, 'Data', {});
    ids = setdiff(Simulink.sdi.getAllRunIDs, before);
    for id = ids(:).'
        data = Simulink.sdi.exportRun(id);
        for j = 1:data.numElements
            signal = data.getElement(j);
            if startsWith(string(signal.Name), 'rw_campaign_')
                name = char(extractAfter(string(signal.Name), 'rw_campaign_'));
                values = squeeze(double(signal.Values.Data));
                if size(values, 1) ~= numel(signal.Values.Time)
                    values = values.';
                end
                signals(end + 1) = struct('Name', name, 'Time', double(signal.Values.Time(:)), ...
                    'Data', values); %#ok<AGROW>
            end
        end
    end
    assert(numel(signals) == 3, 'Missing production PI diagnostics.');
end

function result = verifyGains(signals, cfg, wheelConfig)
    %VERIFYGAINS Check that compiled PI used the isolated factory override
    result = struct('Name', {}, 'Samples', {}, 'ExpectedKp', {}, 'MaxResidual_Nm', {});
    for k = 1:numel(signals)
        x = signals(k).Data;
        slot = find(strcmp({'Z', 'X', 'Y'}, signals(k).Name));
        Kp = 2 * cfg.DampingRatio * cfg.NaturalFrequency_rad_s ...
            * wheelConfig.Wheels(slot).spin_inertia_kg_m2;
        use = x(:, 6) > 0.5 & x(:, 7) < 0.5 & x(:, 8) > 0.5 & abs(x(:, 3)) > 1e-9;
        residual = x(use, 4) - x(use, 5) - Kp * x(use, 3);
        assert(isempty(residual) || max(abs(residual)) < 1e-11, ...
            'Compiled proportional gain differs from the isolated experiment setting.');
        result(end + 1) = struct('Name', signals(k).Name, 'Samples', nnz(use), ...
            'ExpectedKp', Kp, 'MaxResidual_Nm', max([0; abs(residual)])); %#ok<AGROW>
    end
end

function result = solverSettings(mdl)
    %SOLVERSETTINGS Read saved solver options for invariant checks.
    keys = {'Solver', 'SolverType', 'RelTol', 'AbsTol', 'MaxStep', 'MinStep', ...
        'InitialStep', 'ZeroCrossControl'};
    result = struct();
    for k = 1:numel(keys)
        result.(keys{k}) = get_param(mdl, keys{k});
    end
end

function values = sourceHash(root, paths)
    %SOURCEHASH Hash the protected production source files.
    values = cellfun(@(p) char(aocsFileHash(fullfile(root, p))), paths, 'UniformOutput', false);
end

function progress(mdl, caseName, job, wall)
    %PROGRESS Print simulated and elapsed time for one job.
    fprintf('PROGRESS %s/%s wall=%.1fs sim=%.6gs\n', ...
        caseName, job, toc(wall), get_param(mdl, 'SimulationTime'));
end

function stopHeartbeat(t)
    %STOPHEARTBEAT Stop and delete a progress timer.
    if isvalid(t)
        stop(t);
        delete(t);
    end
end

function closeModels(mdl)
    %CLOSEMODELS Close analysis models without saving them.
    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    if bdIsLoaded('reaction_wheels')
        close_system('reaction_wheels', 0);
    end
end

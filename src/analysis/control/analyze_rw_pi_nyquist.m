function report = analyze_rw_pi_nyquist(outputDirectory, settings)
    %ANALYZE_RW_PI_NYQUIST ANALYZE_RW_PI_NYQUIST Measure the RW_X PI return ratio.
    %   REPORT = analyze_rw_pi_nyquist() runs the default PRBS experiment.
    %
    %   REPORT = analyze_rw_pi_nyquist(outputDirectory) saves results there.
    %
    %   REPORT = analyze_rw_pi_nyquist(outputDirectory, SETTINGS) overrides
    %   default experiment settings. Time is in s, torque in N m, and
    %   frequency in rad/s. The plant and PI channels remain closed loop.

    %% Output location and experiment settings

    root = setupAocsPaths();

    if nargin < 1 || strlength(string(outputDirectory)) == 0
        outputDirectory = fullfile(root, 'results', 'analysis', ...
            ['rw_pi_nyquist_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))]);
    end

    if nargin < 2
        settings = struct();
    end

    settings = completeSettings(settings);
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    outputDirectory = char(outputDirectory);

    %% Session ownership and source hashes

    mdl = 'aocs_plant';
    assert(~bdIsLoaded(mdl), 'AOCS:Nyquist:ModelAlreadyLoaded', ...
        'Run this analysis in a fresh MATLAB session with aocs_plant closed.');
    sharedWasLoaded = bdIsLoaded('reaction_wheels');
    cleanup = onCleanup(@() closeAnalysis(mdl, sharedWasLoaded));

    sourcePaths = {'models/aocs_plant.slx', 'models/reaction_wheels.slx', ...
        'src/gnc/control/reactionWheelTorquePiStep.m', ...
        'src/gnc/control/defaultReactionWheelTorquePiConfig.m', ...
        'src/actuators/computeReactionWheelCoupling.m', ...
        'src/actuators/computeReactionWheelFriction.m', ...
        'config/simulation.json', 'config/reaction_wheels.json'};
    sourceHashes = cellfun(@(p) char(aocsFileHash(fullfile(root, p))), ...
        sourcePaths, 'UniformOutput', false);

    %% Configure the PI experiment without changing source files

    [AOCS, variables, raw] = prepareExperiment(root, outputDirectory, settings);

    %% Publish temporary configuration and retain previous workspace values

    [varNames, oldValues, existed] = publishVariables(variables);
    baseCleanup = onCleanup(@() restoreVariables(varNames, oldValues, existed));

    %% Load the plant and verify unchanged solver settings

    configureAocsFileGeneration();
    load_system(AOCS.Model.File);
    solverBefore = solverSettings(mdl);
    applyAocsSimulationSettings(mdl, AOCS);
    assert(isequal(solverBefore, solverSettings(mdl)), ...
        'AOCS:Nyquist:SolverChanged', 'Normal configuration would change saved solver settings.');

    %% Select torque injection and total torque measurement points

    drive = [mdl '/Actuators/ReactionWheels/Wheels/RW_X/Drive'];
    io(1) = linio([drive '/TorqueScale'], 1, 'input');
    io(2) = linio([drive '/CalibratedRequest'], 1, 'output');

    %% Log the existing diagnostic output of each PI channel

    % Logging changes metadata only; no blocks are added.
    markDiagnostics(mdl);

    %% Build a zero-mean PRBS with a warmup interval

    [wave, time, N, warmupSamples, Ts] = makePrbsWaveform(AOCS, settings);

    %% Record provenance and validate any cached experiment

    manifest = struct('Model', mdl, 'SourcePaths', {sourcePaths}, ...
        'SourceSHA256', {sourceHashes}, 'Solver', solverBefore, 'Settings', settings, ...
        'SampleTime_s', Ts, 'PeriodSamples', N, 'Period_s', N * Ts, ...
        'SimulationTimePerRun_s', time(end), 'MatlabVersion', version, ...
        'NyquistFrequency_rad_s', pi / Ts, 'Experiment', raw);
    manifestPath = fullfile(outputDirectory, 'manifest.json');

    if isfile(manifestPath)
        old = jsondecode(fileread(manifestPath));
        assert(isequal(string(old.SourceSHA256(:)), string(sourceHashes(:))) && ...
            strcmp(jsonencode(orderfields(old.Settings)), jsonencode(orderfields(settings))), ...
            'AOCS:Nyquist:CacheMismatch', 'Existing results have different source/settings.');
    end

    writeAocsJson(manifestPath, manifest);
    copyfile([mfilename('fullpath') '.m'], fullfile(outputDirectory, 'analyze_rw_pi_nyquist.m'));
    fprintf('NYQUIST_PLAN N=%d, duration/run=%.3fs, omega=%.9g..%.9g rad/s\n', ...
        N, time(end), 2 * pi / (N * Ts), 2 * pi * floor(N / 2) / (N * Ts));

    %% Measure the near zero reference and both excitation amplitudes

    runFiles = acquireRuns(outputDirectory, settings, wave, time, mdl, io, solverBefore);

    %% Select complete periods and estimate the return ratio

    [estimates, omega] = estimateReturnRatio(runFiles, settings, time, warmupSamples, N, Ts);

    %% Compare amplitudes and export frequency-domain metrics

    [report, tableData] = exportFrequencyMetrics(estimates, omega, Ts, outputDirectory, ...
        solverBefore);

    %% Verify source integrity and save the final report

    hashesAfter = cellfun(@(p) char(aocsFileHash(fullfile(root, p))), ...
        sourcePaths, 'UniformOutput', false);
    report.SourcesUnchanged = isequal(sourceHashes, hashesAfter);
    assert(report.SourcesUnchanged, 'AOCS:Nyquist:SourceChanged', 'Source files changed during experiment.');
    save(fullfile(outputDirectory, 'estimates.mat'), 'estimates', 'omega', 'report', 'settings', 'manifest', '-v7.3');
    writeAocsJson(fullfile(outputDirectory, 'summary.json'), report);
    referencePoint = report.Diagnostics1.rw_nyquist_diag_X.ReferenceRange_rad_s(1);
    drawFigures(outputDirectory, omega, estimates, tableData, Ts, referencePoint);
    fprintf('NYQUIST_DONE %s\n', outputDirectory);
    disp(report);
end

function settings = completeSettings(settings)
    %COMPLETESETTINGS Apply defaults and validate the excitation settings.
    defaults = struct('PRBSOrder', 11, 'Warmup_s', 60, 'Periods', 3, ...
        'RetainedPeriods', 2, 'Amplitudes_Nm', [1e-6, 0.5e-6], ...
        'ReferenceAmplitude_Nm', 1e-15, 'InitialWheelSpeed_rad_s', 100);
    names = fieldnames(defaults);

    for k = 1:numel(names)
        if ~isfield(settings, names{k})
            settings.(names{k}) = defaults.(names{k});
        end
    end

    assert(settings.Periods > settings.RetainedPeriods && settings.RetainedPeriods >= 2);
    assert(numel(settings.Amplitudes_Nm) == 2 && all(settings.Amplitudes_Nm > 0));
end

function [AOCS, variables, raw] = prepareExperiment(root, outputDirectory, settings)
    %PREPAREEXPERIMENT Create an isolated experiment configuration.
    base = loadAocsSimulationConfig(fullfile(root, 'config', 'AocsSimulationConfig.json'), root);
    raw = base.Raw;
    raw.initial_conditions.omega_BI_B_rad_s = zeros(3, 1);
    raw.actuators.reaction_wheels.wheels(2).rotor.initial_speed_rad_s = ...
        settings.InitialWheelSpeed_rad_s;
    raw.gnc.attitude_control.enabled = false;
    raw.environment.disturbances.enabled = false;
    caseFile = fullfile(outputDirectory, 'experiment.json');
    writeAocsJson(caseFile, raw);
    [AOCS, variables] = setupAocsSimulation(caseFile, false);
end

function [varNames, oldValues, existed] = publishVariables(variables)
    %PUBLISHVARIABLES Publish configuration variables and capture prior base values.
    varNames = fieldnames(variables);
    oldValues = cell(size(varNames));
    existed = false(size(varNames));
    for k = 1:numel(varNames)
        existed(k) = evalin('base', sprintf('exist(''%s'',''var'')', varNames{k})) ~= 0;
        if existed(k)
            oldValues{k} = evalin('base', varNames{k});
        end
        assignin('base', varNames{k}, variables.(varNames{k}));
    end
end

function markDiagnostics(mdl)
    %MARKDIAGNOSTICS Stream the existing PI diagnostic ports.
    Simulink.sdi.setRecordData(true);
    axesNames = {'X', 'Y', 'Z'};
    piIDs = [6678, 6695, 6708];
    for k = 1:3
        p = Simulink.ID.getFullName(sprintf('%s:%d', mdl, piIDs(k)));
        Simulink.sdi.markSignalForStreaming(p, 3, 'on');
        ports = get_param(p, 'PortHandles');
        set_param(ports.Outport(3), 'DataLoggingNameMode', 'Custom', ...
            'DataLoggingName', ['rw_nyquist_diag_' axesNames{k}]);
    end
end

function [wave, time, N, warmupSamples, Ts] = makePrbsWaveform(AOCS, settings)
    %MAKEPRBSWAVEFORM Create a unit peak PRBS after a zero input warmup.
    Ts = AOCS.GNC.SampleTime_s;
    assert(Ts == AOCS.ReactionWheelsConfig.Wheels(2).command_sample_time_s);
    prbs = frest.PRBS('Ts', Ts, 'Amplitude', 2, 'Order', settings.PRBSOrder, 'NumPeriods', 1);
    generated = generateTimeseries(prbs);
    sequence = double(generated.Data(:));
    sequence = sequence - mean(sequence);
    sequence = sequence / max(abs(sequence)); % zero mean, unit peak
    N = numel(sequence);
    warmupSamples = round(settings.Warmup_s / Ts);
    assert(abs(warmupSamples * Ts - settings.Warmup_s) < 1e-10);
    wave = [zeros(warmupSamples, 1); repmat(sequence, settings.Periods, 1); sequence(1)];
    time = (0:numel(wave) - 1)' * Ts;
end

function runFiles = acquireRuns(outputDirectory, settings, wave, time, mdl, io, solverBefore)
    %ACQUIRERUNS Resume or measure each excitation amplitude.
    amplitudes = [settings.ReferenceAmplitude_Nm, settings.Amplitudes_Nm];
    runFiles = cell(1, numel(amplitudes));

    for runIndex = 1:numel(amplitudes)
        amplitude = amplitudes(runIndex);
        runFiles{runIndex} = fullfile(outputDirectory, sprintf('raw_run_%d.mat', runIndex));

        if isfile(runFiles{runIndex})
            cached = load(runFiles{runIndex}, 'amplitude', 'time', 'input');
            assert(cached.amplitude == amplitude && isequal(cached.time, time) && ...
                isequal(cached.input, amplitude * wave), 'AOCS:Nyquist:CacheMismatch', 'Input differs.');
            fprintf('REUSE_RUN %d\n', runIndex);
            continue;
        end

        input = amplitude * wave;
        excitation = timeseries(input, time);
        excitation.DataInfo.Interpolation.Name = 'Zero-order hold';
        runIDsBefore = Simulink.sdi.getAllRunIDs;
        rng(0, 'twister');
        wall = tic;
        fprintf('START_RUN %d amplitude=%.15g Nm\n', runIndex, amplitude);
        heartbeat = timer('ExecutionMode', 'fixedSpacing', 'Period', 30, ...
            'TimerFcn', @(~, ~) printProgress(mdl, runIndex, wall));

        heartbeatCleanup = onCleanup(@() stopHeartbeat(heartbeat));
        start(heartbeat);
        [untrimmedResponse, simout] = frestimate(mdl, io, excitation);
        clear heartbeatCleanup
        outputTime = double(simout{1}.Time(:));
        outputData = double(simout{1}.Data(:));
        wallTime_s = toc(wall);

        % Save the primary measurement immediately, before reading SDI metadata.
        save(runFiles{runIndex}, 'amplitude', 'time', 'input', 'outputTime', 'outputData', ...
            'wallTime_s', 'untrimmedResponse', '-v7.3');
        diagnosticSignals = collectDiagnostics(runIDsBefore);
        save(runFiles{runIndex}, 'diagnosticSignals', '-append');
        assert(isequal(solverBefore, solverSettings(mdl)), ...
            'AOCS:Nyquist:SolverChanged', 'Solver settings changed during estimation.');
        fprintf('END_RUN %d wall=%.3fs, output_samples=%d, diagnostic_signals=%d\n', ...
            runIndex, wallTime_s, numel(outputTime), numel(diagnosticSignals));
    end
end

function [estimates, omega] = estimateReturnRatio(runFiles, settings, time, warmupSamples, N, Ts)
    %ESTIMATERETURNRATIO Estimate the measured closed loop response and return ratio.
    reference = load(runFiles{1});
    retained = warmupSamples + (settings.Periods - settings.RetainedPeriods) * N + ...
        (1:settings.RetainedPeriods * N);

    bins = (1:floor(N / 2))';
    omega = 2 * pi * bins / (N * Ts);
    referenceY = alignSamples(reference, time, retained, Ts);
    estimates = cell(1, 2);

    for k = 1:2
        measured = load(runFiles{k + 1});

        y = alignSamples(measured, time, retained, Ts);
        d = measured.input(retained) - reference.input(retained);
        D = fft(reshape(d, N, settings.RetainedPeriods));
        Y = fft(reshape(y - referenceY, N, settings.RetainedPeriods));
        Yraw = fft(reshape(y, N, settings.RetainedPeriods));
        D = D(bins + 1, :);
        Y = Y(bins + 1, :);
        Yraw = Yraw(bins + 1, :);

        R = sum(Y .* conj(D), 2) ./ sum(abs(D) .^ 2, 2);
        L = 1 ./ R - 1;
        Rperiod = Y ./ D;

        coherence = abs(sum(Y .* conj(D), 2)) .^ 2 ./ ...
            (sum(abs(Y) .^ 2, 2) .* sum(abs(D) .^ 2, 2));
        periodDifference = 2 * abs(Rperiod(:, 1) - Rperiod(:, 2)) ./ ...
            max(abs(Rperiod(:, 1)) + abs(Rperiod(:, 2)), realmin);
        estimates{k} = struct('Amplitude_Nm', measured.amplitude, 'R', R, 'L', L, ...
            'Rperiod', Rperiod, 'Coherence', coherence, 'PeriodRelativeDifference', periodDifference, ...
            'RawR', sum(Yraw .* conj(D), 2) ./ sum(abs(D) .^ 2, 2), ...
            'Rfrd', frd(reshape(R, 1, 1, []), omega, Ts), ...
            'Lfrd', frd(reshape(L, 1, 1, []), omega, Ts), ...
            'Diagnostics', summarizeDiagnostics(measured, retained, time));
    end
end

function [report, tableData] = exportFrequencyMetrics(estimates, omega, Ts, outputDirectory, solverBefore)
    %EXPORTFREQUENCYMETRICS Save frequency metrics and build the public report.
    R1 = estimates{1}.R;
    R2 = estimates{2}.R;
    L1 = estimates{1}.L;
    L2 = estimates{2}.L;
    relativeR = 2 * abs(R1 - R2) ./ max(abs(R1) + abs(R2), realmin);
    relativeL = 2 * abs(L1 - L2) ./ max(abs(L1) + abs(L2), realmin);
    gainDifference_dB = 20 * log10(abs(L1) ./ abs(L2));
    phaseDifference_deg = rad2deg(angle(L1 .* conj(L2)));
    criticalNormalizedDifference = abs(R1 - R2) ./ min(abs(R1), abs(R2));
    tableData = table(omega, real(R1), imag(R1), real(R2), imag(R2), ...
        real(L1), imag(L1), real(L2), imag(L2), relativeR, relativeL, ...
        gainDifference_dB, phaseDifference_deg, criticalNormalizedDifference, ...
        estimates{1}.Coherence, estimates{2}.Coherence, ...
        estimates{1}.PeriodRelativeDifference, estimates{2}.PeriodRelativeDifference, ...
        'VariableNames', {'omega_rad_s', 'R1_real', 'R1_imag', 'Rhalf_real', 'Rhalf_imag', ...
        'L1_real', 'L1_imag', 'Lhalf_real', 'Lhalf_imag', 'relative_R_difference', ...
        'relative_L_difference', 'L_gain_difference_dB', 'L_phase_difference_deg', ...
        'critical_distance_normalized_difference', 'coherence_1', 'coherence_half', ...
        'period_difference_1', 'period_difference_half'});
    writetable(tableData, fullfile(outputDirectory, 'frequency_response.csv'));
    criticalBand = abs(L1) >= 0.1 & abs(L1) <= 10;
    report = struct('FrequencyPoints', numel(omega), 'OmegaRange_rad_s', [omega(1), omega(end)], ...
        'NyquistFrequency_rad_s', pi / Ts, 'SampleTime_s', Ts, ...
        'RelativeR', statistics(relativeR), 'RelativeL', statistics(relativeL), ...
        'GainDifference_dB', statistics(abs(gainDifference_dB)), ...
        'PhaseDifference_deg', statistics(abs(phaseDifference_deg)), ...
        'CriticalDistanceNormalizedDifference', statistics(criticalNormalizedDifference), ...
        'CriticalBandRelativeL', statistics(relativeL(criticalBand)), ...
        'CriticalBandGainDifference_dB', statistics(abs(gainDifference_dB(criticalBand))), ...
        'CriticalBandPhaseDifference_deg', statistics(abs(phaseDifference_deg(criticalBand))), ...
        'Repeatability1', statistics(estimates{1}.PeriodRelativeDifference), ...
        'RepeatabilityHalf', statistics(estimates{2}.PeriodRelativeDifference), ...
        'MinimumDistanceToCriticalPoint', [min(1 ./ abs(R1)), min(1 ./ abs(R2))], ...
        'NonfiniteResponseBins', [nnz(~isfinite(R1) | ~isfinite(L1)), nnz(~isfinite(R2) | ~isfinite(L2))], ...
        'Diagnostics1', estimates{1}.Diagnostics, 'DiagnosticsHalf', estimates{2}.Diagnostics, ...
        'OutputDirectory', outputDirectory, 'Solver', solverBefore, ...
        'Interpretation', ...
        'Empirical local scalar FRD, other PI channels closed; no pole-count or global-stability proof.');

end

function y = alignSamples(run, time, retained, Ts)
    %ALIGNSAMPLES Map measured samples onto the injection time grid

    indices = round(run.outputTime / Ts) + 1;
    assert(all(abs(run.outputTime - (indices - 1) * Ts) < 1e-7));
    assert(numel(unique(indices)) == numel(indices));
    grid = nan(size(time));
    grid(indices) = run.outputData;
    y = grid(retained);
    assert(all(isfinite(y)), 'AOCS:Nyquist:MissingSamples', 'Retained output grid is incomplete.');
end

function result = solverSettings(mdl)
    %SOLVERSETTINGS Read solver options checked for unintended changes

    keys = {'Solver', 'SolverType', 'RelTol', 'AbsTol', 'MaxStep', 'MinStep', 'InitialStep', 'ZeroCrossControl'};
    result = struct();
    for k = 1:numel(keys)
        result.(keys{k}) = get_param(mdl, keys{k});
    end
end

function signals = collectDiagnostics(before)
    %COLLECTDIAGNOSTICS Export PI diagnostics from newly recorded SDI runs

    signals = struct('Name', {}, 'Time', {}, 'Data', {});
    ids = setdiff(Simulink.sdi.getAllRunIDs, before);
    for k = 1:numel(ids)
        data = Simulink.sdi.exportRun(ids(k));
        for j = 1:data.numElements
            signal = data.getElement(j);
            if startsWith(string(signal.Name), 'rw_nyquist_diag_')
                values = signal.Values;
                signals(end + 1) = struct('Name', char(signal.Name), ...
                    'Time', double(values.Time), 'Data', double(values.Data)); %#ok<AGROW>
            end
        end
    end
end

function summary = summarizeDiagnostics(run, retained, time)
    %SUMMARIZEDIAGNOSTICS Summarize PI status over the retained periods

    summary = struct('Available', false);
    if ~isfield(run, 'diagnosticSignals') || isempty(run.diagnosticSignals)
        return;
    end
    for k = 1:numel(run.diagnosticSignals)
        s = run.diagnosticSignals(k);
        data = squeeze(s.Data);
        if size(data, 1) ~= numel(s.Time)
            data = data.';
        end
        use = s.Time >= time(retained(1)) - 1e-8 & s.Time <= time(retained(end)) + 1e-8;
        x = data(use, :);
        if isempty(x) || size(x, 2) ~= 8
            continue;
        end
        a = struct('Samples', size(x, 1), 'ActiveFraction', mean(x(:, 6) > 0.5), ...
            'LimitedFraction', mean(x(:, 7) > 0.5), 'FreshFraction', mean(x(:, 8) > 0.5), ...
            'MeasuredSpeedRange_rad_s', [min(x(:, 1)), max(x(:, 1))], ...
            'ReferenceRange_rad_s', [min(x(:, 2)), max(x(:, 2))], ...
            'CorrectionRange_Nm', [min(x(:, 4)), max(x(:, 4))]);
        summary.(s.Name) = a;
        summary.Available = true;
    end
end

function s = statistics(x)
    %STATISTICS Summarize finite metrics and count invalid values

    invalid = nnz(~isfinite(x));
    x = x(isfinite(x));
    if isempty(x)
        s = struct('Count', 0, 'InvalidCount', invalid, 'Median', NaN, 'P95', NaN, 'Maximum', NaN);
        return;
    end
    s = struct('Count', numel(x), 'InvalidCount', invalid, 'Median', median(x), ...
        'P95', prctile(x, 95), 'Maximum', max(x));
end

function drawFigures(folder, w, e, t, Ts, referencePoint)
    %DRAWFIGURES Export Nyquist curves and amplitude-comparison plots

    colors = [0.00, .35, .75; .85, .25, .10];
    labels = {'1 \muN m', '0.5 \muN m'};
    styles = {'-', '--'};
    f = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1350, 650]);
    tl = tiledlayout(f, 1, 2, 'Padding', 'compact');
    for panel = 1:2
        ax = nexttile(tl);
        hold(ax, 'on');
        h = gobjects(1, 3);
        for k = 1:2
            z = e{k}.L;
            h(k) = plot(ax, real(z), imag(z), styles{k}, 'Color', colors(k, :), 'LineWidth', 1.5);
            plot(ax, real(z), -imag(z), ':', 'Color', colors(k, :), 'HandleVisibility', 'off');
        end
        h(3) = plot(ax, -1, 0, 'kx', 'MarkerSize', 11, 'LineWidth', 2);
        grid(ax, 'on');
        axis(ax, 'equal');
        xlabel(ax, 'Re L');
        ylabel(ax, 'Im L');
        if panel == 1
            title(ax, 'Measured band and conjugate mirror');
        else
            xlim(ax, [-1.5, 0.5]);
            ylim(ax, [-1.5, 1.5]);
            title(ax, 'Critical-point detail');
        end
        legend(ax, h, [labels, {'-1 + 0j'}], 'Location', 'best');
    end
    headline = title(tl, sprintf('RW_X PI: nu_{ref} = %.3f rad/s, T_s = %.3g s | %.4g to %.4g rad/s', ...
        referencePoint, Ts, w(1), w(end)));
    set(headline, 'Color', [.1, .1, .1]);
    lightFigure(f);
    exportgraphics(f, fullfile(folder, 'nyquist.png'), 'Resolution', 180);
    exportgraphics(f, fullfile(folder, 'nyquist.pdf'), 'ContentType', 'vector');
    savefig(f, fullfile(folder, 'nyquist.fig'));
    close(f);
    f = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1250, 900]);
    tl = tiledlayout(f, 3, 2, 'Padding', 'compact');
    ax = nexttile(tl);
    hold(ax, 'on');
    for k = 1:2
        semilogx(ax, w, 20 * log10(abs(e{k}.L)), 'Color', colors(k, :));
    end
    set(ax, 'XScale', 'log');
    grid(ax, 'on');
    ylabel(ax, '|L| [dB]');
    xlabel(ax, 'omega [rad/s]');
    legend(ax, labels);
    ax = nexttile(tl);
    hold(ax, 'on');
    for k = 1:2
        semilogx(ax, w, rad2deg(unwrap(angle(e{k}.L))), 'Color', colors(k, :));
    end
    set(ax, 'XScale', 'log');
    grid(ax, 'on');
    ylabel(ax, 'Phase L [deg]');
    xlabel(ax, 'omega [rad/s]');
    ax = nexttile(tl);
    semilogx(ax, w, t.L_gain_difference_dB);
    grid(ax, 'on');
    ylabel(ax, 'Gain difference [dB]');
    ax = nexttile(tl);
    semilogx(ax, w, t.L_phase_difference_deg);
    grid(ax, 'on');
    ylabel(ax, 'Phase difference [deg]');
    ax = nexttile(tl);
    loglog(ax, w, t.relative_L_difference);
    grid(ax, 'on');
    ylabel(ax, 'Relative complex L difference');
    xlabel(ax, 'omega [rad/s]');
    ax = nexttile(tl);
    semilogx(ax, w, t.coherence_1, w, t.coherence_half);
    grid(ax, 'on');
    ylim(ax, [0, 1.02]);
    ylabel(ax, 'Two-period coherence');
    xlabel(ax, 'omega [rad/s]');
    lightFigure(f);
    exportgraphics(f, fullfile(folder, 'amplitude_comparison.png'), 'Resolution', 180);
    exportgraphics(f, fullfile(folder, 'amplitude_comparison.pdf'), 'ContentType', 'vector');
    savefig(f, fullfile(folder, 'amplitude_comparison.fig'));
    close(f);
end

function lightFigure(f)
    %LIGHTFIGURE Set export colors independently of the desktop theme

    % Explicit export styling, independent of the user's MATLAB desktop theme.
    set(findall(f, 'Type', 'axes'), 'Color', 'white', 'XColor', [.1, .1, .1], ...
        'YColor', [.1, .1, .1], 'GridColor', [.6, .6, .6], 'MinorGridColor', [.8, .8, .8], ...
        'FontSize', 11);
    set(findall(f, 'Type', 'text'), 'Color', [.1, .1, .1]);
    set(findall(f, 'Type', 'legend'), 'Color', 'white', 'TextColor', [.1, .1, .1], ...
        'EdgeColor', [0.5, 0.5, 0.5]);
end

function printProgress(mdl, index, wall)
    %PRINTPROGRESS Report elapsed wall time and simulated time

    try
        fprintf('PROGRESS run=%d wall=%.1fs status=%s simulation_time=%.6g\n', ...
            index, toc(wall), get_param(mdl, 'SimulationStatus'), get_param(mdl, 'SimulationTime'));
    catch
        fprintf('PROGRESS run=%d wall=%.1fs\n', index, toc(wall));
    end
end

function stopHeartbeat(t)
    %STOPHEARTBEAT Stop and delete the progress timer

    if isvalid(t)
        stop(t);
        delete(t);
    end
end

function restoreVariables(names, values, existed)
    %RESTOREVARIABLES Restore or remove temporary base-workspace values

    for k = 1:numel(names)
        if existed(k)
            assignin('base', names{k}, values{k});
        else
            evalin('base', ['clear ' names{k}]);
        end
    end
end

function closeAnalysis(mdl, sharedWasLoaded)
    %CLOSEANALYSIS Close analysis-owned models without saving

    if bdIsLoaded(mdl)
        close_system(mdl, 0);
    end
    if ~sharedWasLoaded && bdIsLoaded('reaction_wheels')
        close_system('reaction_wheels', 0);
    end
end

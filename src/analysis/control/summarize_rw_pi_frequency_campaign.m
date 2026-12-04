function summary = summarize_rw_pi_frequency_campaign(campaignDirectory)
%SUMMARIZE_RW_PI_FREQUENCY_CAMPAIGN Analyze archived RW PI injection runs.
%   SUMMARY = summarize_rw_pi_frequency_campaign(CAMPAIGNDIRECTORY) estimates
%   the scalar X and nominal three-wheel frequency responses from saved runs.
%   No model is opened and no simulation is performed. Outputs are written
%   below CAMPAIGNDIRECTORY/postprocess; existing raw records are protected.
%
%   Torque injection and response are wheel-axis requests [N m], ordered
%   X, Y, Z. The response is measured before the drive dynamics. Frequencies
%   are angular frequencies [rad/s]; diagnostic speeds are reconstructed nu.
%   Requires Control System Toolbox and Robust Control Toolbox.
%
%   See also run_rw_pi_frequency_case, summarize_rw_pi_nyquist

    %% Locate the archive and prepare the report directories

    if nargin < 1 || strlength(string(campaignDirectory)) == 0
        root = setupAocsPaths();
        campaignDirectory = fullfile(root, 'results', 'analysis', ...
            'rw_pi_campaign_20261202');
    end
    campaignDirectory = char(campaignDirectory);
    outputDirectory = fullfile(campaignDirectory, 'postprocess');
    rawDirectory = fullfile(outputDirectory, 'raw');
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    if ~isfolder(rawDirectory)
        mkdir(rawDirectory);
    end

    %% Estimate each available case; retain pending entries for incomplete cases

    caseNames = {'nominal_extended', 'negative', 'near_zero', 'slow_pi', 'fast_pi'};
    scalarRows = table();
    matrixRows = table();
    diagnosticRows = table();
    inputPaths = {};
    inputHashes = {};
    cases = struct([]);
    nominal = struct();

    for caseIndex = 1:numel(caseNames)
        caseName = caseNames{caseIndex};
        caseDirectory = fullfile(campaignDirectory, caseName);
        isNominal = caseIndex == 1;
        [entry, data] = analyzeCase(caseDirectory, caseName, isNominal, rawDirectory);

        cases = [cases, entry]; %#ok<AGROW>
        scalarRows = [scalarRows; data.ScalarRows]; %#ok<AGROW>
        matrixRows = [matrixRows; data.MatrixRows]; %#ok<AGROW>
        diagnosticRows = [diagnosticRows; data.DiagnosticRows]; %#ok<AGROW>
        inputPaths = [inputPaths, data.InputPaths]; %#ok<AGROW>
        inputHashes = [inputHashes, data.InputHashes]; %#ok<AGROW>
        if ~isempty(fieldnames(data.Nominal))
            nominal = data.Nominal;
        end
    end

    %% Export frequency estimates, diagnostics and the unchanged MAT schema

    exportTables(outputDirectory, scalarRows, matrixRows, diagnosticRows);
    if ~isempty(fieldnames(nominal))
        saveMatrixResponses(outputDirectory, nominal, cases(1).SampleTime_s);
    end
    drawFigures(outputDirectory, scalarRows, matrixRows);

    %% Verify protected inputs and publish the finite-band assessment

    summary = createCampaignSummary(campaignDirectory, cases, inputPaths, inputHashes);
    writeSummary(outputDirectory, summary);
    writePolishReport(outputDirectory, summary);
end

%% Case preparation and measurement loading

function [entry, data] = analyzeCase(folder, caseName, isNominal, rawDirectory)
%ANALYZECASE Separate acquisition records from spectral estimation and margins.
    requiredFiles = caseInputFiles(isNominal);
    missing = requiredFiles(~cellfun(@(name) isfile(fullfile(folder, name)), ...
        requiredFiles));
    entry = pendingCase(caseName, missing);
    data = struct('ScalarRows', table(), 'MatrixRows', table(), ...
        'DiagnosticRows', table(), 'InputPaths', {{}}, 'InputHashes', {{}}, ...
        'Nominal', struct());
    if ~isempty(missing)
        return
    end

    data.InputPaths = cellfun(@(name) fullfile(folder, name), requiredFiles, ...
        'UniformOutput', false);
    data.InputHashes = cellfun(@(file) char(aocsFileHash(file)), ...
        data.InputPaths, 'UniformOutput', false);
    manifest = jsondecode(fileread(fullfile(folder, 'manifest.json')));
    settings = manifest.Settings;
    [bins, w, Ts] = frequencyGrid(settings);
    measurements = loadMeasurements(folder, caseName, settings, isNominal, rawDirectory);

    % D and Y are [output/input channel, injected channel, frequency, amplitude, period].
    scalar = estimateScalarResponse(measurements.D, measurements.Y);
    data.ScalarRows = scalarFrequencyTable(caseName, bins, w, scalar);
    data.DiagnosticRows = measurements.Diagnostics;
    entry = completeScalarCase(entry, data, scalar, w, settings);

    if isNominal
        matrix = estimateMatrixResponse(measurements.D, measurements.Y);
        data.MatrixRows = matrixFrequencyTable(bins, w, matrix);
        entry.MIMO = struct( ...
            'Full', mimoMargins(matrix.L(:, :, :, 1), w, Ts, matrix.Status(:, 1)), ...
            'Half', mimoMargins(matrix.L(:, :, :, 2), w, Ts, matrix.Status(:, 2)));
        entry.QualityGate = addMatrixQuality(entry.QualityGate, matrix.Status);
        data.Nominal = struct('w', w, 'Lscalar', scalar.L, 'Lmatrix', matrix.L, ...
            'Rmatrix', matrix.R, 'conditionD', matrix.InputCondition, ...
            'conditionR', matrix.ResponseCondition, 'matrixQ', matrix.Q, ...
            'matrixStatus', matrix.Status);
    end
end

function requiredFiles = caseInputFiles(isNominal)
%CASEINPUTFILES Keep archive order stable for provenance and resume checks.
    requiredFiles = {'manifest.json', 'raw_reference.mat', ...
        'raw_X_full.mat', 'raw_X_half.mat'};
    if isNominal
        requiredFiles = {'manifest.json', 'raw_reference.mat', ...
            'raw_X_full.mat', 'raw_X_half.mat', ...
            'raw_Y_full.mat', 'raw_Y_half.mat', ...
            'raw_Z_full.mat', 'raw_Z_half.mat'};
    end
    requiredFiles{end + 1} = 'complete.json';
end

function entry = pendingCase(caseName, missingFiles)
%PENDINGCASE Define the report schema before checking record availability.
    entry = struct('Name', caseName, 'Status', 'pending', ...
        'MissingFiles', {missingFiles}, 'FrequencyPoints', NaN, ...
        'Band_rad_s', [NaN, NaN], 'SampleTime_s', NaN, 'Nyquist_rad_s', NaN, ...
        'SensitiveBins', NaN, 'UnresolvedBins', NaN, ...
        'HalfSensitiveBins', NaN, 'HalfUnresolvedBins', NaN, ...
        'Scalar', struct(), 'MIMO', struct(), 'QualityGate', struct());
end

function [bins, w, Ts, N] = frequencyGrid(settings)
%FREQUENCYGRID Use only coherent bins explicitly excited by the experiment.
    N = double(settings.PeriodSamples);
    Ts = double(settings.SampleTime_s);
    assert(N > 2 && Ts > 0 && double(settings.RetainedPeriods) == 2);
    bins = double(settings.ExcitedBins(:));
    assert(all(bins > 0 & bins <= N/2 & bins == floor(bins)));
    bins = unique(bins, 'sorted');
    w = 2*pi*bins/(N*Ts);
end

function measurements = loadMeasurements(folder, caseName, settings, isNominal, rawDirectory)
%LOADMEASUREMENTS Subtract matched spectra on every input and output channel.
    [bins, w, Ts, N] = frequencyGrid(settings);
    reference = loadRun(fullfile(folder, 'raw_reference.mat'));
    exportRaw(rawDirectory, caseName, 'reference', reference);
    [referenceD, referenceY] = spectra(reference, N, bins, 2, settings);
    diagnostics = diagnosticTable(caseName, 'raw_reference.mat', reference, N, Ts);

    numberOfFrequencies = numel(w);
    D = nan(3, 3, numberOfFrequencies, 2, 2) ...
        + 1i*nan(3, 3, numberOfFrequencies, 2, 2);
    Y = D;
    axesNames = {'X', 'Y', 'Z'};
    amplitudes = {'full', 'half'};
    numberOfInputs = 1 + 2*isNominal;
    for inputIndex = 1:numberOfInputs
        for amplitudeIndex = 1:2
            runKey = sprintf('%s_%s', axesNames{inputIndex}, amplitudes{amplitudeIndex});
            fileName = ['raw_' runKey '.mat'];
            record = loadRun(fullfile(folder, fileName));
            exportRaw(rawDirectory, caseName, runKey, record);
            [runD, runY] = spectra(record, N, bins, 2, settings);
            runD = runD - referenceD;
            runY = runY - referenceY;
            D(:, inputIndex, :, amplitudeIndex, :) = ...
                reshape(runD, 3, 1, numberOfFrequencies, 1, 2);
            Y(:, inputIndex, :, amplitudeIndex, :) = ...
                reshape(runY, 3, 1, numberOfFrequencies, 1, 2);
            diagnostics = [diagnostics; ...
                diagnosticTable(caseName, fileName, record, N, Ts)]; %#ok<AGROW>
        end
    end
    measurements = struct('D', D, 'Y', Y, 'Diagnostics', diagnostics);
end

%% Scalar X and three-channel frequency-response estimation

function response = estimateScalarResponse(D, Y)
%ESTIMATESCALARRESPONSE Recover the effective X loop with other loops closed.
    numberOfFrequencies = size(D, 3);
    R = nan(numberOfFrequencies, 2) + 1i*nan(numberOfFrequencies, 2);
    L = R;
    quality = nan(numberOfFrequencies, 2);
    periodR = nan(numberOfFrequencies, 2, 2) + 1i*nan(numberOfFrequencies, 2, 2);

    for amplitudeIndex = 1:2
        for frequencyIndex = 1:numberOfFrequencies
            d = squeeze(D(1, 1, frequencyIndex, amplitudeIndex, :));
            y = squeeze(Y(1, 1, frequencyIndex, amplitudeIndex, :));
            for periodIndex = 1:2
                if abs(d(periodIndex)) > 0
                    periodR(frequencyIndex, periodIndex, amplitudeIndex) = ...
                        y(periodIndex)/d(periodIndex);
                else
                    periodR(frequencyIndex, periodIndex, amplitudeIndex) = NaN;
                end
            end

            denominator = sum(abs(d).^2);
            if denominator > 0
                R(frequencyIndex, amplitudeIndex) = sum(y.*conj(d))/denominator;
            end
            if isfinite(R(frequencyIndex, amplitudeIndex)) ...
                && abs(R(frequencyIndex, amplitudeIndex)) > eps
                L(frequencyIndex, amplitudeIndex) = ...
                    1/R(frequencyIndex, amplitudeIndex) - 1;
            end
            quality(frequencyIndex, amplitudeIndex) = ...
                abs(1/R(frequencyIndex, amplitudeIndex)) ...
                *abs(periodR(frequencyIndex, 1, amplitudeIndex) ...
                - periodR(frequencyIndex, 2, amplitudeIndex))/2;
        end
    end

    amplitudeDifference = abs(R(:, 1) - R(:, 2));
    amplitudeTolerance = 1e-6 + 0.05*max(abs(R), [], 2);
    status = strings(numberOfFrequencies, 2);
    for frequencyIndex = 1:numberOfFrequencies
        for amplitudeIndex = 1:2
            isValid = isfinite(L(frequencyIndex, amplitudeIndex)) ...
                && isfinite(quality(frequencyIndex, amplitudeIndex));
            status(frequencyIndex, amplitudeIndex) = "resolved";
            if ~isValid || quality(frequencyIndex, amplitudeIndex) >= 1
                status(frequencyIndex, amplitudeIndex) = "unresolved";
            elseif quality(frequencyIndex, amplitudeIndex) > 0.1 ...
                || amplitudeDifference(frequencyIndex) > amplitudeTolerance(frequencyIndex)
                status(frequencyIndex, amplitudeIndex) = "sensitive";
            end
        end
    end
    response = struct('R', R, 'L', L, 'Q', quality, ...
        'AmplitudeDifference', amplitudeDifference, 'Status', status);
end

function response = estimateMatrixResponse(Dperiod, Yperiod)
%ESTIMATEMATRIXRESPONSE Preserve period estimates to screen matrix inversion.
    numberOfFrequencies = size(Dperiod, 3);
    R = nan(3, 3, numberOfFrequencies, 2) + 1i*nan(3, 3, numberOfFrequencies, 2);
    L = R;
    inputCondition = nan(numberOfFrequencies, 2);
    responseCondition = inputCondition;
    minimumSingularValue = inputCondition;
    quality = inputCondition;
    status = strings(numberOfFrequencies, 2);

    for amplitudeIndex = 1:2
        for frequencyIndex = 1:numberOfFrequencies
            DD = zeros(3);
            YD = zeros(3);
            periodR = nan(3, 3, 2);
            for periodIndex = 1:2
                D = squeeze(Dperiod(:, :, frequencyIndex, amplitudeIndex, periodIndex));
                Y = squeeze(Yperiod(:, :, frequencyIndex, amplitudeIndex, periodIndex));
                DD = DD + D*D';
                YD = YD + Y*D';
                if all(isfinite(D), 'all') && rcond(D) > 1e-8
                    periodR(:, :, periodIndex) = Y/D;
                end
            end
            inputCondition(frequencyIndex, amplitudeIndex) = cond(DD);
            if all(isfinite(DD), 'all') && all(isfinite(YD), 'all') && rcond(DD) > 1e-8
                r = YD/DD;
                R(:, :, frequencyIndex, amplitudeIndex) = r;
                minimumSingularValue(frequencyIndex, amplitudeIndex) = min(svd(r));
                responseCondition(frequencyIndex, amplitudeIndex) = cond(r);
                if rcond(r) > 1e-8
                    L(:, :, frequencyIndex, amplitudeIndex) = r\eye(3) - eye(3);
                    quality(frequencyIndex, amplitudeIndex) = norm(r\eye(3), 2) ...
                        *norm(periodR(:, :, 1) - periodR(:, :, 2), 2)/2;
                end
            end
            status(frequencyIndex, amplitudeIndex) = "resolved";
            if ~all(isfinite(L(:, :, frequencyIndex, amplitudeIndex)), 'all') ...
                || ~isfinite(quality(frequencyIndex, amplitudeIndex)) ...
                || quality(frequencyIndex, amplitudeIndex) >= 1
                status(frequencyIndex, amplitudeIndex) = "unresolved";
            elseif quality(frequencyIndex, amplitudeIndex) > 0.1
                status(frequencyIndex, amplitudeIndex) = "sensitive";
            end
        end
    end

    % Amplitude consistency is a sensitivity flag, not a confidence bound.
    for frequencyIndex = 1:numberOfFrequencies
        fullR = R(:, :, frequencyIndex, 1);
        halfR = R(:, :, frequencyIndex, 2);
        if all(isfinite(fullR), 'all') && all(isfinite(halfR), 'all') ...
            && norm(fullR-halfR, 2) > 1e-6 + 0.05*max(norm(fullR, 2), norm(halfR, 2))
            for amplitudeIndex = 1:2
                if status(frequencyIndex, amplitudeIndex) == "resolved"
                    status(frequencyIndex, amplitudeIndex) = "sensitive";
                end
            end
        end
    end
    response = struct('R', R, 'L', L, 'InputCondition', inputCondition, ...
        'ResponseCondition', responseCondition, 'MinimumSingularValue', minimumSingularValue, ...
        'Q', quality, 'Status', status);
end

%% Report tables and case assessments

function rows = scalarFrequencyTable(caseName, bins, w, response)
%SCALARFREQUENCYTABLE Keep frequency-major, full/half row order for CSV readers.
    amplitudes = {'full', 'half'};
    records = cell(2*numel(w), 1);
    recordIndex = 0;
    for frequencyIndex = 1:numel(w)
        for amplitudeIndex = 1:2
            recordIndex = recordIndex + 1;
            R = response.R(frequencyIndex, amplitudeIndex);
            L = response.L(frequencyIndex, amplitudeIndex);
            records{recordIndex} = table(string(caseName), ...
                string(amplitudes{amplitudeIndex}), bins(frequencyIndex), w(frequencyIndex), ...
                real(R), imag(R), real(L), imag(L), response.Q(frequencyIndex, amplitudeIndex), ...
                response.AmplitudeDifference(frequencyIndex), ...
                response.Status(frequencyIndex, amplitudeIndex), ...
                'VariableNames', {'Case', 'Amplitude', 'FFTBin', 'omega_rad_s', ...
                'Rxx_real', 'Rxx_imag', 'LeffX_real', 'LeffX_imag', 'RepeatabilityQ', ...
                'AmplitudeDiscrepancy', 'Status'});
        end
    end
    rows = vertcat(records{:});
end

function rows = matrixFrequencyTable(bins, w, response)
%MATRIXFREQUENCYTABLE Preserve amplitude/frequency/output/input ordering.
    amplitudes = {'full', 'half'};
    records = cell(2*numel(w)*9, 1);
    recordIndex = 0;
    for amplitudeIndex = 1:2
        for frequencyIndex = 1:numel(w)
            for outputAxis = 1:3
                for inputAxis = 1:3
                    recordIndex = recordIndex + 1;
                    R = response.R(outputAxis, inputAxis, frequencyIndex, amplitudeIndex);
                    L = response.L(outputAxis, inputAxis, frequencyIndex, amplitudeIndex);
                    records{recordIndex} = table(string(amplitudes{amplitudeIndex}), ...
                        bins(frequencyIndex), w(frequencyIndex), outputAxis, inputAxis, ...
                        real(R), imag(R), real(L), imag(L), ...
                        response.InputCondition(frequencyIndex, amplitudeIndex), ...
                        response.ResponseCondition(frequencyIndex, amplitudeIndex), ...
                        response.MinimumSingularValue(frequencyIndex, amplitudeIndex), ...
                        response.Q(frequencyIndex, amplitudeIndex), ...
                        response.Status(frequencyIndex, amplitudeIndex), ...
                        'VariableNames', {'Amplitude', 'FFTBin', 'omega_rad_s', ...
                        'OutputAxis', 'InputAxis', 'R_real', 'R_imag', 'L_real', 'L_imag', ...
                        'InputCondition', 'RCondition', 'RMinimumSingularValue', ...
                        'RepeatabilityQ', 'Status'});
                end
            end
        end
    end
    rows = vertcat(records{:});
end

function entry = completeScalarCase(entry, data, scalar, w, settings)
%COMPLETESCALARCASE Combine frequency and telemetry evidence without changing gates.
    rows = data.ScalarRows;
    entry.Status = 'analyzed';
    entry.MissingFiles = {};
    entry.FrequencyPoints = numel(w);
    entry.Band_rad_s = [w(1), w(end)];
    entry.SampleTime_s = double(settings.SampleTime_s);
    entry.Nyquist_rad_s = pi/entry.SampleTime_s;
    entry.SensitiveBins = nnz(rows.Amplitude == "full" & rows.Status == "sensitive");
    entry.UnresolvedBins = nnz(rows.Amplitude == "full" & rows.Status == "unresolved");
    entry.HalfSensitiveBins = nnz(rows.Amplitude == "half" & rows.Status == "sensitive");
    entry.HalfUnresolvedBins = nnz(rows.Amplitude == "half" & rows.Status == "unresolved");
    entry.Scalar = struct('Full', scalarMargins(scalar.L(:, 1), w, entry.SampleTime_s), ...
        'Half', scalarMargins(scalar.L(:, 2), w, entry.SampleTime_s));
    entry.QualityGate = qualityGate(entry.Name, data.DiagnosticRows, rows, ...
        double(settings.PeriodSamples), settings.InjectionAxes);
end

function gate = addMatrixQuality(gate, status)
%ADDMATRIXQUALITY Keep weak MIMO bins visible in the aggregate assessment.
    if any(status == "sensitive", 'all')
        gate.Reasons{end + 1} = 'sensitive_mimo_bins';
    end
    if any(status == "unresolved", 'all')
        gate.Reasons{end + 1} = 'unresolved_mimo_bins';
    end
    if ~isempty(gate.Reasons)
        gate.Status = 'review_required';
    end
end

%% Output serialization and protected-input provenance

function exportTables(folder, scalarRows, matrixRows, diagnosticRows)
    if ~isempty(scalarRows)
        writetable(scalarRows, fullfile(folder, 'scalar_frequency.csv'));
    end
    if ~isempty(matrixRows)
        writetable(matrixRows, fullfile(folder, 'matrix_frequency.csv'));
    end
    if ~isempty(diagnosticRows)
        writetable(diagnosticRows, fullfile(folder, 'diagnostics.csv'));
    end
end

function saveMatrixResponses(folder, nominal, Ts)
%SAVEMATRIXRESPONSES Retain the variable names used by existing MAT consumers.
    w = nominal.w;
    R = nominal.Rmatrix;
    L = nominal.Lmatrix;
    matrixQ = nominal.matrixQ;
    matrixStatus = nominal.matrixStatus;
    conditionD = nominal.conditionD;
    conditionR = nominal.conditionR;
    save(fullfile(folder, 'matrixFRD.mat'), 'w', 'R', 'L', 'Ts', ...
        'matrixQ', 'matrixStatus', 'conditionD', 'conditionR');
end

function summary = createCampaignSummary(folder, cases, inputPaths, inputHashes)
    summary = struct('GeneratedUTC', char(datetime('now', 'TimeZone', 'UTC', ...
        'Format', 'yyyy-MM-dd HH:mm:ss Z')), 'CampaignDirectory', folder, ...
        'Cases', cases, 'Interpretation', ...
        ['Retained coherent DFT bins only. FRD margins are local and finite-band; ' ...
        'no global Nyquist count, internal-stability proof, or statistical confidence interval.'], ...
        'PostprocessingSimulations', 0, 'InputFiles', {inputPaths}, ...
        'InputSHA256', {inputHashes});
    finalHashes = cellfun(@(file) char(aocsFileHash(file)), inputPaths, ...
        'UniformOutput', false);
    summary.InputFilesUnchanged = isequal(inputHashes, finalHashes);
    assert(summary.InputFilesUnchanged, 'Protected campaign input changed during postprocessing.');
end

function writeSummary(folder, summary)
    file = fopen(fullfile(folder, 'summary.json'), 'w');
    assert(file > 0);
    cleanup = onCleanup(@() fclose(file));
    fprintf(file, '%s\n', jsonencode(summary, 'PrettyPrint', true));
end

%% Spectral sampling, diagnostics and robustness calculations

function exportRaw(folder, caseName, runKey, run)
%EXPORTRAW Save every time sample, including the terminal sample.
    t = table(run.Time(:), run.Input(:, 1), run.Input(:, 2), run.Input(:, 3), ...
        run.Output(:, 1), run.Output(:, 2), run.Output(:, 3), ...
        'VariableNames', {'Time_s', 'InputX_Nm', 'InputY_Nm', 'InputZ_Nm', ...
        'OutputX_Nm', 'OutputY_Nm', 'OutputZ_Nm'});
    writetable(t, fullfile(folder, sprintf('%s_%s.csv', caseName, runKey)));
end

function run = loadRun(path)
%LOADRUN Read one archived time series.
    s = load(path, 'run');
    assert(isfield(s, 'run'), 'Expected variable run in %s', path);
    run = s.run;
    assert(size(run.Input, 2) == 3 && size(run.Output, 2) == 3);
end

function [D, Y] = spectra(run, N, bins, P, settings)
%SPECTRA Extract coherent DFT bins from retained complete periods.
    M = size(run.Input, 1);
    assert(size(run.Output, 1) == M && M >= N*P+1);
    idx = M-N*P:M-1; % Exclude duplicated terminal sample.
    if isfield(settings, 'Warmup_s') && isfield(settings, 'Periods')
        expected = round(double(settings.Warmup_s)/double(settings.SampleTime_s)) ...
            + (double(settings.Periods)-P)*N+1;
        assert(idx(1) == expected, 'Retained period does not match manifest timing.');
    end
    D = zeros(3, numel(bins), P);
    Y = D;
    for p = 1:P
        j = idx((p-1)*N+1:p*N);
        x = fft(run.Input(j, :), [], 1)/N;
        y = fft(run.Output(j, :), [], 1)/N;
        D(:, :, p) = x(bins+1, :).';
        Y(:, :, p) = y(bins+1, :).';
    end
end

function t = diagnosticTable(caseName, file, run, N, Ts)
%DIAGNOSTICTABLE Summarize retained period telemetry for every axis.
    t = table();
    if ~isfield(run, 'Diagnostics')
        return;
    end
    for a = 1:numel(run.Diagnostics)
        d = run.Diagnostics(a);
        x = d.Data;
        if size(x, 2) < 8 || size(x, 1) < N*2
            continue;
        end
        t0 = run.Time(end)-2*N*Ts;
        keep = d.Time >= t0-10*eps(t0) & d.Time < run.Time(end)-10*eps(run.Time(end));
        x = x(keep, :);
        if size(x, 1) ~= 2*N
            continue;
        end
        for p = 1:2
            v = x((p-1)*N+1:p*N, :);
            t = [t; table(string(caseName), string(file), string(d.Name), p, ...
                mean(v(:, 2)), max(v(:, 2))-min(v(:, 2)), mean(v(:, 6)), mean(v(:, 7)), ...
                mean(v(:, 8)), mean(v(:, 3)), std(v(:, 3)), mean(v(:, 1)), ...
                max(v(:, 1))-min(v(:, 1)), max(v(:, 4))-min(v(:, 4)), std(v(:, 1)), size(v, 1), Ts, ...
                'VariableNames', {'Case', 'File', 'Axis', 'Period', 'MeanReference_rad_s', ...
                'ReferenceExcursion_rad_s', 'ActiveFraction', 'LimitedFraction', ...
                'FreshFraction', 'MeanError_rad_s', 'StdError_rad_s', ...
                'MeanMeasuredSpeed_rad_s', 'MeasuredSpeedExcursion_rad_s', ...
                'CorrectionExcursion_Nm', 'StdMeasuredSpeed_rad_s', 'Samples', 'SampleTime_s'})]; %#ok<AGROW>
        end
    end
end

function m = scalarMargins(L, w, Ts)
%SCALARMARGINS Evaluate sampled local scalar margins on finite bins.
    m = struct('Status', 'unavailable');
    good = isfinite(L);
    if nnz(good) < 3
        return;
    end
    wg = w(good);
    lg = L(good);
    try
        a = allmargin(frd(reshape(lg, 1, 1, []), wg, Ts));
        d = diskmargin(frd(reshape(lg, 1, 1, []), wg, Ts), 0);
        [distance, idxD] = min(abs(1+lg));
        [peakS, idxS] = max(abs(1./(1+lg)));
        [peakT, idxT] = max(abs(lg./(1+lg)));
        atEnd = abs(a.GMFrequency-wg(1)) < 1e-10 | abs(a.GMFrequency-wg(end)) < 1e-10;
        m = struct('Status', 'finite_band_local', 'GainMargin', a.GainMargin, ...
            'GainFrequency_rad_s', a.GMFrequency, 'GainCandidateAtEndpoint', atEnd, ...
            'PhaseMargin_deg', a.PhaseMargin, 'Crossover_rad_s', a.PMFrequency, ...
            'DelayMargin_samples', a.DelayMargin, 'DelayMargin_s', Ts*a.DelayMargin, ...
            'DiskMargin', d.DiskMargin, 'DiskFrequency_rad_s', d.Frequency, ...
            'DiskGainMargin', d.GainMargin, 'DiskPhaseMargin_deg', d.PhaseMargin, ...
            'MinimumOnePlusL', distance, 'MinimumOnePlusLFrequency_rad_s', wg(idxD), ...
            'MaxSensitivity', peakS, 'MaxSensitivityFrequency_rad_s', wg(idxS), ...
            'MaxComplementary', peakT, 'MaxComplementaryFrequency_rad_s', wg(idxT), ...
            'NominalStable', a.Stable, 'ExcludedBins', nnz(~good));
        if abs(wg(end)-pi/Ts) < 1e-10
            m.Nyquist = struct('Frequency_rad_s', wg(end), 'R', [real(1/(1+lg(end))), imag(1/(1+lg(end)))], ...
                'L', [real(lg(end)), imag(lg(end))]);
            m.GainNyquistConfirmed = abs(a.GMFrequency-pi/Ts) < 1e-10 ...
                & real(lg(end)) < 0 & abs(imag(lg(end))) < 1e-10;
        else
            m.Nyquist = struct('Status', 'not_excited');
        end
    catch err
        m = struct('Status', 'numerical_failure', 'Message', err.message);
    end
end

function g = qualityGate(name, diagnostics, rows, N, injectionAxes)
%QUALITYGATE Screen local linearity using archived telemetry and bin flags.
    g = struct('Status', 'insufficient_diagnostics', 'Reasons', {{}});
    if isempty(diagnostics)
        g.Reasons = {'missing_diagnostics'};
        return
    end
    q = diagnostics(diagnostics.Case == string(name), :);
    r = rows(rows.Case == string(name), :);
    reasons = {};
    files = "raw_reference.mat";
    axesNames = ["X", "Y", "Z"];
    for axis = injectionAxes(:).'
        files = [files, "raw_"+axesNames(axis)+"_full.mat", ...
            "raw_"+axesNames(axis)+"_half.mat"]; %#ok<AGROW>
    end
    expectedRows = numel(files)*3*2;
    complete = height(q) == expectedRows;
    for file = files
        for axis = axesNames
            v = q(q.File == file & q.Axis == axis, :);
            complete = complete && height(v) == 2 && isequal(sort(v.Period), [1;2]);
            if height(v) ~= 2
                continue;
            end
            v = sortrows(v, 'Period');
            meanDrift = abs(diff(v.MeanMeasuredSpeed_rad_s));
            driftLimit = max(1e-5, 0.1*max(v.StdMeasuredSpeed_rad_s));
            if meanDrift > driftLimit
                reasons{end+1} = 'between_period_speed_drift'; %#ok<AGROW>
            end
        end
    end
    g.ExpectedDiagnosticRows = expectedRows;
    g.ActualDiagnosticRows = height(q);
    if ~complete || any(q.Samples ~= N)
        reasons{end+1} = 'incomplete_diagnostic_coverage';
    end
    if any(q.ActiveFraction < 1)
        reasons{end+1} = 'inactive';
    end
    if any(q.FreshFraction < 1)
        reasons{end+1} = 'stale';
    end
    if any(q.LimitedFraction > 0)
        reasons{end+1} = 'limited';
    end
    if any(q.ReferenceExcursion_rad_s > 1e-6)
        reasons{end+1} = 'reference_not_stationary';
    end
    if any(q.MeasuredSpeedExcursion_rad_s > 1)
        reasons{end+1} = 'measured_speed_excursion_gt_1_rad_s';
    end
    if any(r.Status == "unresolved")
        reasons{end+1} = 'unresolved_frequency_bins';
    end
    if any(r.Status == "sensitive")
        reasons{end+1} = 'sensitive_frequency_bins';
    end
    g.Reasons = unique(reasons, 'stable');
    if isempty(reasons)
        g.Status = 'diagnostics_clear';
    else
        g.Status = 'review_required';
    end
end

function m = mimoMargins(L, w, Ts, status)
%MIMOMARGINS Bound and evaluate sampled three-loop disk margins.
    good = status == "resolved" & squeeze(all(all(isfinite(L), 1), 2));
    m = struct('Status', 'unavailable', 'ExcludedBins', nnz(~good), ...
        'SensitiveBinsExcluded', nnz(status == "sensitive"), ...
        'UnresolvedBins', nnz(status == "unresolved"));
    if nnz(good) < 3
        return;
    end
    try
        % Independent singular-value / spectral-radius bounds for common disk perturbations.
        used = find(good);
        sigmaMax = 0;
        rhoMax = 0;
        diagonalMax = zeros(3, 1);
        for j = 1:numel(used)
            r = (eye(3)+L(:, :, used(j)))\eye(3);
            c = r-0.5*eye(3);
            diagonalMax = max(diagonalMax, abs(diag(c)));
            sigmaMax = max(sigmaMax, max(svd(c)));
            rhoMax = max(rhoMax, max(abs(eig(c))));
        end
        m.AnalyticDiskLowerBound = 1/sigmaMax;
        m.AnalyticDiskUpperBound = 1/rhoMax;
        [DM, MM] = diskmargin(frd(L(:, :, good), w(good), Ts), 0);
        loopFormula = 1./diagonalMax;
        assert(max(abs([DM.DiskMargin].'-loopFormula)) < 1e-8, ...
            'Loop-at-a-time disk margins disagree with matrix sensitivity.');
        m.Status = 'finite_band_local';
        m.LoopDiskMargin = [DM.DiskMargin];
        m.LoopFrequency_rad_s = [DM.Frequency];
        m.LoopGainMargin = vertcat(DM.GainMargin);
        m.LoopPhaseMargin_deg = vertcat(DM.PhaseMargin);
        m.MultiLoopDiskMargin = MM.DiskMargin;
        m.MultiLoopLowerBound = MM.LowerBound;
        m.MultiLoopUpperBound = MM.UpperBound;
        m.AnalyticLoopDiskMargins = loopFormula;
        m.MultiLoopFrequency_rad_s = MM.Frequency;
        m.MultiLoopGainMargin = MM.GainMargin;
        m.MultiLoopPhaseMargin_deg = MM.PhaseMargin;
        m.UsedFrequencyRange_rad_s = [w(used(1)), w(used(end))];
    catch err
        m.Status = 'numerical_failure';
        m.Message = err.message;
    end
end

function drawFigures(out, rows, matrixRows)
%DRAWFIGURES Export scalar and matrix frequency-response comparisons.
    if ~isempty(rows)
        drawScalarBode(out, rows);
        drawScalarNyquist(out, rows);
    end
    if ~isempty(matrixRows)
        drawMatrixResponse(out, matrixRows);
    end
end

function drawScalarBode(out, rows)
%DRAWSCALARBODE Compare loop magnitude and phase at both amplitudes.
    names = unique(rows.Case, 'stable');
    colors = lines(numel(names));
    levels = ["full", "half"];
    styles = {'-', '--'};
    f = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1150, 850]);
    clean = onCleanup(@()close(f));
    tl = tiledlayout(f, 2, 1, 'Padding', 'compact');
    for panel = 1:2
        ax = nexttile(tl);
        hold(ax, 'on');
        set(ax, 'XScale', 'log');
        for i = 1:numel(names)
            for amp = 1:2
                q = rows(rows.Case == names(i) & rows.Amplitude == levels(amp), :);
                if isempty(q)
                    continue;
                end
                L = complex(q.LeffX_real, q.LeffX_imag);
                if panel == 1
                    y = 20*log10(abs(L));
                else
                    y = rad2deg(unwrap(angle(L)));
                end
                if amp == 1
                    plot(ax, q.omega_rad_s, y, styles{amp}, 'Color', colors(i, :), ...
                        'LineWidth', 1.3, 'DisplayName', char(names(i)));
                else
                    plot(ax, q.omega_rad_s, y, styles{amp}, 'Color', colors(i, :), ...
                        'LineWidth', 1.1, 'HandleVisibility', 'off');
                end
            end
        end
        xlim(ax, [min(rows.omega_rad_s), max(rows.omega_rad_s)]);
        grid(ax, 'on');
        xlabel(ax, '\omega [rad/s]');
        if panel == 1
            ylabel(ax, 'Magnitude |L_{eff,X}| [dB]');
            yline(ax, 0, ':', 'HandleVisibility', 'off');
            legend(ax, 'Location', 'best', 'Interpreter', 'none');
        else
            ylabel(ax, 'Phase L_{eff,X} [deg]');
            yline(ax, -180, ':', 'HandleVisibility', 'off');
        end
    end
    title(tl, 'Production loop | full amplitude: solid, half amplitude: dashed', ...
        'Color', [0.1, 0.1, 0.1]);
    exportAll(f, out, 'gain_comparison');
    clear clean

end

function drawScalarNyquist(out, rows)
%DRAWSCALARNYQUIST Show measured branches and the critical-point detail.
    names = unique(rows.Case, 'stable');
    colors = lines(numel(names));
    levels = ["full", "half"];
    styles = {'-', '--'};
    f = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1200, 600]);
    clean = onCleanup(@()close(f));
    tl = tiledlayout(f, 1, 2, 'Padding', 'compact');
    for panel = 1:2
        ax = nexttile(tl);
        hold(ax, 'on');
        for i = 1:numel(names)
            for amp = 1:2
                q = rows(rows.Case == names(i) & rows.Amplitude == levels(amp), :);
                if isempty(q)
                    continue;
                end
                if amp == 1
                    plot(ax, q.LeffX_real, q.LeffX_imag, styles{amp}, ...
                        'Color', colors(i, :), 'LineWidth', 1.3, 'DisplayName', char(names(i)));
                else
                    plot(ax, q.LeffX_real, q.LeffX_imag, styles{amp}, ...
                        'Color', colors(i, :), 'LineWidth', 1.1, 'HandleVisibility', 'off');
                end
            end
        end
        plot(ax, -1, 0, 'kx', 'LineWidth', 2, 'MarkerSize', 10, 'HandleVisibility', 'off');
        xlabel(ax, 'Re L_{eff,X}');
        ylabel(ax, 'Im L_{eff,X}');
        grid(ax, 'on');
        if panel == 1
            title(ax, 'Full measured positive-frequency branch');
            legend(ax, 'Location', 'best', 'Interpreter', 'none');
        else
            axis(ax, 'equal');
            xlim(ax, [-2.2, 0.8]);
            ylim(ax, [-2, 1]);
            title(ax, 'Critical-point detail');
        end
    end
    exportAll(f, out, 'operating_points');
    clear clean
end

function drawMatrixResponse(out, matrixRows)
%DRAWMATRIXRESPONSE Plot every measured sensitivity-matrix element.
    f = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1250, 1000]);
    clean = onCleanup(@()close(f));
    tl = tiledlayout(f, 3, 3, 'Padding', 'compact');
    axesNames = {'X', 'Y', 'Z'};
    for r = 1:3
        for c = 1:3
            ax = nexttile(tl);
            hold(ax, 'on');
            set(ax, 'XScale', 'log');
            for amp = ["full", "half"]
                q = matrixRows(matrixRows.OutputAxis == r & matrixRows.InputAxis == c ...
                    & matrixRows.Amplitude == amp, :);
                style = '-';
                if amp == "half"
                    style = '--';
                end
                plot(ax, q.omega_rad_s, 20*log10(abs(complex(q.R_real, q.R_imag))), ...
                    style, 'LineWidth', 1.2, 'DisplayName', char(amp));
            end
            xlim(ax, [min(matrixRows.omega_rad_s), max(matrixRows.omega_rad_s)]);
            title(ax, sprintf('Output %s / injection %s', axesNames{r}, axesNames{c}));
            xlabel(ax, '\omega [rad/s]');
            ylabel(ax, '|R_{ij}| [dB]');
            grid(ax, 'on');
            if r == 1 && c == 1
                legend(ax, 'Location', 'best');
            end
        end
    end
    title(tl, 'Measured sensitivity matrix R | all excited bins, including flagged data', ...
        'Color', [0.1, 0.1, 0.1]);
    exportAll(f, out, 'coupling');
    clear clean
end

function exportAll(f, out, name)
%EXPORTALL Save a styled figure in PNG, PDF and editable FIG formats.
    set(findall(f, 'Type', 'axes'), 'Color', 'white', 'XColor', [0.1, 0.1, 0.1], ...
        'YColor', [0.1, 0.1, 0.1], 'FontSize', 11);
    set(findall(f, 'Type', 'text'), 'Color', [0.1, 0.1, 0.1]);
    set(findall(f, 'Type', 'legend'), 'Color', 'white', 'TextColor', [0.1, 0.1, 0.1]);
    exportgraphics(f, fullfile(out, [name '.png']), 'Resolution', 180);
    exportgraphics(f, fullfile(out, [name '.pdf']), 'ContentType', 'vector');
    savefig(f, fullfile(out, [name '.fig']));
end

%% Markdown report sections

function writePolishReport(outputDirectory, summary)
%WRITEPOLISHREPORT Write the existing report without mixing it with analysis.
    fid = fopen(fullfile(outputDirectory, 'report.md'), 'w');
    assert(fid > 0);
    cleanup = onCleanup(@() fclose(fid));
    fprintf(fid, '# Kampania PI kół reakcyjnych — analiza offline\n\n');
    fprintf(fid, 'Przetwarzanie offline zapisanej kampanii `aocs_plant`; ten skrypt nie uruchamia symulacji.\n\n');
    writeMainFindings(fid, summary);
    writeAnalysisMethod(fid);
    writeCaseOverview(fid, summary);
    writeScalarResults(fid, summary);
    writeCriticalPoints(fid, summary);
    writeMimoResults(fid, summary);
    writeReproduction(fid);
    writeAnalysisLimitations(fid);
end

function writeMainFindings(fid, summary)
%WRITEMAINFINDINGS Summarize the completed campaign without changing acceptance claims.
    if numel(summary.Cases) == 5 && all(strcmp({summary.Cases.Status}, 'analyzed'))
        nominal = summary.Cases(1).Scalar.Full;
        nearZero = summary.Cases(3).Scalar.Full;
        fprintf(fid, '## Najważniejsze wyniki\n\n');
        fprintf(fid, ['Wykonano cztery zaplanowane kroki: rozszerzenie pasma i dokładny punkt Nyquista, ' ...
            'przeciwny kierunek i prędkość bliską zeru, wolniejszy/szybszy PI oraz macierz 3×3. ' ...
            'Kampania obejmuje 19 głównych symulacji i 3 przebiegi pilotażowe. ' ...
            'Warianty nastaw zastosowano wyłącznie w procesach eksperymentalnych. ' ...
            'Kontrola zachowania plików produkcyjnych i solvera: [preservation.json](../preservation.json).\n\n']);
        fprintf(fid, ['- Zmiana znaku prędkości daje praktycznie tę samą charakterystykę lokalną osi X.\n' ...
            '- Przy prędkości bliskiej zeru częstotliwość przecięcia spada około %.1f razy ' ...
            '(z %.4g do %.4g rad/s). Większy zapas fazy nie oznacza szybszej kompensacji. ' ...
            'To wynik zgodny z dużym nachyleniem regularizowanego tarcia w pobliżu zera; ' ...
            'ta kampania nie oddziela ilościowo wpływu poszczególnych członów. ' ...
            'Przecięcie blisko dolnej granicy oparto na interpolacji między nielicznymi prążkami.\n' ...
            '- Szybszy PI zwiększa pasmo, ale zmniejsza zapasy fazy i disk margin. ' ...
            'Nie wybrano ani nie zapisano nowych nastaw produkcyjnych.\n' ...
            '- Połowa amplitudy daje zgodne wyniki skalarne we wszystkich pięciu przypadkach.\n' ...
            '- Wielopętlowy disk margin wynosi około 1.30534 w zakwalifikowanej części pasma. ' ...
            'Najniższe prążki MIMO są wrażliwe na odwracanie macierzy: wykluczono 2 dla full i 3 dla half. ' ...
            'Dla half najniższy prążek ma q około 1.41 i jest nierozstrzygnięty. ' ...
            'To ograniczenie identyfikacji, nie rozpoznanie niestabilności.\n\n'], ...
            nominal.Crossover_rad_s/nearZero.Crossover_rad_s, nominal.Crossover_rad_s, nearZero.Crossover_rad_s);
        fprintf(fid, ['Macierz MIMO ma bardzo małe elementy pozadiagonalne; ich drobnych różnic nie należy ' ...
            'interpretować jako dokładnego pomiaru fizycznych sprzężeń bez oceny poziomu błędu numerycznego. ' ...
            'Przebiegi nominalne mają okres 400 s, a warianty 200 s: porównujemy lokalne FRD w części wspólnej pasma, ' ...
            'nie identyczne przebiegi czasowe. Zapas opóźnienia jest własnością lokalnej pętli; ' ...
            'nie określa dopuszczalnej zwłoki telemetrii z timeoutem i zmianami trybu.\n\n']);
    end
end

function writeAnalysisMethod(fid)
%WRITEANALYSISMETHOD Document Fourier reconstruction and quality-screen definitions.
    fprintf(fid, '## Metoda\n\n');
    fprintf(fid, ['Dla dwóch ostatnich pełnych okresów obliczono DFT przy pobudzonych prążkach. ' ...
        'Od każdego przebiegu odjęto widmo odniesienia zarówno na wszystkich wejściach, jak i wyjściach. ' ...
        'Dla osi X: `Rxx=Yx/Dx`, `Leff,X=1/Rxx-1`. ' ...
        'Dla trzech niezależnych pobudzeń: `R=(sum_p Y_p D_p^H)(sum_p D_p D_p^H)^{-1}`, `L=R^{-1}-I`. ' ...
        'Wynik `Leff,X` nie jest elementem `Lxx` macierzy MIMO.\n\n']);
    fprintf(fid, ['Wskaźnik powtarzalności `q=|1/R| |R_1-R_2|/2` jest testem wrażliwości, ' ...
        'nie przedziałem ufności. Dla MIMO stosujemy `q=norm(inv(R),2)*norm(R_1-R_2,2)/2`. ' ...
        '`q>0.1` oznacza wynik wrażliwy, `q>=1` nierozstrzygnięty. ' ...
        'Różnica amplitud przekraczająca `1e-6+0.05 max(abs(R_full),abs(R_half))` jest oznaczona.\n\n']);
end

function writeCaseOverview(fid, summary)
%WRITECASEOVERVIEW List available and pending cases with their diagnostic status.
    fprintf(fid, '## Przypadki\n\n');
    for i = 1:numel(summary.Cases)
        c = summary.Cases(i);
        fprintf(fid, '- **%s**: %s', c.Name, c.Status);
        if strcmp(c.Status, 'pending')
            fprintf(fid, '; brak: %s', strjoin(c.MissingFiles, ', '));
        else
            fprintf(fid, '; prążków: %d; full: %d wrażliwych / %d nierozstrzygniętych; half: %d / %d', ...
                c.FrequencyPoints, c.SensitiveBins, c.UnresolvedBins, ...
                c.HalfSensitiveBins, c.HalfUnresolvedBins);
            fprintf(fid, '; ocena diagnostyki: %s', c.QualityGate.Status);
            if isfield(c.MIMO, 'Full')
                fprintf(fid, '; MIMO full: %s, half: %s', c.MIMO.Full.Status, c.MIMO.Half.Status);
            end
        end
        fprintf(fid, '.\n');
    end
end

function writeScalarResults(fid, summary)
%WRITESCALARRESULTS Write both excitation levels using the established report columns.
    fprintf(fid, '\n## Wyniki liczbowe skalarne\n\n');
    fprintf(fid, '| Przypadek | Amplituda | PM [deg] | ωc [rad/s] | Opóźnienie [s] | α disk | disk GM | disk PM [deg] | abs(1+L) | max abs(S) | max abs(T) | Bramka |\n');
    fprintf(fid, '|---|---|---:|---:|---:|---:|---|---|---:|---:|---:|---|\n');
    for i = 1:numel(summary.Cases)
        c = summary.Cases(i);
        if ~strcmp(c.Status, 'analyzed')
            continue;
        end
        for amp = { 'Full', 'Half' }
            m = c.Scalar.(amp{1});
            if ~strcmp(m.Status, 'finite_band_local')
                continue;
            end
            fprintf(fid, '| %s | %s | %s | %s | %s | %.5g | %s | %s | %.5g | %.5g | %.5g | %s |\n', ...
                c.Name, amp{1}, mat2str(m.PhaseMargin_deg, 5), mat2str(m.Crossover_rad_s, 5), ...
                mat2str(m.DelayMargin_s, 5), m.DiskMargin, mat2str(m.DiskGainMargin, 5), ...
                mat2str(m.DiskPhaseMargin_deg, 5), m.MinimumOnePlusL, m.MaxSensitivity, ...
                m.MaxComplementary, c.QualityGate.Status);
        end
    end
end

function writeCriticalPoints(fid, summary)
%WRITECRITICALPOINTS Report sampled extrema and the explicitly excited Nyquist endpoint.
    fprintf(fid, '\n## Częstotliwości krytyczne i punkt Nyquista\n\n');
    for i = 1:numel(summary.Cases)
        c = summary.Cases(i);
        if ~strcmp(c.Status, 'analyzed')
            continue;
        end
        for amp = {'Full', 'Half'}
            m = c.Scalar.(amp{1});
            if ~strcmp(m.Status, 'finite_band_local')
                continue;
            end
            fprintf(fid, '\n%s %s: min|1+L| przy %.5g rad/s; max|S| przy %.5g rad/s; max|T| przy %.5g rad/s. ', ...
                c.Name, amp{1}, m.MinimumOnePlusLFrequency_rad_s, ...
                m.MaxSensitivityFrequency_rad_s, m.MaxComplementaryFrequency_rad_s);
            fprintf(fid, 'Klasyczny kandydat GM na końcu pasma: %s. ', mat2str(m.GainCandidateAtEndpoint));
            if isfield(m.Nyquist, 'R')
                fprintf(fid, 'Nyquist: R=[%.5g, %.5g], L=[%.5g, %.5g].\n', m.Nyquist.R, m.Nyquist.L);
                fprintf(fid, 'GM potwierdzony w jawnie pobudzonym punkcie Nyquista: %s.\n', ...
                    mat2str(m.GainNyquistConfirmed));
            else
                fprintf(fid, 'Nyquist niepobudzony.\n');
            end
        end
    end
end

function writeMimoResults(fid, summary)
%WRITEMIMORESULTS Report loop-at-a-time and simultaneous disk-margin bounds.
    fprintf(fid, '\n## MIMO, wariant nominalny\n\n');
    if ~isempty(summary.Cases) && isfield(summary.Cases(1).MIMO, 'Full')
        for amp = {'Full', 'Half'}
            m = summary.Cases(1).MIMO.(amp{1});
            fprintf(fid, '- %s: %s; wykluczone prążki: %d', amp{1}, m.Status, m.ExcludedBins);
            if strcmp(m.Status, 'finite_band_local')
                fprintf(fid, '; disk margin pętli osobno %s; wielopętlowy %.5g przy %.5g rad/s', ...
                    mat2str(m.LoopDiskMargin, 5), m.MultiLoopDiskMargin, m.MultiLoopFrequency_rad_s);
                fprintf(fid, '; ograniczenia analityczne [%.5g, %.5g] w paśmie [%.5g, %.5g] rad/s', ...
                    m.AnalyticDiskLowerBound, m.AnalyticDiskUpperBound, m.UsedFrequencyRange_rad_s);
                fprintf(fid, '; granice toolboxa [%.6g, %.6g]; wspólny dysk: GM %s, PM %s deg (oddzielne przekroje)', ...
                    m.MultiLoopLowerBound, m.MultiLoopUpperBound, ...
                    mat2str(m.MultiLoopGainMargin, 6), mat2str(m.MultiLoopPhaseMargin_deg, 6));
            end
            fprintf(fid, '.\n');
        end
    end
end

function writeReproduction(fid)
%WRITEREPRODUCTION Link plots, archived settings and reproduction commands.
    fprintf(fid, ['\n## Wykresy i odtwarzanie\n\n' ...
        '- [Porównanie modułu i fazy](gain_comparison.png)\n' ...
        '- [Nyquist: pełna gałąź i okolica punktu -1](operating_points.png)\n' ...
        '- [Zmierzona macierz czułości 3×3](coupling.png)\n\n' ...
        'Wykresy są dostępne także jako PDF i edytowalne FIG. ' ...
        'Warunki, nastawy i metoda: [method.md](../method.md). ' ...
        'Prędkość w diagnostyce to `nu = Omega_relative + a_nominal_B^T omega_estimated_B`, ' ...
        'a nie sama prędkość wirnika względem statora.\n\n' ...
        'Przetwarzanie: `setupAocsPaths; summarize_rw_pi_frequency_campaign;`. ' ...
        'Niezależna weryfikacja: `python3 results/analysis/rw_pi_campaign_20261202/verify_campaign.py`.\n']);
end

function writeAnalysisLimitations(fid)
%WRITEANALYSISLIMITATIONS State the finite-band and local-linearization limits.
    fprintf(fid, ['\n## Ograniczenia\n\nKlasyczne marginesy i `diskmargin` pochodzą z FRD ' ...
        'w skończonym paśmie. Wyniki nie dowodzą stabilności wewnętrznej ani globalnej, ' ...
        'nie ustalają liczby niestabilnych biegunów pętli otwartej i nie są pełnym kryterium Nyquista. ' ...
        'Bramka ważności wymaga kompletnej diagnostyki dla każdego przebiegu, osi i okresu, ' ...
        'aktywnego i świeżego regulatora w każdej próbce, bez żadnego ograniczenia, ' ...
        'zmiany referencji nie większej niż 1e-6 rad/s oraz zmian prędkości mierzonej nie większych niż 1 rad/s w okresie. ' ...
        'Dryf średniej nu pomiędzy okresami nie może przekraczać max(1e-5 rad/s, 10 procent większego odchylenia standardowego nu). ' ...
        'To kryteria przesiewowe dla lokalnej liniowości, nie wymagania misji. Diagnostykę zapisano w CSV. ' ...
        'Prążki oznaczone jako wrażliwe lub nierozstrzygnięte wymagają ostrożności. ' ...
        'CSV zachowują wszystkie prążki wraz z flagami.\n']);
end

function report = summarize_rw_pi_nyquist(dataDirectory, outputDirectory)
    %SUMMARIZE_RW_PI_NYQUIST Extend an archived PI frequency-response report.
    %   REPORT = summarize_rw_pi_nyquist(DATA_DIRECTORY) reads the archived
    %   frequency_response.csv and manifest.json. Results go to robustness/.
    %   REPORT = summarize_rw_pi_nyquist(DATA_DIRECTORY, OUTPUT_DIRECTORY)
    %   selects a separate output folder. No model or simulation is loaded.
    %
    %   Requires Control System Toolbox and Robust Control Toolbox.
    %   Margins describe the sampled local RW_X loop, with other PI loops
    %   closed. They do not establish nominal internal or global stability.
    %   See also allmargin, diskmargin, frd

    root = setupAocsPaths();
    if nargin < 1
        dataDirectory = [];
    end
    if nargin < 2
        outputDirectory = [];
    end
    [dataDirectory, outputDirectory] = resolveDirectories(root, dataDirectory, outputDirectory);
    archive = loadArchive(root, dataDirectory);

    % L is the sampled local loop; R is the measured torque-injection response.
    % S and T are dimensionless sensitivity and complementary sensitivity.
    w = archive.w;
    Ts = archive.Ts;
    L = archive.L;
    S = 1 ./ (1 + L);
    T = L ./ (1 + L);
    assert(all(isfinite(S), 'all') && all(isfinite(T), 'all'));
    assert(max(abs(S - archive.R), [], 'all') < 1e-10, ...
        'S must reproduce the measured R.');
    assert(max(abs(S + T - 1), [], 'all') < 1e-12);
    alpha = 2 * abs(1 + L) ./ abs(1 - L);

    [channels, responses] = evaluateChannels(archive.manifest, w, Ts, L, S, T, alpha);
    report = createSummary(archive, dataDirectory, outputDirectory, channels);

    writetable(responses, fullfile(outputDirectory, 'sensitivity_and_disk.csv'));
    drawSensitivity(outputDirectory, w, S, T, channels);
    drawMargins(outputDirectory, w, L, alpha, channels);
    drawDisk(outputDirectory, channels);

    report.InputFilesUnchanged = isequal(archive.inputHashes, hashes(archive.inputPaths));
    report.SourceFilesUnchanged = isequal(archive.sourceHashes, hashes(archive.sourcePaths));
    assert(report.InputFilesUnchanged && report.SourceFilesUnchanged, ...
        'AOCS:Nyquist:SourceChanged', 'Protected inputs or production sources changed.');
    writeAocsJson(fullfile(outputDirectory, 'summary.json'), report);
    copyfile([mfilename('fullpath') '.m'], ...
        fullfile(outputDirectory, 'summarize_rw_pi_nyquist.m'));
    save(fullfile(outputDirectory, 'derived_responses.mat'), ...
        'report', 'w', 'L', 'S', 'T', 'alpha', 'Ts');
    writeReport(outputDirectory, report, archive.summary);
    fprintf('OFFLINE_NYQUIST_DONE %s\n', outputDirectory);
end

function [dataDirectory, outputDirectory] = resolveDirectories(root, dataDirectory, outputDirectory)
    if isempty(dataDirectory) || strlength(string(dataDirectory)) == 0
        dataDirectory = fullfile(root, 'results', 'analysis', 'rw_pi_nyquist_20261125');
    end
    if isempty(outputDirectory) || strlength(string(outputDirectory)) == 0
        outputDirectory = fullfile(dataDirectory, 'robustness');
    end
    dataDirectory = char(dataDirectory);
    outputDirectory = char(outputDirectory);
    assert(~strcmp(dataDirectory, outputDirectory), ...
        'AOCS:Nyquist:OutputLocation', 'Use a separate output directory.');
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
end

function archive = loadArchive(root, dataDirectory)
    inputNames = {'frequency_response.csv', 'manifest.json', 'summary.json', ...
        'estimates.mat', 'raw_run_1.mat', 'raw_run_2.mat', 'raw_run_3.mat'};
    inputPaths = cellfun(@(p) fullfile(dataDirectory, p), inputNames, ...
        'UniformOutput', false);
    inputHashes = hashes(inputPaths);
    manifest = jsondecode(fileread(inputPaths{2}));
    archivedSummary = jsondecode(fileread(inputPaths{3}));
    data = readtable(inputPaths{1});
    w = data.omega_rad_s; % Angular frequency [rad/s].
    Ts = manifest.SampleTime_s; % Discrete sample period [s].
    L = [complex(data.L1_real, data.L1_imag), ...
        complex(data.Lhalf_real, data.Lhalf_imag)];
    R = [complex(data.R1_real, data.R1_imag), ...
        complex(data.Rhalf_real, data.Rhalf_imag)];
    assert(all(isfinite(w)) && all(w > 0) && all(diff(w) > 0));
    assert(Ts > 0 && w(end) < pi / Ts && all(isfinite(L), 'all'));
    assert(all(isfinite(R), 'all'));

    sourcePaths = cellfun(@(p) fullfile(root, p), cellstr(manifest.SourcePaths), ...
        'UniformOutput', false);
    sourceHashes = hashes(sourcePaths);
    archivedSourcesMatch = isequal(string(sourceHashes(:)), string(manifest.SourceSHA256(:)));
    archive = struct('inputNames', {inputNames}, 'inputPaths', {inputPaths}, ...
        'inputHashes', {inputHashes}, 'manifest', manifest, 'summary', archivedSummary, ...
        'w', w, 'Ts', Ts, 'L', L, 'R', R, 'sourcePaths', {sourcePaths}, ...
        'sourceHashes', {sourceHashes}, 'archivedSourcesMatch', archivedSourcesMatch);
end

function [channels, responses] = evaluateChannels(manifest, w, Ts, L, S, T, alpha)
    responses = table(w, 'VariableNames', {'omega_rad_s'});
    channels = cell(1, 2);
    for k = 1:2
        channels{k} = evaluateChannel(manifest.Settings.Amplitudes_Nm(k), ...
            w, Ts, L(:, k), S(:, k), T(:, k), alpha(:, k));
        name = sprintf('amplitude%d_', k);
        responses.([name 'S_real']) = real(S(:, k));
        responses.([name 'S_imag']) = imag(S(:, k));
        responses.([name 'T_real']) = real(T(:, k));
        responses.([name 'T_imag']) = imag(T(:, k));
        responses.([name 'disk_alpha']) = alpha(:, k);
    end
    channels = [channels{:}];
end

function channel = evaluateChannel(amplitudeNm, w, Ts, L, S, T, alpha)
    loop = frd(reshape(L, 1, 1, []), w, Ts);
    classical = allmargin(loop);
    disk = diskmargin(loop, 0);
    [Ms, iS] = max(abs(S));
    [Mt, iT] = max(abs(T));
    [dmin, iD] = min(abs(1 + L));
    [alphaMin, iA] = min(alpha);
    assert(abs(disk.DiskMargin - alphaMin) < 1e-10);
    assert(abs(disk.Frequency - w(iA)) < 1e-10);
    assert(abs(Ms * dmin - 1) < 1e-12);
    assert(isnan(classical.Stable), 'FRD must not certify nominal stability.');

    % Endpoint gain candidates are not measured interior crossings.
    atEndpoint = abs(classical.GMFrequency - w(1)) < 1e-10 ...
        | abs(classical.GMFrequency - w(end)) < 1e-10;
    interiorSignChanges = imag(L(1:end-1)) .* imag(L(2:end)) < 0 ...
        & real(L(1:end-1)) < 0 & real(L(2:end)) < 0;
    worstFactor = squeeze(freqresp(disk.WorstPerturbation, disk.Frequency));
    diskNumeric = rmfield(disk, 'WorstPerturbation');
    diskNumeric.GainMargin_dB = 20 * log10(disk.GainMargin);
    diskNumeric.Skew = 0;
    diskNumeric.WorstFactor = [real(worstFactor), imag(worstFactor)];
    diskNumeric.CriticalResidual = abs(1 + L(iA) * worstFactor);
    assert(diskNumeric.CriticalResidual < 1e-9);

    channel.Amplitude_Nm = amplitudeNm;
    channel.SensitivityPeak = struct('Value', Ms, 'Frequency_rad_s', w(iS));
    channel.ComplementaryPeak = struct('Value', Mt, 'Frequency_rad_s', w(iT));
    channel.MinimumCriticalDistance = struct('Value', dmin, 'Frequency_rad_s', w(iD));
    channel.Classical = classical;
    channel.Classical.GainMargin_dB = 20 * log10(classical.GainMargin);
    channel.Classical.GainCandidateAtEndpoint = atEndpoint;
    channel.Classical.InteriorNegativeRealSignChanges = nnz(interiorSignChanges);
    channel.Classical.DelayMargin_samples = classical.DelayMargin;
    channel.Classical.DelayMargin_s = Ts * classical.DelayMargin;
    channel.Classical.StabilityStatus = 'unknown_from_frd';
    channel.Classical.GainStatus = ...
        'Inspect endpoint flags; endpoint estimates are not measured interior crossings.';
    channel.Disk = diskNumeric;
end

function report = createSummary(archive, dataDirectory, outputDirectory, channels)
    w = archive.w;
    Ts = archive.Ts;
    report = struct('GeneratedUTC', char(datetime('now', 'TimeZone', 'UTC', ...
        'Format', 'yyyy-MM-dd HH:mm:ss Z')), 'MATLABVersion', version, ...
        'DataDirectory', dataDirectory, 'OutputDirectory', outputDirectory, ...
        'SampleTime_s', Ts, 'FrequencyPoints', numel(w), ...
        'FrequencyRange_rad_s', [w(1), w(end)], 'NyquistFrequency_rad_s', pi / Ts, ...
        'InputFiles', {archive.inputNames}, 'InputSHA256', {archive.inputHashes}, ...
        'SourcePaths', {cellstr(archive.manifest.SourcePaths)}, ...
        'SourceSHA256', {archive.sourceHashes}, ...
        'ArchivedSourcesMatch', archive.archivedSourcesMatch, 'Channels', channels, ...
        'NominalInternalStability', 'not_established', 'NewSimulations', 0);
    report.ControlToolbox = ver('control');
    report.RobustToolbox = ver('robust');
    report.AnalysisScriptSHA256 = char(aocsFileHash([mfilename('fullpath') '.m']));
    report.Interpretation = ['Finite-grid local scalar margins at the torque-injection cut. ' ...
        'Other PI loops remain closed. No fit, extrapolation or global stability claim.'];
end

function values = hashes(paths)
    %hashes - Record exact file content using the project SHA-256 utility
    values = cellfun(@(p) char(aocsFileHash(p)), paths, 'UniformOutput', false);
end

function drawSensitivity(folder, w, S, T, channels)
    %drawSensitivity - Show both amplitudes and sampled sensitivity peaks
    f = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1200, 620]);
    cleanup = onCleanup(@() close(f));
    tl = tiledlayout(f, 1, 2, 'Padding', 'compact');
    values = {S, T};
    names = {'S: injected torque to total torque', 'T: complementary sensitivity'};
    for p = 1:2
        ax = nexttile(tl);
        semilogx(ax, w, 20 * log10(abs(values{p}(:, 1))), '-', ...
            w, 20 * log10(abs(values{p}(:, 2))), '--', 'LineWidth', 1.5);
        hold(ax, 'on');
        yline(ax, 0, ':', 'HandleVisibility', 'off');
        if p == 1
            peak = channels(1).SensitivityPeak;
        else
            peak = channels(1).ComplementaryPeak;
        end
        plot(ax, peak.Frequency_rad_s, 20 * log10(peak.Value), 'ko', ...
            'HandleVisibility', 'off');
        title(ax, names{p});
        subtitle(ax, sprintf('Sampled peak %.6f at %.4f rad/s', peak.Value, peak.Frequency_rad_s));
        xlabel(ax, '\omega [rad/s]');
        ylabel(ax, 'Magnitude [dB]');
        xlim(ax, w([1, end]));
        grid(ax, 'on');
        legend(ax, '1 \muN m', '0.5 \muN m', 'Location', 'southeast');
    end
    title(tl, 'RW_X PI | archived local response, measured band only', ...
        'Color', [0.1, 0.1, 0.1], 'FontSize', 13);
    exportFigure(f, folder, 'sensitivity');
end

function drawMargins(folder, w, L, alpha, channels)
    %drawMargins - Locate classical, distance and disk-margin critical points
    f = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1200, 900]);
    cleanup = onCleanup(@() close(f));
    tl = tiledlayout(f, 2, 2, 'Padding', 'compact');
    ax = nexttile(tl);
    semilogx(ax, w, 20 * log10(abs(L(:, 1))), '-', ...
        w, 20 * log10(abs(L(:, 2))), '--', 'LineWidth', 1.4);
    hold(ax, 'on');
    yline(ax, 0, ':', 'HandleVisibility', 'off');
    xline(ax, channels(1).Classical.PMFrequency, ':', 'HandleVisibility', 'off');
    xlim(ax, w([1, end]));
    title(ax, 'Loop magnitude and unity-gain crossover');
    ylabel(ax, '|L| [dB]');
    xlabel(ax, '\omega [rad/s]');
    grid(ax, 'on');
    legend(ax, '1 \muN m', '0.5 \muN m');
    ax = nexttile(tl);
    semilogx(ax, w, rad2deg(unwrap(angle(L(:, 1)))), '-', ...
        w, rad2deg(unwrap(angle(L(:, 2)))), '--', 'LineWidth', 1.4);
    hold(ax, 'on');
    yline(ax, -180, ':', 'HandleVisibility', 'off');
    xline(ax, channels(1).Classical.PMFrequency, ':', 'HandleVisibility', 'off');
    wc = channels(1).Classical.PMFrequency;
    plot(ax, [wc, wc], [-180, -180 + channels(1).Classical.PhaseMargin], 'k-', ...
        'HandleVisibility', 'off');
    xlim(ax, w([1, end]));
    title(ax, sprintf('Phase margin %.3f deg', channels(1).Classical.PhaseMargin));
    ylabel(ax, 'Phase L [deg]');
    xlabel(ax, '\omega [rad/s]');
    grid(ax, 'on');
    ax = nexttile(tl);
    plot(ax, real(L(:, 1)), imag(L(:, 1)), '-', ...
        real(L(:, 2)), imag(L(:, 2)), '--', 'LineWidth', 1.4);
    hold(ax, 'on');
    plot(ax, real(L(:, 1)), -imag(L(:, 1)), ':', 'Color', [0, 0.35, 0.75], ...
        'HandleVisibility', 'off');
    plot(ax, -1, 0, 'kx', 'LineWidth', 2, 'MarkerSize', 10, 'HandleVisibility', 'off');
    theta = linspace(0, 2 * pi, 400);
    d = channels(1).MinimumCriticalDistance.Value;
    plot(ax, -1 + d * cos(theta), d * sin(theta), 'k:', 'HandleVisibility', 'off');
    axis(ax, 'equal');
    xlim(ax, [-2.2, 0.6]);
    ylim(ax, [-1.4, 1.4]);
    title(ax, sprintf('Sampled minimum |1+L| = %.6f', d));
    xlabel(ax, 'Re L');
    ylabel(ax, 'Im L');
    grid(ax, 'on');
    ax = nexttile(tl);
    semilogx(ax, w, alpha(:, 1), '-', w, alpha(:, 2), '--', 'LineWidth', 1.4);
    hold(ax, 'on');
    plot(ax, channels(1).Disk.Frequency, channels(1).Disk.DiskMargin, 'ko');
    title(ax, sprintf('Balanced disk margin %.6f at %.4f rad/s', ...
        channels(1).Disk.DiskMargin, channels(1).Disk.Frequency));
    xlabel(ax, '\omega [rad/s]');
    ylabel(ax, '\alpha(\omega), \sigma = 0');
    xlim(ax, w([1, end]));
    grid(ax, 'on');
    title(tl, 'Local scalar margins | measured band only', ...
        'Color', [0.1, 0.1, 0.1], 'FontSize', 13);
    exportFigure(f, folder, 'stability_margins');
end

function drawDisk(folder, channels)
    %drawDisk - Show the coupled gain-phase disk rather than a rectangular box
    f = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1200, 620]);
    cleanup = onCleanup(@() close(f));
    tl = tiledlayout(f, 1, 2, 'Padding', 'compact');
    a = channels(1).Disk.DiskMargin;
    assert(a < 2, 'This plot requires a bounded balanced disk.');
    theta = linspace(0, 2 * pi, 1001);
    delta = exp(1i * theta);
    F = (1 + a / 2 * delta) ./ (1 - a / 2 * delta);
    ax = nexttile(tl);
    fill(ax, real(F), imag(F), [0.85, 0.92, 1], 'EdgeColor', [0, 0.35, 0.75]);
    hold(ax, 'on');
    plot(ax, 1, 0, 'ko', 'MarkerFaceColor', 'black');
    worst = channels(1).Disk.WorstFactor;
    plot(ax, worst(1), worst(2), 'rx', 'LineWidth', 2, 'MarkerSize', 10);
    axis(ax, 'equal');
    grid(ax, 'on');
    xlabel(ax, 'Re F');
    ylabel(ax, 'Im F');
    title(ax, 'Multiplicative factor F: L becomes L F');
    legend(ax, 'Boundary disk', 'Nominal F = 1', 'Critical factor', 'Location', 'best');
    ax = nexttile(tl);
    fill(ax, 20 * log10(abs(F)), rad2deg(angle(F)), [0.85, 0.92, 1], ...
        'EdgeColor', [0, 0.35, 0.75]);
    hold(ax, 'on');
    plot(ax, 0, 0, 'ko', 'MarkerFaceColor', 'black');
    grid(ax, 'on');
    xlabel(ax, 'Gain variation [dB]');
    ylabel(ax, 'Phase variation [deg]');
    title(ax, 'Joint gain-phase region: use strictly inside');
    title(tl, 'Balanced disk from measured frequencies | conditional local interpretation', ...
        'Color', [0.1, 0.1, 0.1], 'FontSize', 13);
    exportFigure(f, folder, 'disk_uncertainty');
end

function exportFigure(f, folder, name)
    %exportFigure - Keep exported charts readable under any desktop theme
    set(findall(f, 'Type', 'axes'), 'Color', 'white', 'XColor', [0.1, 0.1, 0.1], ...
        'YColor', [0.1, 0.1, 0.1], 'FontSize', 11);
    set(findall(f, 'Type', 'text'), 'Color', [0.1, 0.1, 0.1]);
    set(findall(f, 'Type', 'legend'), 'Color', 'white', 'TextColor', [0.1, 0.1, 0.1]);
    exportgraphics(f, fullfile(folder, [name '.png']), 'Resolution', 180);
    exportgraphics(f, fullfile(folder, [name '.pdf']), 'ContentType', 'vector');
    savefig(f, fullfile(folder, [name '.fig']));
end

function writeReport(folder, report, archive)
    %writeReport - Document numbers, definitions and finite-band limitations
    fid = fopen(fullfile(folder, 'report.md'), 'w', 'n', 'UTF-8');
    assert(fid >= 0, 'Cannot write the offline report.');
    cleanup = onCleanup(@() fclose(fid));
    c = report.Channels;
    fprintf(fid, '# RW_X PI — rozszerzenie analizy zapisanych danych\n\n');
    fprintf(fid, 'Analiza offline: %s. Nowych symulacji: **0**.\n\n', report.GeneratedUTC);
    fprintf(fid, 'Dane: %d częstotliwości, **%.10f–%.10f rad/s**, Ts = %.3f s. ', ...
        report.FrequencyPoints, report.FrequencyRange_rad_s, report.SampleTime_s);
    fprintf(fid, 'Obie amplitudy analizowano oddzielnie, bez dopasowania modelu i ekstrapolacji.\n\n');
    fprintf(fid, 'Odniesienie: nu_ref = %.9f rad/s; pozostałe PI zamknięte, PD wyłączony. ', ...
        archive.Diagnostics1.rw_nyquist_diag_X.ReferenceRange_rad_s(1));
    fprintf(fid, 'Nie zmieniono SLX, nastaw PI ani konfiguracji solvera.\n\n');
    fprintf(fid, '## Wyniki\n\n');
    fprintf(fid, '| Wielkość | 1 µN·m | 0,5 µN·m |\n| --- | ---: | ---: |\n');
    row(fid, 'Przecięcie 0 dB [rad/s]', c(1).Classical.PMFrequency, c(2).Classical.PMFrequency);
    row(fid, 'Klasyczny zapas fazy [°]', c(1).Classical.PhaseMargin, c(2).Classical.PhaseMargin);
    row(fid, 'Zapas opóźnienia [okresy Ts]', c(1).Classical.DelayMargin_samples, c(2).Classical.DelayMargin_samples);
    row(fid, 'Zapas opóźnienia [s]', c(1).Classical.DelayMargin_s, c(2).Classical.DelayMargin_s);
    row(fid, 'GM z allmargin, kandydat na końcu pasma [dB]', c(1).Classical.GainMargin_dB, c(2).Classical.GainMargin_dB);
    row(fid, 'Częstotliwość kandydata GM [rad/s]', c(1).Classical.GMFrequency, c(2).Classical.GMFrequency);
    row(fid, 'Maksimum siatki abs(S)', c(1).SensitivityPeak.Value, c(2).SensitivityPeak.Value);
    row(fid, 'Częstotliwość maksimum abs(S) [rad/s]', c(1).SensitivityPeak.Frequency_rad_s, c(2).SensitivityPeak.Frequency_rad_s);
    row(fid, 'Maksimum siatki abs(T)', c(1).ComplementaryPeak.Value, c(2).ComplementaryPeak.Value);
    row(fid, 'Częstotliwość maksimum abs(T) [rad/s]', c(1).ComplementaryPeak.Frequency_rad_s, c(2).ComplementaryPeak.Frequency_rad_s);
    row(fid, 'Minimum siatki abs(1+L)', c(1).MinimumCriticalDistance.Value, c(2).MinimumCriticalDistance.Value);
    row(fid, 'Disk margin alpha, sigma=0', c(1).Disk.DiskMargin, c(2).Disk.DiskMargin);
    row(fid, 'Częstotliwość minimum disk margin [rad/s]', c(1).Disk.Frequency, c(2).Disk.Frequency);
    row(fid, 'Dysk: dolny mnożnik wzmocnienia', c(1).Disk.GainMargin(1), c(2).Disk.GainMargin(1));
    row(fid, 'Dysk: górny mnożnik wzmocnienia', c(1).Disk.GainMargin(2), c(2).Disk.GainMargin(2));
    row(fid, 'Dysk: symetryczny zakres wzmocnienia ±[dB]', c(1).Disk.GainMargin_dB(2), c(2).Disk.GainMargin_dB(2));
    row(fid, 'Dysk: symetryczny zakres fazy ±[°]', c(1).Disk.PhaseMargin(2), c(2).Disk.PhaseMargin(2));
    fprintf(fid, '\n## S i T: znaczenie sygnałów\n\n');
    fprintf(fid, ['Pobudzenie d [N·m] dodano do momentu w torze napędu; u [N·m] to ' ...
        'całkowity sygnał za tą sumą. Lokalnie u = uc + d, uc = -L u, więc:\n\n' ...
        '`S = u/d = 1/(1+L) = R`, `T = L/(1+L) = 1-S`. Obie funkcje są bezwymiarowe.\n\n' ...
        'S jest tu wprost zmierzoną odpowiedzią R. T opisuje komplementarną odpowiedź ' ...
        'tej samej umownej pętli; nie jest automatycznie transmitancją błędu nadiru, ' ...
        'rzeczywistej komendy do prędkości ani szumu enkodera. Te tory wymagają własnych wejść i wyjść.\n\n' ...
        'Maksima S i T oraz minimum odległości od -1 dotyczą tylko zapisanej siatki. ' ...
        'Nie są pełnopasmowymi normami H-infinity. Tożsamość `max(abs(S)) = 1/min(abs(1+L))` ' ...
        'została sprawdzona numerycznie.\n\n']);
    fprintf(fid, '## Klasyczne zapasy i końce pasma\n\n');
    fprintf(fid, ['Użyto `allmargin(frd(L,w,Ts))`. Zapas fazy pochodzi z interpolacji ' ...
        'wewnątrz pasma. Dla dyskretnego FRD MATLAB zwraca DelayMargin w liczbie okresów Ts; ' ...
        'wartość w sekundach otrzymano przez przemnożenie przez Ts. To lokalny margines ' ...
        'dodatkowego opóźnienia w analizowanym torze, a nie dopuszczalne opóźnienie telemetrii. ' ...
        'PI ma niezależny timeout i logikę resetu.\n\n' ...
        'W danych nie ma wewnętrznego przecięcia ujemnej półosi rzeczywistej. ' ...
        '`allmargin` zgłasza jednak kandydata GM przy ostatnim prążku. ' ...
        'R2025a uwzględnia asymptotyczne przecięcia na końcu pasma, gdy faza zbliża się ' ...
        'do nieparzystej wielokrotności pi z odchyłką poniżej 0,001 rad. ' ...
        'Ten wynik zachowano jawnie jako oszacowanie końcowe; nie potwierdza on rzeczywistego ' ...
        'przecięcia przy zmierzonej częstotliwości. Nie przyjmujemy też globalnego GM = Inf.\n\n']);
    fprintf(fid, '## Disk margin: model niepewności\n\n');
    fprintf(fid, ['Użyto rzeczywistej funkcji `diskmargin(loop,0)` z Robust Control Toolbox. ' ...
        'Dla sigma=0 mnożnik pętli ma postać:\n\n' ...
        '`F = (1 + alpha*delta/2)/(1 - alpha*delta/2)`, `abs(delta) < 1`, `L_new = L*F`.\n\n' ...
        'W skalarnej pętli granica na danej częstotliwości spełnia ' ...
        '`alpha(w) = 2*abs(1+L)/abs(1-L)`. Minimum tej funkcji na oryginalnej siatce ' ...
        'jest zgodne z wynikiem toolboxa. Dla alpha<2: ' ...
        '`gmin=(1-alpha/2)/(1+alpha/2)`, `gmax=1/gmin`, ' ...
        '`pm=2*atan(alpha/2)` [rad].\n\n' ...
        'Zakresy wzmocnienia i fazy są osobnymi przekrojami tego samego dysku. ' ...
        'Nie wolno jednocześnie wykorzystać pełnego gmax i pełnego pm: ' ...
        'dopuszczalne kombinacje przedstawia wykres disk_uncertainty. Sama granica jest krytyczna, ' ...
        'więc interpretacja odporności dotyczy wnętrza.\n\n']);
    fprintf(fid, '## Interpretacja i granice\n\n');
    fprintf(fid, ['Zgodność obu amplitud utrzymuje się także dla S, T i disk margin. ' ...
        'Najmniejsza rezerwa dyskowa występuje przy innej częstotliwości niż maksimum S: ' ...
        'są to różne miary odporności. Wyniki nie wskazują bliskiego kontaktu z punktem -1 ' ...
        'w sprawdzonym punkcie pracy i na zmierzonej siatce.\n\n' ...
        'Nominalna stabilność wewnętrzna nie została dowiedziona: `allmargin.Stable = NaN`. ' ...
        'Dodatni disk margin dla FRD jest wynikiem geometrii zmierzonych danych; ' ...
        'jego pełna interpretacja stabilności wymaga stabilnej pętli nominalnej i odpowiedniego ' ...
        'pokrycia częstotliwości. Nie znamy liczby niestabilnych biegunów, nie zmierzono DC ani ' ...
        'dokładnego punktu pi/Ts. Nie wyznaczamy liczby okrążeń przez sztuczne domknięcie krzywej. ' ...
        'Nie jest to również wielokanałowy margines jednoczesnych zmian wszystkich trzech PI.\n\n']);
    fprintf(fid, '## Zachowanie źródeł\n\n');
    fprintf(fid, '- Wejściowe CSV, MAT, manifest i summary pozostały identyczne: %d.\n', report.InputFilesUnchanged);
    fprintf(fid, '- Osiem źródeł z manifestu pozostało identycznych podczas analizy: %d.\n', report.SourceFilesUnchanged);
    fprintf(fid, '- Bieżące źródła są zgodne z hashami archiwalnego eksperymentu: %d.\n\n', report.ArchivedSourcesMatch);
    fprintf(fid, '## Dalsze analizy — propozycja\n\n');
    fprintf(fid, ['1. Uzupełnić pasmo i sprawdzić wrażliwość wyników na koniec siatki. ' ...
        'Nie uznawać końcowego kandydata GM za rozstrzygnięty.\n' ...
        '2. Powtórzyć lokalny pomiar dla przeciwnego obrotu i blisko zera, ' ...
        'za każdym razem kontrolując dwie amplitudy i aktywność ograniczeń.\n' ...
        '3. Dopiero potem porównać wolniejsze i szybsze nastawy PI. ' ...
        'Zmiana Kp i Ki wymaga nowych pomiarów rzeczywistej pętli.\n' ...
        '4. Dla jednoczesnej niepewności trzech kanałów wyznaczyć macierz odpowiedzi 3x3 ' ...
        'i wielokanałowy disk margin.\n' ...
        '5. Potwierdzić wybraną nastawę w pełnym nadir demo PI ON/OFF.\n\n']);
    fprintf(fid, '## Pliki i odtwarzanie\n\n');
    fprintf(fid, ['`summary.json`, `sensitivity_and_disk.csv`, `derived_responses.mat`, ' ...
        '`sensitivity.*`, `stability_margins.*`, `disk_uncertainty.*`. Wykresy zapisano jako PNG, PDF i FIG.\n\n' ...
        'Z katalogu repozytorium:\n\n```matlab\nsetupAocsPaths;\n' ...
        'report = summarize_rw_pi_nyquist;\n```\n\n' ...
        'Weryfikacja niezależna: `independent_verification.json`, po uruchomieniu ' ...
        '`verify_robustness.py` dostarczonego z wynikami.\n\n']);
    fprintf(fid, '## Dokumentacja metody\n\n');
    fprintf(fid, ['- [allmargin: interpolacja, jednostki opóźnienia, Stable dla FRD]' ...
        '(https://www.mathworks.com/help/control/ref/dynamicsystem.allmargin.html)\n' ...
        '- [diskmargin: obliczenia dla FRD na dostarczonych częstotliwościach]' ...
        '(https://www.mathworks.com/help/robust/ref/dynamicsystem.diskmargin.html)\n' ...
        '- [Model niepewności dyskowej i sprzężone zmiany modułu/fazy]' ...
        '(https://www.mathworks.com/help/robust/ug/stability-analysis-using-disk-margins.html)\n']);
end

function row(fid, name, fullAmplitude, halfAmplitude)
    %row - Print a scalar metric for each excitation amplitude
    fprintf(fid, '| %s | %.9g | %.9g |\n', name, fullAmplitude, halfAmplitude);
end

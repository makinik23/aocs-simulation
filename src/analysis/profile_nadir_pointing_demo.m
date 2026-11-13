function [report, runDirectory] = profile_nadir_pointing_demo(options)
%PROFILE_NADIR_POINTING_DEMO Measure the existing nadir demo without saving model edits.
% [report, folder] = profile_nadir_pointing_demo(StopTime_s=120)
% Keeps the scenario's solver, tolerances, logging and actuator parameters.
% The first demo run has plotting disabled; plotting/export is timed separately.
% Warm timings are uninstrumented. Profiler timings include instrumentation cost.
% No disk caches are purged, so the first run is not a guaranteed cold build.
% Solver Profiler runs on a byte-identical model copy in an isolated MATLAB.
% The series stops if the source model is saved externally during measurement.
% Inspect the saved session using solverprofiler.exploreResult(report.SolverSessionFile).
arguments
    options.StopTime_s (1,1) double {mustBeFinite,mustBePositive} = 120
    options.WarmRuns (1,1) double {mustBeInteger,mustBePositive} = 3
    options.Controller (1,1) string {mustBeMember(options.Controller,["PD","PID"])} = "PD"
    options.InitialError_deg (1,1) double {mustBeFinite,mustBeNonnegative} = 90
    options.RenderPlot (1,1) logical = true
    % Internal entry point used by the isolated solver-profiling process.
    options.SolverWorkerDirectory (1,1) string = ""
end
root = setupAocsPaths();
configureAocsFileGeneration();
if strlength(options.SolverWorkerDirectory) > 0
    runDirectory = options.SolverWorkerDirectory;
    report = solverWorker(runDirectory);
    return
end

profileRoot = fullfile(root, 'results', 'profiling');
if ~isfolder(profileRoot), mkdir(profileRoot); end
runDirectory = string(tempname(profileRoot));
mkdir(runDirectory);
report = struct('Status', "running", 'Phase', "preparation", ...
    'RunDirectory', runDirectory, 'Options', options, ...
    'StartedUTC', string(datetime('now', TimeZone='UTC')));
writeReport(runDirectory, report);
try
    preparationClock = tic;
    [~, base] = createAocsSimulationInput(fullfile(root,'config','scenarios','nadir_pointing.json'));
    modelName = char(base.Model.Name);
    modelFile = char(base.Model.File);
    assert(strcmp(get_param(modelName,'Dirty'),'off'), ...
        'AOCS:Profiling:UnsavedModel', 'Profiling requires a saved model.');
    assert(strcmp(get_param(modelName,'Profile'),'off') && strcmp(get_param(modelName,'FastRestart'),'off'), ...
        'AOCS:Profiling:ExistingInstrumentation', 'Start with Profile and Fast Restart disabled.');
    report.ModelFile = string(modelFile);
    report.ModelSHA256Before = aocsFileHash(modelFile);
    report.Solver = struct('Name', base.Sim.Solver, 'RelTol', base.Sim.RelTol, 'AbsTol', base.Sim.AbsTol);
    snapshot = fullfile(runDirectory,'model_snapshot');
    mkdir(snapshot);
    copyfile(modelFile,fullfile(snapshot,[modelName '.slx']));
    report.PreparationWall_s = toc(preparationClock);
    writeAocsJson(fullfile(runDirectory,'provenance.json'), aocsRunProvenance(root));

    report = phase(report, 'first_demo_run');
    writeReport(runDirectory, report);
    clock = tic;
    [out, AOCS, demoDirectory, pointingReport] = run_nadir_pointing_demo( ...
        StopTime_s=options.StopTime_s, Controller=options.Controller, ...
        InitialError_deg=options.InitialError_deg, MakePlots=false);
    timings = timingRow(out, "first_in_session", toc(clock), options.StopTime_s);
    report.DemoRunDirectory = string(demoDirectory);
    report.Pointing = pointingReport;
    configFile = fullfile(runDirectory,'experiment.json');
    writeAocsJson(configFile, AOCS.Raw);
    writeAocsJson(fullfile(runDirectory,'resolved_configuration.json'), AOCS);
    % The worker's only configuration difference is the location of the copy.
    workerRaw = AOCS.Raw;
    workerRaw.models.directory = erase(string(snapshot), string(root) + filesep);
    writeAocsJson(fullfile(runDirectory,'solver_experiment.json'), workerRaw);
    [in, AOCS] = createAocsSimulationInput(configFile);
    in = in.setModelParameter('Profile','off');
    clear out

    for k = 1:options.WarmRuns
        assertUnchanged(modelFile, report.ModelSHA256Before);
        label = "warm_" + k;
        report = phase(report, label);
        writeReport(runDirectory, report);
        clock = tic;
        out = sim(in);
        timings = [timings; timingRow(out,label,toc(clock),options.StopTime_s)]; %#ok<AGROW>
        writetable(timings, fullfile(runDirectory,'timings.csv'));
        report.Timings = table2struct(timings);
        writeReport(runDirectory, report);
    end
    active = out.logsout.get('control_active').Values;
    firstActive = find(logical(active.Data(:)),1);
    report.FirstControlActive_s = NaN;
    if ~isempty(firstActive), report.FirstControlActive_s = active.Time(firstActive); end
    report.ContainsActiveControl = ~isempty(firstActive);
    clock = tic;
    save(fullfile(runDirectory,'simulation_warm.mat'),'out','AOCS','-v7.3');
    report.ArchiveWarmResult_s = toc(clock);
    clock = tic;
    pointingReport = plot_nadir_pointing_results(out,AOCS,MakePlots=options.RenderPlot);
    if options.RenderPlot
        fig = gcf;
        exportgraphics(fig,fullfile(runDirectory,'nadir_pointing.png'),'Resolution',160);
        close(fig);
    end
    report.AnalysisAndOptionalPlot_s = toc(clock);
    report.Pointing = pointingReport;
    clear out

    report = phase(report, 'simulink_profiler');
    writeReport(runDirectory, report);
    assertUnchanged(modelFile, report.ModelSHA256Before);
    in = in.setModelParameter('Profile','on');
    clock = tic;
    out = sim(in);
    timings = [timings; timingRow(out,"simulink_profiler",toc(clock),options.StopTime_s)];
    profilerData = out.SimulationMetadata.TimingInfo.ProfilerData;
    save(fullfile(runDirectory,'simulink_profiler.mat'),'profilerData','-v7.3');
    generateReport(profilerData,fullfile(runDirectory,'simulink_profiler.html'));
    blocks = nodeTable(profilerData.rootUINode, false);
    methods = nodeTable(profilerData.rootExecNode, true);
    blocks = sortrows(blocks,'SelfTime_s','descend');
    methods = sortrows(methods,'SelfTime_s','descend');
    writetable(blocks,fullfile(runDirectory,'blocks.csv'));
    writetable(methods,fullfile(runDirectory,'execution_methods.csv'));
    report.TopBlocks = table2struct(head(blocks,20));
    plotBlockCosts(blocks,runDirectory,modelName);
    clear out profilerData
    writetable(timings,fullfile(runDirectory,'timings.csv'));
    report.Timings = table2struct(timings);

    report = phase(report, 'solver_profiler');
    writeReport(runDirectory, report);
    assertUnchanged(modelFile, report.ModelSHA256Before);
    % Separate process prevents applyToModel from affecting the caller's model/workspace.
    expression = "cd(" + matlabLiteral(root) + ");setupAocsPaths;profile_nadir_pointing_demo(SolverWorkerDirectory=" ...
        + matlabLiteral(runDirectory) + ");";
    command = aocsShellQuote(fullfile(matlabroot,'bin','matlab')) + " -batch " ...
        + aocsShellQuote(expression) + " -logfile " + aocsShellQuote(fullfile(runDirectory,'solver_worker.log'));
    clock = tic;
    [status, workerConsole] = system(command);
    report.SolverWorkerWall_s = toc(clock);
    fid = fopen(fullfile(runDirectory,'solver_worker_console.txt'),'w');
    cleaner = onCleanup(@() fclose(fid));
    fprintf(fid,'%s',workerConsole);
    clear cleaner
    assert(status==0,'AOCS:Profiling:SolverWorkerFailed', ...
        'Solver profiling failed. See solver_worker.log in %s.',runDirectory);
    worker = load(fullfile(runDirectory,'solver_summary.mat'),'solverResult','workerTiming');
    report.SolverProfile = worker.solverResult.summary;
    report.SolverSessionFile = string(worker.solverResult.file);
    report.SolverWorkerTiming = worker.workerTiming;
    report.WarmExecutionMedian_s = median(timings.Execution_s(startsWith(timings.Stage,"warm_")));
    report.WarmSimulationSpeed = options.StopTime_s / report.WarmExecutionMedian_s;
    report.ModelSHA256After = aocsFileHash(modelFile);
    report.ModelFileUnchanged = report.ModelSHA256After == report.ModelSHA256Before;
    assertUnchanged(modelFile,report.ModelSHA256Before);
    report.Status = "completed";
    report.Phase = "completed";
    report.CompletedUTC = string(datetime('now',TimeZone='UTC'));
    writeReport(runDirectory,report);
    writeSummary(runDirectory,report,blocks);
    fprintf('\nProfiling evidence: %s\n',runDirectory);
    fprintf('Warm execution median %.3f s; %.3fx simulated/wall time.\n', ...
        report.WarmExecutionMedian_s,report.WarmSimulationSpeed);
catch problem
    report.Status = "failed";
    report.ErrorIdentifier = string(problem.identifier);
    report.ErrorMessage = string(problem.message);
    if isfield(report,'ModelFile')
        report.ModelSHA256After = aocsFileHash(report.ModelFile);
        report.ModelFileUnchanged = report.ModelSHA256After == report.ModelSHA256Before;
    end
    writeReport(runDirectory,report);
    rethrow(problem);
end
end

function result = solverWorker(folder)
metadata = jsondecode(fileread(fullfile(folder,'report.json')));
[in,AOCS] = createAocsSimulationInput(fullfile(folder,'solver_experiment.json'));
cleanup = onCleanup(@() close_system(in.ModelName,0)); %#ok<NASGU>
copyHash = aocsFileHash(AOCS.Model.File);
assert(copyHash==string(metadata.ModelSHA256Before),'Model snapshot hash mismatch.');
in = in.setModelParameter('Profile','off');
% This changes runtime configuration only, in an isolated process and on the copy.
applyToModel(in);
assert(strcmp(get_param(in.ModelName,'Solver'),char(AOCS.Sim.Solver)));
assert(str2double(get_param(in.ModelName,'RelTol'))==AOCS.Sim.RelTol);
assert(str2double(get_param(in.ModelName,'AbsTol'))==AOCS.Sim.AbsTol);
workerTiming = struct('Solver',string(get_param(in.ModelName,'Solver')), ...
    'RelTol',str2double(get_param(in.ModelName,'RelTol')), ...
    'AbsTol',str2double(get_param(in.ModelName,'AbsTol')));
clock = tic;
solverResult = solverprofiler.profileModel(in.ModelName, ...
    'DataFullFile',char(fullfile(folder,'solver_profile.mat')), ...
    'SaveStates','on','SaveZCSignals','on','BufferSize',1000000,'OpenSP','off');
workerTiming.ProfileWall_s = toc(clock);
workerTiming.ModelSnapshotUnchanged = aocsFileHash(AOCS.Model.File)==copyHash;
assert(workerTiming.ModelSnapshotUnchanged,'Solver Profiler changed the snapshot file.');
assert(string(solverResult.summary.solver)==AOCS.Sim.Solver);
assert(double(solverResult.summary.relTol)==AOCS.Sim.RelTol);
assert(double(solverResult.summary.absTol)==AOCS.Sim.AbsTol);
save(fullfile(folder,'solver_summary.mat'),'solverResult','workerTiming');
writeAocsJson(fullfile(folder,'solver_summary.json'),solverResult.summary);
assertUnchanged(string(metadata.ModelFile),string(metadata.ModelSHA256Before));
result = solverResult;
end

function report = phase(report,label)
report.Phase = string(label);
report.PhaseStartedUTC = string(datetime('now',TimeZone='UTC'));
fprintf('[%s UTC] %s\n',char(datetime('now',TimeZone='UTC',Format='HH:mm:ss')),label);
end

function row = timingRow(out,label,wall,duration)
t = out.SimulationMetadata.TimingInfo;
row = table(string(label),wall,t.InitializationElapsedWallTime,t.ExecutionElapsedWallTime, ...
    t.TerminationElapsedWallTime,t.TotalElapsedWallTime,wall-t.TotalElapsedWallTime, ...
    duration/t.ExecutionElapsedWallTime,'VariableNames', ...
    {'Stage','DriverWall_s','Initialization_s','Execution_s','Termination_s', ...
    'SimulationTotal_s','OutsideSimulation_s','SimulatedPerWallSecond'});
end

function rows = nodeTable(root,execution)
paths = strings(0,1);locations = strings(0,1);total = [];self = [];calls = [];
visit(root);
rows = table(paths,locations,total(:),self(:),calls(:), ...
    1e6*self(:)./max(calls(:),1),100*self(:)/max(root.totalTime,eps), ...
    'VariableNames',{'Block','Method','TotalTime_s','SelfTime_s','Calls','SelfTimePerCall_us','SelfShare_pct'});
    function visit(node)
        if execution, p=node.objectPath;loc=node.location;else,p=node.path;loc="";end
        if isa(p,'Simulink.BlockPath'), p=convertToCell(p); end
        paths(end+1,1)=join(string(p)," / "); %#ok<AGROW>
        locations(end+1,1)=join(string(loc)," / "); %#ok<AGROW>
        total(end+1,1)=node.totalTime;self(end+1,1)=node.selfTime;calls(end+1,1)=node.numberOfCalls;
        children=node.children;
        for j=1:numel(children)
            if iscell(children),visit(children{j});else,visit(children(j));end
        end
    end
end

function plotBlockCosts(blocks,folder,model)
top = head(blocks(blocks.Block~=string(model),:),15);
fig = figure('Visible','off','Color','w','Position',[100 100 1300 650]);
cleaner = onCleanup(@() close(fig)); %#ok<NASGU>
barh(1:height(top),top.SelfTime_s);
set(gca,'YDir','reverse','YTick',1:height(top),'YTickLabel',erase(top.Block,string(model)+"/"),'TickLabelInterpreter','none');
xlabel('Self time [s]');title('Simulink Profiler: block self time');grid on;
exportgraphics(fig,fullfile(folder,'block_costs.png'),'Resolution',160);
end

function writeReport(folder,report)
writeAocsJson(fullfile(folder,'report.json'),report);
save(fullfile(folder,'report.mat'),'report');
end

function writeSummary(folder,report,blocks)
fid=fopen(fullfile(folder,'summary.md'),'w');cleaner=onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'# Nadir pointing performance profile\n\n');
fprintf(fid,'Duration: %.1f simulated seconds. Controller: %s. Initial error: %.1f deg.\n\n', ...
    report.Options.StopTime_s,report.Options.Controller,report.Options.InitialError_deg);
fprintf(fid,'Solver: %s; RelTol %.3g; AbsTol %.3g. Original model file unchanged: %d.\n\n', ...
    report.Solver.Name,report.Solver.RelTol,report.Solver.AbsTol,report.ModelFileUnchanged);
fprintf(fid,'Uninstrumented warm median: %.3f s (%.3fx simulated/wall time). First control active: %.3f s.\n\n', ...
    report.WarmExecutionMedian_s,report.WarmSimulationSpeed,report.FirstControlActive_s);
fprintf(fid,'## Highest block self times (instrumented run)\n\n| Block | Self [s] | Calls | Share [%%] |\n|---|---:|---:|---:|\n');
for k=1:min(15,height(blocks))
    fprintf(fid,'| %s | %.6f | %.0f | %.2f |\n',replace(blocks.Block(k),"|","/"),blocks.SelfTime_s(k),blocks.Calls(k),blocks.SelfShare_pct(k));
end
fprintf(fid,'\nProfiler runs have instrumentation overhead and are not baseline timings. Total times include descendants; do not sum parent and child totals.\n');
fprintf(fid,'\nSolver summary is in solver_summary.json. For actual solver step sizes and state exceptions, open the native session:\n\n```matlab\nsolverprofiler.exploreResult(''%s'')\n```\n',strrep(report.SolverSessionFile,"'","''"));
fprintf(fid,'\nThe first demo run excludes figure rendering and includes its normal provenance, result archive and analysis. Warm runs time sim() alone; the last result archive and analysis/plot are measured separately in report.json. No model edits, solver/tolerance changes or cache purges are performed.\n');
end

function assertUnchanged(file,expected)
assert(aocsFileHash(file)==string(expected),'AOCS:Profiling:ModelChanged', ...
    'The source model changed during profiling: %s',file);
end

function text = matlabLiteral(value)
text = "'" + replace(string(value),"'","''") + "'";
end

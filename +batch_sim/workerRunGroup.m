function grpRes = workerRunGroup(projectRoot, mdl, grp, baseline, cfg, totalRuns, workerEnv, progressQueue)
%BATCH_SIM.WORKERRUNGROUP parfeval entry point executing one run group on a parpool worker.
%   Kept as a standalone package function so @batch_sim.workerRunGroup serializes
%   cleanly across Process-based parpool workers with isolated Simulink cache dirs,
%   zero openProject/ssc_build contention, and live DataQueue progress streaming.
    persistent workerInitialized

    if nargin < 8
        progressQueue = [];
    end

    taskObj = getCurrentTask();
    pidVal  = get_worker_pid();
    if ~isempty(taskObj)
        wNum = taskObj.ID;
    else
        wNum = pidVal;
    end
    workerLabel  = sprintf('[W%d]', wNum);
    workerPrefix = [workerLabel ' '];

    if isempty(workerInitialized)
        batch_sim.Progress.emit(progressQueue, struct( ...
            'type', 'worker_boot', 'workerLabel', workerLabel, 'workerPid', pidVal, ...
            'message', sprintf('Bootstrapping worker (PID %d, isolated cache)...', pidVal), ...
            'mem', batch_sim.BatchLog.sampleMemory()));

        if ~isempty(workerEnv.projectPaths)
            addpath(workerEnv.projectPaths{:});
        end
        addpath(projectRoot);
        cd(projectRoot);

        % Isolated Simulink cache & codegen folder per worker PID
        cacheDir = fullfile(projectRoot, 'work', sprintf('par_worker_%d', pidVal));
        if ~exist(cacheDir, 'dir')
            mkdir(cacheDir);
        end
        Simulink.fileGenControl('set', ...
            'CacheFolder', cacheDir, ...
            'CodeGenFolder', cacheDir, ...
            'createDir', true);

        % Populate worker base workspace from client snapshot (no Excel/ssc_build)
        vNames = fieldnames(workerEnv.vars);
        for k = 1:numel(vNames)
            assignin('base', vNames{k}, workerEnv.vars.(vNames{k}));
        end

        % Mirror startup_sm_car solver patches
        try limitDerivativePerturbations(); catch, end
        try daesscSetMultibody(); catch, end

        workerInitialized = true;
    end

    % Ensure model is loaded & configured for this group (emit live load timing)
    wasLoaded = bdIsLoaded(mdl);
    if ~wasLoaded
        batch_sim.Progress.emit(progressQueue, struct( ...
            'type', 'worker_boot', 'workerLabel', workerLabel, 'workerPid', pidVal, ...
            'message', sprintf('Loading %s.slx...', mdl)));
    end
    tPrep = tic;
    batch_sim.Workspace.prepareModel(mdl, cfg);
    if ~wasLoaded
        batch_sim.Progress.emit(progressQueue, struct( ...
            'type', 'worker_ready', 'workerLabel', workerLabel, 'workerPid', pidVal, ...
            'message', sprintf('%s loaded in %.1f s — starting %d run(s)', mdl, toc(tPrep), numel(grp.indices)), ...
            'mem', batch_sim.BatchLog.sampleMemory()));
    end

    grpRes = batch_sim.Execution.runGroup(mdl, grp, baseline, cfg, totalRuns, workerPrefix, progressQueue);

    batch_sim.Progress.emit(progressQueue, struct( ...
        'type', 'group_done', 'workerLabel', workerLabel, 'workerPid', pidVal, ...
        'message', sprintf('Completed group (%d run(s))', numel(grp.indices)), ...
        'mem', batch_sim.BatchLog.sampleMemory()));
end

function pid = get_worker_pid()
    if exist('matlabProcessID', 'builtin') || exist('matlabProcessID', 'file')
        pid = matlabProcessID();
    else
        pid = feature('getpid'); %#ok<FEATGPID>
    end
end

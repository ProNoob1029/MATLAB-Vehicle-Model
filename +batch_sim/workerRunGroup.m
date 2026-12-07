function grpRes = workerRunGroup(projectRoot, mdl, grp, baseline, cfg, totalRuns, workerEnv, progressQueue, effWorkers)
%BATCH_SIM.WORKERRUNGROUP parfeval entry point executing one run group on a parpool worker.
%   Kept as a standalone package function so @batch_sim.workerRunGroup serializes
%   cleanly across Process-based parpool workers with persistent lock-protected
%   Simulink cache slots, staggered model loading/compilation, Rapid Accelerator
%   runtime slot seeding, and live DataQueue progress streaming.
    persistent workerInitialized workerCacheLease

    % Special control call used before parpool teardown to release slot locks cleanly
    if ischar(projectRoot) && strcmp(projectRoot, '__release_cache__')
        if ~isempty(workerCacheLease) && isvalid(workerCacheLease)
            workerCacheLease.release();
        end
        workerCacheLease  = [];
        workerInitialized = [];
        grpRes = [];
        return;
    end

    if nargin < 8
        progressQueue = [];
    end
    if nargin < 9 || isempty(effWorkers)
        effWorkers = 2;
    end

    taskObj = getCurrentTask();
    pidVal  = batch_sim.Util.currentPid();
    usePersist = ~isfield(cfg, 'persistentWorkerCache') || logical(cfg.persistentWorkerCache);

    % Re-acquire cache lease if uninitialized, released, or persistence mode toggled
    needAcquire = isempty(workerCacheLease) || ~isvalid(workerCacheLease) || ...
        workerCacheLease.Released || (workerCacheLease.IsPersistent ~= usePersist);
    if needAcquire
        if ~isempty(workerCacheLease) && isvalid(workerCacheLease)
            workerCacheLease.release();
        end
        workerCacheLease = batch_sim.WorkerCache.acquire(projectRoot, mdl, cfg, pidVal);
    end

    if workerCacheLease.SlotId > 0
        wNum = workerCacheLease.SlotId;
    elseif ~isempty(taskObj)
        wNum = taskObj.ID;
    else
        wNum = pidVal;
    end
    workerLabel  = sprintf('[W%d]', wNum);
    workerPrefix = [workerLabel ' '];

    if isempty(workerInitialized) || needAcquire
        if isempty(workerInitialized)
            batch_sim.Progress.emit(progressQueue, struct( ...
                'type', 'worker_boot', 'workerLabel', workerLabel, 'workerPid', pidVal, ...
                'cacheSlot', workerCacheLease.SlotId, 'cacheState', workerCacheLease.stateTag(), ...
                'message', sprintf('Bootstrapping worker (%s)...', workerCacheLease.describe()), ...
                'mem', batch_sim.BatchLog.sampleMemory()));

            if ~isempty(workerEnv.projectPaths)
                addpath(workerEnv.projectPaths{:});
            end
            addpath(projectRoot);
            cd(projectRoot);
        end

        % Point Simulink cache & codegen folders to this worker's exclusive cache dir
        Simulink.fileGenControl('set', ...
            'CacheFolder', workerCacheLease.CacheDir, ...
            'CodeGenFolder', workerCacheLease.CacheDir, ...
            'createDir', true);

        if isempty(workerInitialized)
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
    end

    % Ensure model is loaded & configured for this group (serialized load_gate.lock on cold load)
    wasLoaded = bdIsLoaded(mdl);
    loadGate = [];
    if ~wasLoaded
        loadGate = batch_sim.ResourceGate.acquireLoadGate( ...
            projectRoot, wNum, effWorkers, cfg, workerLabel, progressQueue);
        loadGuard = onCleanup(@() loadGate.release()); %#ok<NASGU>
        batch_sim.Progress.emit(progressQueue, struct( ...
            'type', 'worker_boot', 'workerLabel', workerLabel, 'workerPid', pidVal, ...
            'message', sprintf('Loading %s.slx...', mdl), ...
            'mem', batch_sim.BatchLog.sampleMemory()));
    end
    tPrep = tic;
    batch_sim.Workspace.prepareModel(mdl, cfg);
    if ~wasLoaded
        clear loadGuard;
        if ~isempty(loadGate)
            loadGate.release();
        end
        if isfield(grp, 'workStealing') && logical(grp.workStealing)
            readyMsg = sprintf('%s loaded in %.1f s -- ready for work-stealing', mdl, toc(tPrep));
        else
            readyMsg = sprintf('%s loaded in %.1f s -- starting %d run(s)', mdl, toc(tPrep), numel(grp.indices));
        end
        batch_sim.Progress.emit(progressQueue, struct( ...
            'type', 'worker_ready', 'workerLabel', workerLabel, 'workerPid', pidVal, ...
            'message', readyMsg, ...
            'mem', batch_sim.BatchLog.sampleMemory()));
    end

    execCtx = struct( ...
        'projectRoot',  projectRoot, ...
        'baseCacheDir', workerCacheLease.CacheDir, ...
        'isParallel',   true);
    grpRes = batch_sim.Execution.runGroup(mdl, grp, baseline, cfg, totalRuns, workerPrefix, progressQueue, execCtx);

    isSingleSteal = isfield(grp, 'workStealing') && logical(grp.workStealing) && isscalar(grp.indices);
    if ~isSingleSteal
        batch_sim.Progress.emit(progressQueue, struct( ...
            'type', 'group_done', 'workerLabel', workerLabel, 'workerPid', pidVal, ...
            'message', sprintf('Completed group (%d run(s))', numel(grp.indices)), ...
            'mem', batch_sim.BatchLog.sampleMemory()));
    end
end

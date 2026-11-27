function grpRes = workerRunGroup(projectRoot, mdl, grp, baseline, cfg, totalRuns, workerEnv)
%BATCH_SIM.WORKERRUNGROUP parfeval entry point executing one run group on a parpool worker.
%   Kept as a standalone package function so @batch_sim.workerRunGroup serializes
%   cleanly across Process-based parpool workers with isolated Simulink cache dirs
%   and zero openProject/ssc_build contention.
    persistent workerInitialized

    taskObj = getCurrentTask();
    pidVal  = get_worker_pid();
    if ~isempty(taskObj)
        wNum = taskObj.ID;
    else
        wNum = pidVal;
    end
    workerPrefix = sprintf('[W%d] ', wNum);

    if isempty(workerInitialized)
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

    % Ensure model is loaded & configured for this group
    batch_sim.Workspace.prepareModel(mdl, cfg);

    grpRes = batch_sim.Execution.runGroup(mdl, grp, baseline, cfg, totalRuns, workerPrefix);
end

function pid = get_worker_pid()
    if exist('matlabProcessID', 'builtin') || exist('matlabProcessID', 'file')
        pid = matlabProcessID();
    else
        pid = feature('getpid'); %#ok<FEATGPID>
    end
end

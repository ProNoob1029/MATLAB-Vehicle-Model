function meta = workerBuildRapidTarget( ...
        projectRoot, mdl, cacheRoot, targetKey, fpStruct, sampleRunSpec, baseline, cfg, workerEnv, progressQueue, stageDirOverride)
%BATCH_SIM.WORKERBUILDRAPIDTARGET parfeval entry point for isolated Rapid Accel target builds.
%   Executes buildRapidAcceleratorTarget inside a dedicated 1-worker process so
%   the ~10.9 GB C-codegen/compile heap stays off the client and is completely
%   returned to the OS when the temporary builder pool shuts down.
    persistent buildWorkerBooted

    if nargin < 11
        stageDirOverride = '';
    end

    if isempty(buildWorkerBooted)
        if ~isempty(workerEnv.projectPaths)
            addpath(workerEnv.projectPaths{:});
        end
        addpath(projectRoot);
        cd(projectRoot);

        vNames = fieldnames(workerEnv.vars);
        for k = 1:numel(vNames)
            assignin('base', vNames{k}, workerEnv.vars.(vNames{k}));
        end
        try limitDerivativePerturbations(); catch, end
        try daesscSetMultibody(); catch, end
        buildWorkerBooted = true;
    end

    meta = batch_sim.RapidAccel.buildTargetInCurrentProcess( ...
        projectRoot, mdl, cacheRoot, targetKey, fpStruct, ...
        sampleRunSpec, baseline, cfg, progressQueue, '[RB]', stageDirOverride);
end

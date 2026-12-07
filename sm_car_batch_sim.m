function summary = sm_car_batch_sim(userCfg)
%SM_CAR_BATCH_SIM Batch-simulate sm_car maneuvers and export SDI-format .mat files.
%
%   summary = sm_car_batch_sim()
%   summary = sm_car_batch_sim(userCfg)
%
%   Automates running multiple maneuvers back-to-back in SSVT_FSAE (sm_car.slx),
%   resetting vehicle/control/scene/model parameters to a clean baseline before
%   every run, applying optional parameter-tweak hooks (tire friction, vehicle
%   mass, torque vectoring / controller mode, custom callback), and exporting
%   each run's logged dataset as:
%       data = out.yout             (Simulink.SimulationData.Dataset, OutBus)
%   (or legacy out.logsout_sm_car when SignalLogging is enabled),
%   matching Simulation Data Inspector's MAT-file export format and
%   sm_car_plot_data(data), plus an optional compressed .zip archive and a
%   batch_manifest.csv summary.
%
%   INTERNAL ARCHITECTURE (+batch_sim package):
%     +batch_sim/Config.m          Default config, run builder, JSON merge & normalization
%     +batch_sim/Workspace.m       Project bootstrap, baseline snapshot & cleanup guard
%     +batch_sim/Maneuvers.m       Native maneuver config, aliases, tire class & fallbacks
%     +batch_sim/Tweaks.m          Per-run parameter hooks (mu, mass, TV/controller, custom)
%     +batch_sim/Execution.m       Worker sizing, Fast Restart grouping & group execution loop
%     +batch_sim/Parallel.m        parpool lifecycle, DataQueue streaming & parfeval dispatch
%     +batch_sim/WorkerCache.m     Persistent lock-protected worker cache slots & seeding
%     +batch_sim/ResourceGate.m    Cross-worker RAM stagger, commit guard & compile gate
%     +batch_sim/RapidAccel.m      Rapid Accelerator target cache, RTP mapping & patching
%     +batch_sim/workerRunGroup.m  parfeval worker entry point (slot-backed cache dir)
%     +batch_sim/workerBuildRapidTarget.m  Isolated 1-worker Rapid target builder
%     +batch_sim/Progress.m        Live TUI banner, progress bar, ETA & summary table
%     +batch_sim/BatchLog.m        Crash-resilient batch.log, JSONL, error dumps & checkpoints
%     +batch_sim/Logging.m         OutBus/yout & logsout extraction, bus/path filtering, t_end
%     +batch_sim/IO.m              -v7/-v7.3 MAT export, manifest CSV, ZIP & SDI cleanup
%
%   TARGET MANEUVERS SUPPORTED (default list excludes Slalom):
%     All sm_car.slx hyperlink-table maneuvers (aside from Slalom):
%       - 'WOT Braking'             (alias: 'Accel/Decel')        [native, MFEval]
%       - 'Turn'                    (alias: 'Constant Steer')     [native, MFEval]
%       - 'Ramp Steer'                                            [native, MFEval]
%       - 'Double Lane Change'      (alias: 'DLC')                [native, MFEval]
%       - 'Skidpad'                                               [native, MFEval]
%       - 'CRG Balkans'             (alias: 'Balkans')            [native, MFMbody]
%       - 'CRG Balkans End'         (alias: 'Balkans Endurance')  [native, MFMbody]
%       - 'CRG Germania'            (alias: 'FSG')                [native, MFMbody]
%       - 'Straight Constant Speed' (alias: 'Constant Speed')     [native, MFEval]
%     Plus additional requested maneuvers:
%       - 'Double Lane Change ISO3888'  (native Init/Maneuver/Driver on Plane Grid)
%       - 'Low Speed Steer'             (native if present, else open-loop fallback)
%       - 'Mallory Park'                (native if present, else repo trajectory)
%       - 'Mallory Park CCW'            (native if present, else reversed trajectory)
%
%   EXAMPLES:
%     % 1) Run the default batch defined in batch_sim.Config.defaults():
%     summary = sm_car_batch_sim();
%
%     % 2) Run a config exported from sm_car_batch_ui.html:
%     summary = sm_car_batch_sim('batch_config.json');
%
%     % 3) Run a quick subset with parameter tweaks and ZIP export:
%     cfg = struct();
%     cfg.createZip = true;
%     cfg.runs = { ...
%         struct('maneuver', 'WOT Braking', 'tag', 'baseline'), ...
%         struct('maneuver', 'WOT Braking', 'tag', 'wet_mu065', 'muScale', 0.65), ...
%         struct('maneuver', 'Skidpad',     'tag', 'heavy_tv',  'massDeltaKg', 30, 'tvEnable', true) ...
%     };
%     summary = sm_car_batch_sim(cfg);
%
%     % 4) Pass custom maneuver list as a cell array shorthand:
%     summary = sm_car_batch_sim(struct('maneuvers', {{'WOT Braking', 'Skidpad'}}));

    if nargin < 1
        userCfg = [];
    end

    projectRoot = fileparts(mfilename('fullpath'));
    cfg = batch_sim.Config.loadAndMerge(projectRoot, userCfg);

    % ---------------------------------------------------------------------
    % 1. Determine worker mode & bootstrap project (avoiding sm_car load on
    %    client in lowMemoryMode + parallel mode to save ~2.5 GB RAM & ~90 s,
    %    and avoiding open_system('sm_car') UI launch in headless -batch mode)
    % ---------------------------------------------------------------------
    mdl          = cfg.modelName;
    nRunsPreview = numel(cfg.runs);
    reqWorkers   = max(1, round(double(cfg.numWorkers)));
    effWorkers   = batch_sim.Execution.resolveWorkers(reqWorkers, max(1, nRunsPreview), cfg);
    isHeadless   = detect_headless_session();

    skipClientModelLoad = cfg.lowMemoryMode && (effWorkers > 1) && ~bdIsLoaded(mdl);
    useLightweightBoot  = skipClientModelLoad || isHeadless;

    % In headless -batch mode, always tear down parpool cleanly before exit
    if isHeadless && effWorkers > 1 && ~cfg.shutDownPoolAfterBatch
        cfg.shutDownPoolAfterBatch = true;
    end

    batch_sim.Workspace.ensureProjectLoaded(projectRoot, useLightweightBoot);

    if ~skipClientModelLoad
        if ~bdIsLoaded(mdl)
            fprintf('[batch] Loading model "%s"...\n', mdl);
            load_system(mdl);
        end
        % Only touch SignalLogging port flags when SignalLogging is enabled;
        % modern sm_car.slx exports typed OutBus via root outport `out.yout`.
        if batch_sim.Logging.isSignalLoggingEnabled(mdl)
            sm_car_config_logging(mdl);
        end
    else
        fprintf('[lowMem] Skipping "%s" load on parallel client (~2.5 GB RAM & ~90 s saved).\n', mdl);
    end

    batch_sim.Workspace.verifyBaseVars();

    % ---------------------------------------------------------------------
    % 2. Snapshot clean baseline & register onCleanup restoration
    % ---------------------------------------------------------------------
    baseline     = batch_sim.Workspace.captureBaseline(mdl);
    restoreGuard = onCleanup(@() batch_sim.Workspace.restoreAfterBatch(mdl, baseline)); %#ok<NASGU>

    % Batch-friendly model settings on client (only when model is loaded)
    if bdIsLoaded(mdl)
        batch_sim.Workspace.prepareModel(mdl, cfg);
    end

    % ---------------------------------------------------------------------
    % 3. Prepare output directory, normalize runs & build execution groups
    % ---------------------------------------------------------------------
    if ~exist(cfg.outputDir, 'dir')
        mkdir(cfg.outputDir);
    end

    normRuns   = batch_sim.Config.normalizeRuns(cfg.runs);
    nRuns      = numel(normRuns);
    effWorkers = batch_sim.Execution.resolveWorkers(reqWorkers, nRuns, cfg);
    isRapid    = batch_sim.RapidAccel.isRapidMode(cfg);
    execGroups = batch_sim.Execution.buildGroups(normRuns, cfg.useFastRestart, effWorkers, isRapid);
    cfg        = batch_sim.ResourceGate.attachSessionRamPolicy(cfg, effWorkers, execGroups, true);

    batchLog = batch_sim.BatchLog(cfg, normRuns, execGroups, effWorkers);
    tracker  = batch_sim.Progress(nRuns, numel(execGroups), effWorkers, batchLog);
    batchTic = tic;

    % Capture worker environment once on client (shared by isolated Rapid builder & sweep pool)
    workerEnv = [];
    if effWorkers > 1
        workerEnv = batch_sim.Parallel.captureWorkerEnv(projectRoot);
    end

    % Prepare / cache-verify / build Rapid Accelerator master targets before sweep dispatch
    if isRapid
        [execGroups, rapidSummary] = batch_sim.RapidAccel.ensureMasterTargets( ...
            projectRoot, mdl, execGroups, baseline, cfg, effWorkers, workerEnv, tracker);
        if rapidSummary.builtTargets > 0 && effWorkers > 1
            % Re-evaluate live RAM after isolated build worker released its heap
            cfg = batch_sim.ResourceGate.attachSessionRamPolicy(cfg, effWorkers, execGroups, true);
        end
    end

    tracker.printBanner(cfg, execGroups);

    results  = repmat(batch_sim.Config.emptyResult(), nRuns, 1);

    % ---------------------------------------------------------------------
    % 4. Execute groups serially or in parallel via parpool + DataQueue
    % ---------------------------------------------------------------------
    if effWorkers <= 1
        serialCtx = struct( ...
            'projectRoot',  projectRoot, ...
            'baseCacheDir', fullfile(projectRoot, 'work', 'par_worker_serial'), ...
            'isParallel',   false);
        for iGrp = 1:numel(execGroups)
            batch_sim.Workspace.prepareModel(mdl, cfg);
            grpRes = batch_sim.Execution.runGroup( ...
                mdl, execGroups{iGrp}, baseline, cfg, nRuns, '[S1] ', tracker, serialCtx);
            for k = 1:numel(grpRes)
                results(grpRes(k).index) = grpRes(k);
            end
        end
    else
        results = batch_sim.Parallel.executeGroups( ...
            projectRoot, mdl, execGroups, baseline, cfg, nRuns, effWorkers, results, tracker, workerEnv);
    end

    % ---------------------------------------------------------------------
    % 5. Write manifest CSV and optional compressed ZIP archive
    % ---------------------------------------------------------------------
    [manifestTable, manifestPath, zipPath] = batch_sim.IO.writeManifestAndZip(results, cfg);

    % ---------------------------------------------------------------------
    % 6. Final summary
    % ---------------------------------------------------------------------
    totalWall = toc(batchTic);
    batchLog.recordBatchComplete(results, totalWall, manifestPath, zipPath);
    tracker.printSummary(results, totalWall, manifestPath, zipPath);

    summary = struct();
    summary.outputDir    = cfg.outputDir;
    summary.manifestPath = manifestPath;
    summary.logPath      = batchLog.LogPath;
    summary.eventsPath   = batchLog.JsonlPath;
    summary.zipPath      = zipPath;
    summary.totalWall_s  = totalWall;
    summary.results      = results;
    summary.table        = manifestTable;
end

function tf = detect_headless_session()
    try
        tf = logical(batchStartupOptionUsed);
    catch
        tf = ~usejava('desktop');
    end
end

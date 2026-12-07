classdef Execution
%BATCH_SIM.EXECUTION Worker sizing, Fast Restart grouping, and per-group simulation loop.

    methods (Static)
        function effWorkers = resolveWorkers(reqWorkers, nRuns, cfg)
            if nargin < 3
                cfg = struct();
            end
            effWorkers = min(max(1, reqWorkers), nRuns);
            if effWorkers <= 1
                return;
            end
            hasPCT = ~isempty(ver('parallel')) && license('test', 'Distrib_Computing_Toolbox');
            if ~hasPCT
                warning('sm_car_batch_sim:NoParallelToolbox', ...
                    'Parallel Computing Toolbox unavailable; falling back to serial execution (numWorkers = 1).');
                effWorkers = 1;
                return;
            end
            isRapid = batch_sim.RapidAccel.isRapidMode(cfg);
            if isRapid && effWorkers > 3
                fprintf(['[batch] Note: %d Rapid Accelerator workers requested. Each worker uses ~6.7 GB commit; ' ...
                         'on 16 GB machines, numWorkers <= 3 is recommended.\n'], effWorkers);
            elseif ~isRapid && effWorkers > 2
                fprintf(['[batch] Note: %d Normal-mode workers requested. Each sm_car worker peaks at ~8.4 GB commit; ' ...
                         'on 16 GB machines, numWorkers = 2 (or simulationMode = ''rapid-accelerator'' with 3w) is recommended.\n'], effWorkers);
            end
        end

        function groups = buildGroups(normRuns, useFastRestart, effWorkers, isRapidMode)
            if nargin < 4
                isRapidMode = false;
            end
            nRuns = numel(normRuns);
            if ~useFastRestart && ~isRapidMode
                groups = cell(nRuns, 1);
                for i = 1:nRuns
                    groups{i} = struct( ...
                        'indices',          i, ...
                        'runs',             {normRuns(i)}, ...
                        'allowFastRestart', false, ...
                        'allowRapidAccel',  false, ...
                        'useRapidAccel',    false, ...
                        'rapidTarget',      []);
                end
                return;
            end

            % Group runs sharing identical structural model state (maneuver, tire class,
            % controller mode, mass, trajectory parameters, and no custom hooks).
            keys = cell(nRuns, 1);
            tunableOnly = false(nRuns, 1);
            for i = 1:nRuns
                [keys{i}, tunableOnly(i)] = batch_sim.Execution.computeFastRestartKey(normRuns{i}, i);
            end

            groupMap = containers.Map('KeyType', 'char', 'ValueType', 'double');
            groups = {};
            for i = 1:nRuns
                k = keys{i};
                if tunableOnly(i) && isKey(groupMap, k)
                    gIdx = groupMap(k);
                    groups{gIdx}.indices(end+1) = i; %#ok<AGROW>
                    groups{gIdx}.runs{end+1}    = normRuns{i}; %#ok<AGROW>
                    groups{gIdx}.allowFastRestart = logical(useFastRestart);
                else
                    gIdx = numel(groups) + 1;
                    if tunableOnly(i)
                        groupMap(k) = gIdx;
                    end
                    groups{gIdx} = struct( ...
                        'indices',          i, ...
                        'runs',             {normRuns(i)}, ...
                        'allowFastRestart', false, ...
                        'allowRapidAccel',  logical(isRapidMode && tunableOnly(i)), ...
                        'useRapidAccel',    false, ...
                        'rapidTarget',      []); %#ok<AGROW>
                end
            end

            % If running in parallel and there are fewer groups than workers (e.g., 6 or 12
            % friction sweeps on a single maneuver with 3 workers), allocate balanced chunks
            % across groups to minimize the maximum per-worker load (e.g., 6->[2,2,2], 12->[4,4,4]).
            if effWorkers > 1 && numel(groups) < effWorkers
                sizes = cellfun(@(g) numel(g.indices), groups);
                targetChunks = min(effWorkers, sum(sizes));
                chunks = ones(1, numel(groups));
                while sum(chunks) < targetChunks
                    bestScore = -1;
                    bestIdx   = 0;
                    for gi = 1:numel(groups)
                        if chunks(gi) < sizes(gi)
                            sc = sizes(gi) / chunks(gi);
                            if sc > bestScore
                                bestScore = sc;
                                bestIdx   = gi;
                            end
                        end
                    end
                    if bestIdx == 0
                        break;
                    end
                    chunks(bestIdx) = chunks(bestIdx) + 1;
                end

                balanced = {};
                for gi = 1:numel(groups)
                    g = groups{gi};
                    c = chunks(gi);
                    if c <= 1
                        balanced{end+1} = g; %#ok<AGROW>
                        continue;
                    end
                    n = numel(g.indices);
                    baseSz = floor(n / c);
                    remCnt = mod(n, c);
                    pos = 1;
                    for j = 1:c
                        sz = baseSz + double(j <= remCnt);
                        sub = struct( ...
                            'indices',          g.indices(pos : pos + sz - 1), ...
                            'runs',             {g.runs(pos : pos + sz - 1)}, ...
                            'allowFastRestart', logical(useFastRestart && (sz > 1)), ...
                            'allowRapidAccel',  g.allowRapidAccel, ...
                            'useRapidAccel',    false, ...
                            'rapidTarget',      []);
                        balanced{end+1} = sub; %#ok<AGROW>
                        pos = pos + sz;
                    end
                end
                groups = balanced(:);
            end
        end

        function grpResults = runGroup(mdl, grp, baseline, cfg, totalRuns, workerPrefix, progressSink, execCtx)
            if nargin < 7
                progressSink = [];
            end
            if nargin < 8 || isempty(execCtx)
                execCtx = struct('projectRoot', pwd, 'baseCacheDir', '', 'isParallel', false);
            end
            workerLabel = strtrim(char(workerPrefix));
            if isempty(workerLabel)
                workerLabel = '[S1]';
            end

            % Dispatch Rapid Accelerator groups through dedicated zero-rebuild RTP path
            if isfield(grp, 'useRapidAccel') && logical(grp.useRapidAccel) && ...
                    isfield(grp, 'rapidTarget') && ~isempty(grp.rapidTarget)
                grpResults = batch_sim.Execution.runRapidGroup( ...
                    mdl, grp, baseline, cfg, totalRuns, workerLabel, progressSink, execCtx);
                return;
            end

            nGrp = numel(grp.indices);
            grpResults = repmat(batch_sim.Config.emptyResult(), nGrp, 1);

            useFR = cfg.useFastRestart && grp.allowFastRestart && (nGrp > 1);
            frActive = false;
            groupDefaultStopTime = '';
            groupConfigMode = '';
            groupConfigNote = '';
            startHook = struct('attached', false, 'origStartFcn', '', 'mdl', char(mdl));

            frCleanup = onCleanup(@() batch_sim.Execution.cleanupGroupState(mdl, startHook)); %#ok<NASGU>

            for k = 1:nGrp
                iRun    = grp.indices(k);
                runSpec = grp.runs{k};

                res = batch_sim.Config.emptyResult();
                res.index    = iRun;
                res.maneuver = runSpec.maneuver;
                res.tag      = runSpec.tag;

                runTic = tic;
                sdiIdsBefore = batch_sim.IO.safeSdiRunIds();

                try
                    if ~frActive
                        % Full structural reset & maneuver setup
                        batch_sim.Workspace.disableFastRestart(mdl);
                        batch_sim.ResourceGate.restoreStartFcn(startHook);
                        startHook.attached = false;
                        batch_sim.Workspace.restoreBaseline(mdl, baseline);

                        [configMode, configNote] = batch_sim.Maneuvers.configure( ...
                            mdl, runSpec, cfg.enableFallbackManeuvers);
                        groupConfigMode = configMode;
                        groupConfigNote = configNote;
                        res.configMode  = configMode;

                        if strcmp(configMode, 'skipped')
                            res.status     = 'SKIPPED';
                            res.simMode    = 'skipped';
                            res.wallTime_s = toc(runTic);
                            res.message    = configNote;
                            grpResults(k)  = res;
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_skip', 'workerLabel', workerLabel, ...
                                'index', iRun, 'maneuver', runSpec.maneuver, ...
                                'tag', runSpec.tag, 'message', configNote));
                            continue;
                        end

                        if batch_sim.Logging.isSignalLoggingEnabled(mdl) && ~isempty(cfg.logBuses)
                            batch_sim.Logging.applyBusSelection(mdl, cfg.logBuses);
                        end
                        groupDefaultStopTime = get_param(mdl, 'StopTime');
                        tweaksDesc = batch_sim.Tweaks.applyAll(mdl, runSpec, baseline);
                        res.tweaksDesc = tweaksDesc;

                        stopTimeStr = batch_sim.Execution.resolveStopTimeStr(runSpec, groupDefaultStopTime);

                        % Serialize concurrent cold compiles across parallel workers to cap RAM spikes;
                        % StartFcn releases the gate automatically the instant compilation ends.
                        compileGate = [];
                        if execCtx.isParallel && isfield(cfg, 'staggerCompile') && logical(cfg.staggerCompile)
                            compileGate = batch_sim.ResourceGate.acquireCompileGate( ...
                                execCtx.projectRoot, workerLabel, progressSink, cfg);
                            startHook = batch_sim.ResourceGate.attachStartFcnGateRelease(mdl, compileGate);
                            % Refresh frCleanup with updated startHook
                            frCleanup = onCleanup(@() batch_sim.Execution.cleanupGroupState(mdl, startHook)); %#ok<NASGU>
                        end

                        if useFR
                            set_param(mdl, 'FastRestart', 'on');
                            frActive = true;
                            simModeLabel = sprintf('FR compile, t=%ss', stopTimeStr);
                        else
                            simModeLabel = sprintf('Normal, t=%ss', stopTimeStr);
                        end

                        batch_sim.Progress.emit(progressSink, struct( ...
                            'type', 'run_start', 'workerLabel', workerLabel, ...
                            'index', iRun, 'maneuver', runSpec.maneuver, ...
                            'tag', runSpec.tag, 'tweaks', tweaksDesc, 'simMode', simModeLabel, ...
                            'mem', batch_sim.BatchLog.sampleMemory()));
                        if ~isempty(configNote) && ~strcmp(configMode, 'native')
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_info', 'workerLabel', workerLabel, ...
                                'message', sprintf('[config:%s] %s', configMode, configNote)));
                        end

                        progGuard = batch_sim.Execution.startSimProgressMonitor( ...
                            mdl, runSpec, stopTimeStr, iRun, false, workerLabel, progressSink); %#ok<NASGU>
                        out = batch_sim.Execution.runSimWithGate(mdl, cfg.suppressSimWarnings, stopTimeStr, compileGate);
                        clear progGuard;
                        if ~isempty(out.ErrorMessage)
                            error('sm_car_batch_sim:SimFailed', '%s', out.ErrorMessage);
                        end
                        res.fastRestartUsed = false; % First run performs the compile
                        res.simMode         = 'normal';
                    else
                        % Fast Restart warm path: reset only tunable parameters & re-apply
                        res.configMode = groupConfigMode;
                        try
                            tweaksDesc = batch_sim.Tweaks.applyTunableFastRestart(mdl, runSpec, baseline);
                            res.tweaksDesc = tweaksDesc;

                            stopTimeStr = batch_sim.Execution.resolveStopTimeStr(runSpec, groupDefaultStopTime);
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_start', 'workerLabel', workerLabel, ...
                                'index', iRun, 'maneuver', runSpec.maneuver, ...
                                'tag', runSpec.tag, 'tweaks', tweaksDesc, ...
                                'simMode', sprintf('FR warm, t=%ss', stopTimeStr), ...
                                'mem', batch_sim.BatchLog.sampleMemory()));

                            progGuard = batch_sim.Execution.startSimProgressMonitor( ...
                                mdl, runSpec, stopTimeStr, iRun, false, workerLabel, progressSink); %#ok<NASGU>
                            out = batch_sim.Execution.runSim(mdl, cfg.suppressSimWarnings, stopTimeStr);
                            clear progGuard;
                            if ~isempty(out.ErrorMessage)
                                error('sm_car_batch_sim:FastRestartSimFailed', '%s', out.ErrorMessage);
                            end
                            res.fastRestartUsed = true;
                            res.simMode         = 'fast-restart';
                        catch ME_fr
                            clear progGuard;
                            % Safe automatic fallback to full non-Fast-Restart simulation
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_warn', 'workerLabel', workerLabel, ...
                                'index', iRun, 'errorId', ME_fr.identifier, ...
                                'message', sprintf('FastRestart fallback (%s) -- retrying full recompile', ME_fr.message), ...
                                'mem', batch_sim.BatchLog.sampleMemory()));
                            batch_sim.Workspace.disableFastRestart(mdl);
                            batch_sim.ResourceGate.restoreStartFcn(startHook);
                            startHook.attached = false;
                            frActive = false;
                            batch_sim.Workspace.restoreBaseline(mdl, baseline);
                            [configMode, configNote] = batch_sim.Maneuvers.configure( ...
                                mdl, runSpec, cfg.enableFallbackManeuvers);
                            groupConfigMode = configMode;
                            groupConfigNote = configNote;
                            res.configMode  = configMode;
                            if batch_sim.Logging.isSignalLoggingEnabled(mdl) && ~isempty(cfg.logBuses)
                            batch_sim.Logging.applyBusSelection(mdl, cfg.logBuses);
                        end
                        groupDefaultStopTime = get_param(mdl, 'StopTime');
                            tweaksDesc = batch_sim.Tweaks.applyAll(mdl, runSpec, baseline);
                            res.tweaksDesc = tweaksDesc;
                            stopTimeStr = batch_sim.Execution.resolveStopTimeStr(runSpec, groupDefaultStopTime);

                            compileGate = [];
                            if execCtx.isParallel && isfield(cfg, 'staggerCompile') && logical(cfg.staggerCompile)
                                compileGate = batch_sim.ResourceGate.acquireCompileGate( ...
                                    execCtx.projectRoot, workerLabel, progressSink, cfg);
                                startHook = batch_sim.ResourceGate.attachStartFcnGateRelease(mdl, compileGate);
                                frCleanup = onCleanup(@() batch_sim.Execution.cleanupGroupState(mdl, startHook)); %#ok<NASGU>
                            end
                            progGuard = batch_sim.Execution.startSimProgressMonitor( ...
                                mdl, runSpec, stopTimeStr, iRun, false, workerLabel, progressSink); %#ok<NASGU>
                            out = batch_sim.Execution.runSimWithGate(mdl, cfg.suppressSimWarnings, stopTimeStr, compileGate);
                            clear progGuard;
                            if ~isempty(out.ErrorMessage)
                                error('sm_car_batch_sim:SimFailed', '%s', out.ErrorMessage);
                            end
                            res.fastRestartUsed = false;
                            res.simMode         = 'normal';
                        end
                    end

                    % Extract SDI / sm_car_plot_data-compatible Dataset:
                    % prefer typed root outport `out.yout` (OutBus), falling back to
                    % legacy signal-logged `out.logsout_sm_car` if enabled.
                    [rawData, outSource] = batch_sim.Logging.extractDataset(out);

                    simEndTime = batch_sim.Logging.extractEndTime(out, rawData);
                    data = batch_sim.Logging.filterDataset( ...
                        rawData, cfg.logBuses, cfg.logElements, cfg.logSignalPaths, outSource);
                    if data.numElements == 0
                        error('sm_car_batch_sim:EmptyFilteredOutput', ...
                            'Signal filter matched 0 signals in %s.', outSource);
                    end
                    clear rawData;

                    % Save `.mat` containing `data` (matching SDI MAT export)
                    baseName = batch_sim.IO.buildFilename(iRun, runSpec);
                    matPath  = fullfile(cfg.outputDir, [baseName '.mat']);
                    batch_sim.IO.saveDatasetMat(matPath, data, cfg.matVersion);

                    fInfo = dir(matPath);
                    fileSizeMB = fInfo.bytes / (1024^2);

                    res.status       = 'OK';
                    res.simEndTime_s = simEndTime;
                    res.wallTime_s   = toc(runTic);
                    res.numElements  = data.numElements;
                    res.matFile      = matPath;
                    res.fileSizeMB   = fileSizeMB;
                    res.message      = groupConfigNote;

                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_done', 'workerLabel', workerLabel, ...
                        'index', iRun, 'maneuver', runSpec.maneuver, 'tag', runSpec.tag, ...
                        'configMode', res.configMode, 'simMode', res.simMode, ...
                        'tweaksDesc', res.tweaksDesc, ...
                        'fastRestartUsed', res.fastRestartUsed, 'outSource', outSource, ...
                        'simEndTime_s', simEndTime, 'wallTime_s', res.wallTime_s, ...
                        'numElements', data.numElements, 'matFile', matPath, ...
                        'fileSizeMB', fileSizeMB, 'message', groupConfigNote, ...
                        'mem', batch_sim.BatchLog.sampleMemory()));

                    clear out data;

                catch ME
                    batch_sim.Workspace.disableFastRestart(mdl);
                    batch_sim.ResourceGate.restoreStartFcn(startHook);
                    startHook.attached = false;
                    frActive = false;
                    res.status     = 'FAILED';
                    if isempty(res.simMode), res.simMode = 'normal'; end
                    res.wallTime_s = toc(runTic);
                    res.message    = ME.message;
                    errReport = batch_sim.BatchLog.formatException(ME);
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_fail', 'workerLabel', workerLabel, ...
                        'workerPid', batch_sim.Execution.currentPid(), ...
                        'index', iRun, 'maneuver', runSpec.maneuver, 'tag', runSpec.tag, ...
                        'wallTime_s', res.wallTime_s, 'message', ME.message, ...
                        'errorId', ME.identifier, 'errorReport', errReport, ...
                        'runSpec', runSpec, 'mem', batch_sim.BatchLog.sampleMemory()));
                    if ~cfg.continueOnError
                        batch_sim.IO.cleanupNewSdiRuns(sdiIdsBefore, cfg.clearSdiAfterRun);
                        rethrow(ME);
                    end
                end

                grpResults(k) = res;
                batch_sim.IO.cleanupNewSdiRuns(sdiIdsBefore, cfg.clearSdiAfterRun);
            end

            batch_sim.Execution.cleanupGroupState(mdl, startHook);
        end

        function out = runSim(mdl, suppressWarnings, stopTimeStr)
            if suppressWarnings
                prevWarn = warning('off', 'all');
                warnGuard = onCleanup(@() warning(prevWarn)); %#ok<NASGU>
            end
            if nargin >= 3 && ~isempty(stopTimeStr)
                out = sim(mdl, ...
                    'ReturnWorkspaceOutputs', 'on', ...
                    'CaptureErrors', 'on', ...
                    'StopTime', char(stopTimeStr));
            else
                out = sim(mdl, ...
                    'ReturnWorkspaceOutputs', 'on', ...
                    'CaptureErrors', 'on');
            end
        end

        function out = runRapidSim(mdl, suppressWarnings, stopTimeStr, useSignalLogging)
            if nargin < 4
                useSignalLogging = false;
            end
            if suppressWarnings
                prevWarn = warning('off', 'all');
                warnGuard = onCleanup(@() warning(prevWarn)); %#ok<NASGU>
            end
            args = { ...
                'SimulationMode', 'rapid-accelerator', ...
                'RapidAcceleratorUpToDateCheck', 'off', ...
                'ReturnWorkspaceOutputs', 'on', ...
                'CaptureErrors', 'on'};
            if nargin >= 3 && ~isempty(stopTimeStr)
                args = [args, {'StopTime', char(stopTimeStr)}];
            end
            if logical(useSignalLogging)
                args = [args, {'SaveOutput', 'off', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout_sm_car'}];
            end
            out = sim(mdl, args{:});
        end
    end

    methods (Static, Access = private)
        function grpResults = runRapidGroup(mdl, grp, baseline, cfg, totalRuns, workerLabel, progressSink, execCtx)
            rapidMeta = grp.rapidTarget;
            nGrp = numel(grp.indices);
            grpResults = repmat(batch_sim.Config.emptyResult(), nGrp, 1);

            baseCacheDir = execCtx.baseCacheDir;
            if isempty(baseCacheDir)
                baseCacheDir = fullfile(execCtx.projectRoot, 'work', 'par_worker_serial');
            end

            % Sync lightweight runtime Rapid Accelerator subset into this worker's isolated slot
            tSeed = tic;
            rapidSlotDir = batch_sim.RapidAccel.seedWorkerRapidSlot(baseCacheDir, mdl, rapidMeta);
            seedElapsed = toc(tSeed);
            if seedElapsed > 0.05
                batch_sim.Progress.emit(progressSink, struct( ...
                    'type', 'run_info', 'workerLabel', workerLabel, ...
                    'message', sprintf('Synced Rapid target "%s" runtime into slot (%.2f s)', ...
                        rapidMeta.targetKey, seedElapsed)));
            end

            origFgc = Simulink.fileGenControl('getConfig');
            fgcGuard = onCleanup(@() batch_sim.Execution.restoreFileGenControlSafe(origFgc)); %#ok<NASGU>

            Simulink.fileGenControl('set', ...
                'CacheFolder', rapidSlotDir, ...
                'CodeGenFolder', rapidSlotDir, ...
                'createDir', true);
            batch_sim.Workspace.disableFastRestart(mdl);

            defaultStop = char(rapidMeta.defaultStopTime);
            cfgMode     = char(rapidMeta.configMode);
            cfgNote     = char(rapidMeta.configNote);
            useSigLog   = isfield(rapidMeta, 'useSignalLogging') && logical(rapidMeta.useSignalLogging);

            for k = 1:nGrp
                iRun    = grp.indices(k);
                runSpec = grp.runs{k};

                res = batch_sim.Config.emptyResult();
                res.index      = iRun;
                res.maneuver   = runSpec.maneuver;
                res.tag        = runSpec.tag;
                res.configMode = cfgMode;

                runTic = tic;
                sdiIdsBefore = batch_sim.IO.safeSdiRunIds();

                try
                    tweaksDesc  = batch_sim.RapidAccel.patchBuildRtp(rapidSlotDir, mdl, rapidMeta, runSpec);
                    stopTimeStr = batch_sim.Execution.resolveStopTimeStr(runSpec, defaultStop);
                    res.tweaksDesc = tweaksDesc;

                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_start', 'workerLabel', workerLabel, ...
                        'index', iRun, 'maneuver', runSpec.maneuver, ...
                        'tag', runSpec.tag, 'tweaks', tweaksDesc, ...
                        'simMode', sprintf('Rapid, t=%ss', stopTimeStr), ...
                        'mem', batch_sim.BatchLog.sampleMemory()));

                    usedRapid = true;
                    try
                        progGuard = batch_sim.Execution.startSimProgressMonitor( ...
                            mdl, runSpec, stopTimeStr, iRun, true, workerLabel, progressSink); %#ok<NASGU>
                        out = batch_sim.Execution.runRapidSim(mdl, cfg.suppressSimWarnings, stopTimeStr, useSigLog);
                        clear progGuard;
                        if ~isempty(out.ErrorMessage)
                            error('sm_car_batch_sim:RapidSimFailed', '%s', out.ErrorMessage);
                        end
                    catch ME_ra
                        clear progGuard;
                        if ~cfg.rapidFallbackToNormal
                            rethrow(ME_ra);
                        end
                        % Automatic fallback to Normal mode for this run
                        usedRapid = false;
                        batch_sim.Progress.emit(progressSink, struct( ...
                            'type', 'run_warn', 'workerLabel', workerLabel, ...
                            'index', iRun, 'errorId', ME_ra.identifier, ...
                            'message', sprintf('Rapid Accelerator fallback (%s) -- retrying in Normal mode', ME_ra.message), ...
                            'mem', batch_sim.BatchLog.sampleMemory()));

                        batch_sim.Execution.restoreFileGenControlSafe(origFgc);
                        batch_sim.Workspace.prepareModel(mdl, cfg);
                        batch_sim.Workspace.restoreBaseline(mdl, baseline);
                        [fbMode, fbNote] = batch_sim.Maneuvers.configure(mdl, runSpec, cfg.enableFallbackManeuvers);
                        res.configMode = fbMode;
                        cfgNote        = fbNote;
                        fbDefaultStop  = get_param(mdl, 'StopTime');
                        res.tweaksDesc = batch_sim.Tweaks.applyAll(mdl, runSpec, baseline);
                        fbStopStr      = batch_sim.Execution.resolveStopTimeStr(runSpec, fbDefaultStop);

                        compileGate = [];
                        startHook = struct('attached', false, 'origStartFcn', '', 'mdl', char(mdl));
                        if execCtx.isParallel && isfield(cfg, 'staggerCompile') && logical(cfg.staggerCompile)
                            compileGate = batch_sim.ResourceGate.acquireCompileGate( ...
                                execCtx.projectRoot, workerLabel, progressSink, cfg);
                            startHook = batch_sim.ResourceGate.attachStartFcnGateRelease(mdl, compileGate);
                        end
                        fbCleanup = onCleanup(@() batch_sim.ResourceGate.restoreStartFcn(startHook)); %#ok<NASGU>
                        progGuard = batch_sim.Execution.startSimProgressMonitor( ...
                            mdl, runSpec, fbStopStr, iRun, false, workerLabel, progressSink); %#ok<NASGU>
                        out = batch_sim.Execution.runSimWithGate(mdl, cfg.suppressSimWarnings, fbStopStr, compileGate);
                        clear progGuard;
                        clear fbCleanup;
                        if ~isempty(out.ErrorMessage)
                            error('sm_car_batch_sim:SimFailed', '%s', out.ErrorMessage);
                        end

                        % Re-select Rapid slot folder for subsequent runs in this group
                        Simulink.fileGenControl('set', ...
                            'CacheFolder', rapidSlotDir, ...
                            'CodeGenFolder', rapidSlotDir, ...
                            'createDir', true);
                    end

                    [rawData, outSource] = batch_sim.Logging.extractDataset(out);
                    simEndTime = batch_sim.Logging.extractEndTime(out, rawData);
                    data = batch_sim.Logging.filterDataset( ...
                        rawData, cfg.logBuses, cfg.logElements, cfg.logSignalPaths, outSource);
                    if data.numElements == 0
                        error('sm_car_batch_sim:EmptyFilteredOutput', ...
                            'Signal filter matched 0 signals in %s.', outSource);
                    end
                    clear rawData;

                    baseName = batch_sim.IO.buildFilename(iRun, runSpec);
                    matPath  = fullfile(cfg.outputDir, [baseName '.mat']);
                    batch_sim.IO.saveDatasetMat(matPath, data, cfg.matVersion);

                    fInfo = dir(matPath);
                    fileSizeMB = fInfo.bytes / (1024^2);

                    res.status          = 'OK';
                    res.fastRestartUsed = false;
                    if usedRapid
                        res.simMode = 'rapid-accelerator';
                    else
                        res.simMode = 'normal';
                    end
                    res.simEndTime_s = simEndTime;
                    res.wallTime_s   = toc(runTic);
                    res.numElements  = data.numElements;
                    res.matFile      = matPath;
                    res.fileSizeMB   = fileSizeMB;
                    res.message      = cfgNote;

                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_done', 'workerLabel', workerLabel, ...
                        'index', iRun, 'maneuver', runSpec.maneuver, 'tag', runSpec.tag, ...
                        'configMode', res.configMode, 'simMode', res.simMode, ...
                        'tweaksDesc', res.tweaksDesc, ...
                        'fastRestartUsed', false, 'outSource', outSource, ...
                        'simEndTime_s', simEndTime, 'wallTime_s', res.wallTime_s, ...
                        'numElements', data.numElements, 'matFile', matPath, ...
                        'fileSizeMB', fileSizeMB, 'message', cfgNote, ...
                        'mem', batch_sim.BatchLog.sampleMemory()));

                    clear out data;

                catch ME
                    res.status     = 'FAILED';
                    res.simMode    = 'rapid-accelerator';
                    res.wallTime_s = toc(runTic);
                    res.message    = ME.message;
                    errReport = batch_sim.BatchLog.formatException(ME);
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_fail', 'workerLabel', workerLabel, ...
                        'workerPid', batch_sim.Execution.currentPid(), ...
                        'index', iRun, 'maneuver', runSpec.maneuver, 'tag', runSpec.tag, ...
                        'wallTime_s', res.wallTime_s, 'message', ME.message, ...
                        'errorId', ME.identifier, 'errorReport', errReport, ...
                        'runSpec', runSpec, 'mem', batch_sim.BatchLog.sampleMemory()));
                    if ~cfg.continueOnError
                        batch_sim.IO.cleanupNewSdiRuns(sdiIdsBefore, cfg.clearSdiAfterRun);
                        rethrow(ME);
                    end
                end

                grpResults(k) = res;
                batch_sim.IO.cleanupNewSdiRuns(sdiIdsBefore, cfg.clearSdiAfterRun);
            end
        end

        function guard = startSimProgressMonitor(mdl, runSpec, stopTimeStr, iRun, isRapid, workerLabel, progressSink)
            % Lightweight worker-side timer that emits live progress events to the TUI:
            %   - Normal / FR: exact SimulationStatus + SimulationTime / StopTime (%)
            %   - Rapid Accel: periodic elapsed heartbeat (Progress.m adds ETA once rated)
            guard = [];
            if isempty(progressSink)
                return;
            end
            stopVal = str2double(char(stopTimeStr));
            if isnan(stopVal) || stopVal <= 0
                stopVal = NaN;
            end
            tRun    = tic;
            manName = char(runSpec.maneuver);
            periodS = 15.0;
            if isRapid
                periodS = 30.0;
            end
            stateRef = containers.Map('KeyType', 'char', 'ValueType', 'double');
            stateRef('simStartElapsed') = NaN;
            try
                tmr = timer( ...
                    'ExecutionMode', 'fixedSpacing', ...
                    'BusyMode',      'drop', ...
                    'Period',        periodS, ...
                    'StartDelay',    periodS, ...
                    'TimerFcn',      @(~,~) batch_sim.Execution.emitSimProgressTick( ...
                        mdl, manName, stopVal, iRun, isRapid, tRun, stateRef, workerLabel, progressSink));
                start(tmr);
                guard = onCleanup(@() batch_sim.Execution.stopProgressTimerSafe(tmr));
            catch
                guard = [];
            end
        end

        function emitSimProgressTick(mdl, manName, stopVal, iRun, isRapid, tRun, stateRef, workerLabel, progressSink)
            try
                elapsed = toc(tRun);
                ev = struct( ...
                    'type',          'run_progress', ...
                    'workerLabel',   workerLabel, ...
                    'index',         iRun, ...
                    'maneuver',      manName, ...
                    'isRapid',       logical(isRapid), ...
                    'stopTime',      stopVal, ...
                    'simTime',       NaN, ...
                    'pct',           NaN, ...
                    'elapsed_s',     elapsed, ...
                    'simElapsed_s',  NaN, ...
                    'phase',         '');

                if isRapid
                    if ~isnan(stopVal)
                        ev.phase = sprintf('Rapid simulating (t_stop=%gs)...', stopVal);
                    else
                        ev.phase = 'Rapid simulating...';
                    end
                else
                    st = '';
                    try st = lower(char(get_param(mdl, 'SimulationStatus'))); catch, end
                    if strcmp(st, 'running')
                        if isnan(stateRef('simStartElapsed'))
                            stateRef('simStartElapsed') = elapsed;
                        end
                        curT = NaN;
                        try curT = double(get_param(mdl, 'SimulationTime')); catch, end
                        ev.simTime = curT;
                        ev.simElapsed_s = max(0, elapsed - stateRef('simStartElapsed'));
                        if ~isnan(curT) && ~isnan(stopVal) && stopVal > 0
                            ev.pct = min(99, max(0, 100 * curT / stopVal));
                            ev.phase = 'Simulating';
                        else
                            ev.phase = 'Simulating...';
                        end
                    elseif strcmp(st, 'initializing') || strcmp(st, 'compiling')
                        ev.phase = 'Compiling / initializing...';
                    else
                        return; % Don't emit spurious tick once stopped
                    end
                end
                batch_sim.Progress.emit(progressSink, ev);
            catch
            end
        end

        function stopProgressTimerSafe(tmr)
            try
                if ~isempty(tmr) && isvalid(tmr)
                    stop(tmr);
                    delete(tmr);
                end
            catch
            end
        end

        function out = runSimWithGate(mdl, suppressWarnings, stopTimeStr, compileGate)
            if ~isempty(compileGate) && isa(compileGate, 'batch_sim.ResourceGate')
                gateGuard = onCleanup(@() compileGate.release()); %#ok<NASGU>
            end
            out = batch_sim.Execution.runSim(mdl, suppressWarnings, stopTimeStr);
        end

        function cleanupGroupState(mdl, startHook)
            batch_sim.Workspace.disableFastRestart(mdl);
            batch_sim.ResourceGate.restoreStartFcn(startHook);
        end

        function restoreFileGenControlSafe(origFgc)
            try
                Simulink.fileGenControl('set', ...
                    'CacheFolder', origFgc.CacheFolder, ...
                    'CodeGenFolder', origFgc.CodeGenFolder);
            catch
            end
        end
        function [key, isTunableSafe] = computeFastRestartKey(runSpec, idx)
            % Any mass tweak or custom hook may alter compile-time Simscape parameters,
            % so isolate those runs into their own non-Fast-Restart group.
            hasMass = ~isempty(runSpec.massKg) || ~isempty(runSpec.massDeltaKg) || ~isempty(runSpec.massScale);
            hasCustom = ~isempty(runSpec.customHook) || ~isempty(strtrim(char(runSpec.customHookExpr)));
            if hasMass || hasCustom
                key = sprintf('__single_%d__', idx);
                isTunableSafe = false;
                return;
            end

            manName  = lower(strtrim(batch_sim.Maneuvers.canonicalize(runSpec.maneuver)));
            tireCls  = lower(strtrim(batch_sim.Maneuvers.resolveTireClass(manName, runSpec.tireClass)));
            ctrlMode = lower(strtrim(batch_sim.Tweaks.resolveTargetController(runSpec)));
            spdStr   = num2str(runSpec.targetSpeedKph);
            rsStr    = batch_sim.Execution.serializeRampArgs(runSpec.rampSteerArgs);

            key = sprintf('%s|%s|%s|%s|%s', manName, tireCls, ctrlMode, spdStr, rsStr);
            isTunableSafe = true;
        end

        function s = serializeRampArgs(args)
            if isempty(args)
                s = '';
            elseif iscell(args)
                parts = cell(1, numel(args));
                for k = 1:numel(args)
                    if isempty(args{k}) || (isnumeric(args{k}) && isnan(args{k}))
                        parts{k} = 'NaN';
                    else
                        parts{k} = num2str(args{k});
                    end
                end
                s = strjoin(parts, ',');
            else
                s = mat2str(args);
            end
        end

        function stopTimeStr = resolveStopTimeStr(runSpec, defaultStopTimeStr)
            if ~isempty(runSpec.stopTime)
                stopTimeStr = num2str(runSpec.stopTime, '%.6g');
            else
                stopTimeStr = char(defaultStopTimeStr);
            end
        end

        function pid = currentPid()
            pid = 0;
            try
                if exist('matlabProcessID', 'builtin') || exist('matlabProcessID', 'file')
                    pid = matlabProcessID();
                else
                    pid = feature('getpid'); %#ok<FEATGPID>
                end
            catch
            end
        end
    end
end

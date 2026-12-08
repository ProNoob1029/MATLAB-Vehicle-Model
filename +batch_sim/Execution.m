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

        function groups = expandRapidGroupsForWorkStealing(execGroups, effWorkers)
            % Unpacks confirmed Rapid Accelerator groups into 1-run work-stealing
            % tasks when running in parallel (effWorkers > 1), sorted by descending
            % estimated duration (LPT scheduling) so heterogeneous-duration sweeps
            % balance dynamically across workers with zero model reload or sync cost.
            % Normal + FastRestart groups stay intact to preserve Fast Restart reuse.
            groups = execGroups;
            if effWorkers <= 1 || isempty(execGroups)
                return;
            end

            normalGroups = {};
            rapidTasks   = {};
            rapidCosts   = [];
            rapidIdx     = [];

            for g = 1:numel(execGroups)
                grp = execGroups{g};
                isRa = isfield(grp, 'useRapidAccel') && logical(grp.useRapidAccel) && ...
                    isfield(grp, 'rapidTarget') && ~isempty(grp.rapidTarget);
                if ~isRa
                    normalGroups{end+1} = grp; %#ok<AGROW>
                    continue;
                end

                rt = grp.rapidTarget;
                defaultStop = 40.0;
                if isfield(rt, 'defaultStopTime') && ~isempty(rt.defaultStopTime)
                    ds = str2double(char(rt.defaultStopTime));
                    if isfinite(ds) && ds > 0
                        defaultStop = ds;
                    end
                end
                rateFactor = 1.0;
                if isfield(rt, 'secPerSimSec') && isnumeric(rt.secPerSimSec) && ...
                        isscalar(rt.secPerSimSec) && isfinite(rt.secPerSimSec) && rt.secPerSimSec > 0
                    rateFactor = double(rt.secPerSimSec);
                end

                for k = 1:numel(grp.indices)
                    rSpec = grp.runs{k};
                    stopVal = defaultStop;
                    if ~isempty(rSpec.stopTime) && isnumeric(rSpec.stopTime) && ...
                            isfinite(double(rSpec.stopTime)) && double(rSpec.stopTime) > 0
                        stopVal = double(rSpec.stopTime);
                    end
                    task = struct( ...
                        'indices',          grp.indices(k), ...
                        'runs',             {grp.runs(k)}, ...
                        'allowFastRestart', false, ...
                        'allowRapidAccel',  true, ...
                        'useRapidAccel',    true, ...
                        'rapidTarget',      rt, ...
                        'workStealing',     true);
                    rapidTasks{end+1} = task; %#ok<AGROW>
                    rapidCosts(end+1) = stopVal * rateFactor; %#ok<AGROW>
                    rapidIdx(end+1)   = grp.indices(k); %#ok<AGROW>
                end
            end

            if isempty(rapidTasks)
                return;
            end

            % Sort Rapid tasks LPT (longest estimated duration first, tie-break by index)
            [~, order] = sortrows([-rapidCosts(:), rapidIdx(:)]);
            rapidTasks = rapidTasks(order);

            % Dispatch heavier Normal+FR groups first so fallbacks never trail at the end,
            % followed by LPT-ordered Rapid work-stealing tasks.
            combined = [normalGroups(:); rapidTasks(:)];
            groups = combined;
        end

        function grpResults = runGroup(mdl, grp, baseline, cfg, ~, workerPrefix, progressSink, execCtx)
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
                    mdl, grp, baseline, cfg, workerLabel, progressSink, execCtx);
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

            frCleanup = onCleanup(@() batch_sim.Execution.cleanupGroupState(mdl, startHook));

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
                        batch_sim.ResourceGate.restoreStartFcn(startHook);
                        startHook.attached = false;
                        [out, coldInfo] = batch_sim.Execution.runColdNormalSim( ...
                            mdl, runSpec, baseline, cfg, iRun, useFR, true, workerLabel, progressSink, execCtx);
                        groupConfigMode      = coldInfo.configMode;
                        groupConfigNote      = coldInfo.configNote;
                        groupDefaultStopTime = coldInfo.defaultStopTime;
                        frActive             = coldInfo.frActive;
                        startHook            = coldInfo.startHook;
                        frCleanup = onCleanup(@() batch_sim.Execution.cleanupGroupState(mdl, startHook));
                        res.configMode       = coldInfo.configMode;
                        res.tweaksDesc       = coldInfo.tweaksDesc;

                        if strcmp(coldInfo.configMode, 'skipped')
                            res.status     = 'SKIPPED';
                            res.simMode    = 'skipped';
                            res.wallTime_s = toc(runTic);
                            res.message    = coldInfo.configNote;
                            grpResults(k)  = res;
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_skip', 'workerLabel', workerLabel, ...
                                'index', iRun, 'maneuver', runSpec.maneuver, ...
                                'tag', runSpec.tag, 'message', coldInfo.configNote));
                            continue;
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
                            batch_sim.ResourceGate.restoreStartFcn(startHook);
                            startHook.attached = false;
                            frActive = false;

                            [out, coldInfo] = batch_sim.Execution.runColdNormalSim( ...
                                mdl, runSpec, baseline, cfg, iRun, false, false, workerLabel, progressSink, execCtx);
                            groupConfigMode      = coldInfo.configMode;
                            groupConfigNote      = coldInfo.configNote;
                            groupDefaultStopTime = coldInfo.defaultStopTime;
                            startHook            = coldInfo.startHook;
                            frCleanup = onCleanup(@() batch_sim.Execution.cleanupGroupState(mdl, startHook));
                            res.configMode       = coldInfo.configMode;
                            res.tweaksDesc       = coldInfo.tweaksDesc;
                            res.fastRestartUsed  = false;
                            res.simMode          = 'normal';
                        end
                    end

                    res = batch_sim.Execution.finalizeRunOutput( ...
                        res, out, iRun, runSpec, cfg, runTic, groupConfigNote, workerLabel, progressSink);
                    clear out;

                catch ME
                    batch_sim.Workspace.disableFastRestart(mdl);
                    batch_sim.ResourceGate.restoreStartFcn(startHook);
                    startHook.attached = false;
                    frActive = false;
                    res = batch_sim.Execution.recordRunFailure( ...
                        res, ME, iRun, runSpec, runTic, 'normal', workerLabel, progressSink);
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
        function [out, info] = runColdNormalSim(mdl, runSpec, baseline, cfg, iRun, enableFR, emitStartEvent, workerLabel, progressSink, execCtx)
            % Unified cold Normal / FastRestart compile-and-sim path shared by
            % initial group runs, FastRestart fallbacks, and Rapid fallbacks.
            out  = [];
            info = struct( ...
                'configMode', '', 'configNote', '', 'tweaksDesc', '', ...
                'defaultStopTime', '', 'frActive', false, ...
                'startHook', struct('attached', false, 'origStartFcn', '', 'mdl', char(mdl)));

            batch_sim.Workspace.disableFastRestart(mdl);
            batch_sim.Workspace.restoreBaseline(mdl, baseline);

            [info.configMode, info.configNote] = batch_sim.Maneuvers.configure( ...
                mdl, runSpec, cfg.enableFallbackManeuvers);
            if strcmp(info.configMode, 'skipped')
                return;
            end

            if batch_sim.Logging.isSignalLoggingEnabled(mdl) && ~isempty(cfg.logBuses)
                batch_sim.Logging.applyBusSelection(mdl, cfg.logBuses);
            end
            info.defaultStopTime = get_param(mdl, 'StopTime');
            info.tweaksDesc      = batch_sim.Tweaks.applyAll(mdl, runSpec, baseline);
            stopTimeStr          = batch_sim.Execution.resolveStopTimeStr(runSpec, info.defaultStopTime);

            compileGate = [];
            if execCtx.isParallel && batch_sim.ResourceGate.shouldUseCompileGate(cfg)
                compileGate    = batch_sim.ResourceGate.acquireCompileGate( ...
                    execCtx.projectRoot, workerLabel, progressSink, cfg);
                info.startHook = batch_sim.ResourceGate.attachStartFcnGateRelease(mdl, compileGate);
            end

            if enableFR
                set_param(mdl, 'FastRestart', 'on');
                info.frActive = true;
                simModeLabel  = sprintf('FR compile, t=%ss', stopTimeStr);
            else
                simModeLabel  = sprintf('Normal, t=%ss', stopTimeStr);
            end

            if emitStartEvent
                batch_sim.Progress.emit(progressSink, struct( ...
                    'type', 'run_start', 'workerLabel', workerLabel, ...
                    'index', iRun, 'maneuver', runSpec.maneuver, ...
                    'tag', runSpec.tag, 'tweaks', info.tweaksDesc, 'simMode', simModeLabel, ...
                    'mem', batch_sim.BatchLog.sampleMemory()));
                if ~isempty(info.configNote) && ~strcmp(info.configMode, 'native')
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_info', 'workerLabel', workerLabel, ...
                        'message', sprintf('[config:%s] %s', info.configMode, info.configNote)));
                end
            end

            progGuard = batch_sim.Execution.startSimProgressMonitor( ...
                mdl, runSpec, stopTimeStr, iRun, false, workerLabel, progressSink); %#ok<NASGU>
            try
                out = batch_sim.Execution.runSimWithGate(mdl, cfg.suppressSimWarnings, stopTimeStr, compileGate);
                clear progGuard;
                if ~isempty(out.ErrorMessage)
                    error('sm_car_batch_sim:SimFailed', '%s', out.ErrorMessage);
                end
            catch ME
                clear progGuard;
                batch_sim.Execution.cleanupGroupState(mdl, info.startHook);
                rethrow(ME);
            end
            if ~enableFR
                batch_sim.ResourceGate.restoreStartFcn(info.startHook);
                info.startHook.attached = false;
            end
        end

        function grpResults = runRapidGroup(mdl, grp, baseline, cfg, workerLabel, progressSink, execCtx)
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
            fgcGuard = onCleanup(@() batch_sim.Util.restoreFileGenControlSafe(origFgc)); %#ok<NASGU>
            origRunDir = pwd;
            cd(rapidSlotDir);
            runDirGuard = onCleanup(@() batch_sim.RapidAccel.restoreDirSafe(origRunDir)); %#ok<NASGU>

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
                    rapidTKey = '';
                    if isfield(rapidMeta, 'targetKey') && ~isempty(rapidMeta.targetKey)
                        rapidTKey = char(rapidMeta.targetKey);
                    end
                    try
                        progGuard = batch_sim.Execution.startSimProgressMonitor( ...
                            mdl, runSpec, stopTimeStr, iRun, true, workerLabel, progressSink, rapidTKey); %#ok<NASGU>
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

                        batch_sim.RapidAccel.restoreDirSafe(origRunDir);
                        batch_sim.Util.restoreFileGenControlSafe(origFgc);
                        batch_sim.Workspace.prepareModel(mdl, cfg);
                        [out, fbInfo] = batch_sim.Execution.runColdNormalSim( ...
                            mdl, runSpec, baseline, cfg, iRun, false, false, workerLabel, progressSink, execCtx);
                        batch_sim.ResourceGate.restoreStartFcn(fbInfo.startHook);
                        res.configMode = fbInfo.configMode;
                        res.tweaksDesc = fbInfo.tweaksDesc;
                        cfgNote        = fbInfo.configNote;

                        % Re-select Rapid slot folder for subsequent runs in this group
                        Simulink.fileGenControl('set', ...
                            'CacheFolder', rapidSlotDir, ...
                            'CodeGenFolder', rapidSlotDir, ...
                            'createDir', true);
                    end

                    res.fastRestartUsed = false;
                    doneRapidKey = '';
                    if usedRapid
                        res.simMode  = 'rapid-accelerator';
                        doneRapidKey = rapidTKey;
                    else
                        res.simMode  = 'normal';
                    end
                    res = batch_sim.Execution.finalizeRunOutput( ...
                        res, out, iRun, runSpec, cfg, runTic, cfgNote, workerLabel, progressSink, doneRapidKey);
                    clear out;

                catch ME
                    res = batch_sim.Execution.recordRunFailure( ...
                        res, ME, iRun, runSpec, runTic, 'rapid-accelerator', workerLabel, progressSink);
                    if ~cfg.continueOnError
                        batch_sim.IO.cleanupNewSdiRuns(sdiIdsBefore, cfg.clearSdiAfterRun);
                        rethrow(ME);
                    end
                end

                grpResults(k) = res;
                batch_sim.IO.cleanupNewSdiRuns(sdiIdsBefore, cfg.clearSdiAfterRun);
            end
        end

        function guard = startSimProgressMonitor(mdl, runSpec, stopTimeStr, iRun, isRapid, workerLabel, progressSink, rapidTargetKey)
            % Lightweight worker-side timer that emits live progress events to the TUI:
            %   - Normal / FR: exact SimulationStatus + SimulationTime / StopTime (%)
            %   - Rapid Accel: periodic elapsed heartbeat (Progress.m adds ETA once rated)
            if nargin < 8
                rapidTargetKey = '';
            end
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
                        mdl, manName, stopVal, iRun, isRapid, tRun, stateRef, workerLabel, progressSink, rapidTargetKey));
                start(tmr);
                guard = onCleanup(@() batch_sim.Execution.stopProgressTimerSafe(tmr));
            catch
                guard = [];
            end
        end

        function emitSimProgressTick(mdl, manName, stopVal, iRun, isRapid, tRun, stateRef, workerLabel, progressSink, rapidTargetKey)
            if nargin < 10
                rapidTargetKey = '';
            end
            try
                elapsed = toc(tRun);
                ev = struct( ...
                    'type',           'run_progress', ...
                    'workerLabel',    workerLabel, ...
                    'index',          iRun, ...
                    'maneuver',       manName, ...
                    'isRapid',        logical(isRapid), ...
                    'rapidTargetKey', char(rapidTargetKey), ...
                    'stopTime',       stopVal, ...
                    'simTime',        NaN, ...
                    'pct',            NaN, ...
                    'elapsed_s',      elapsed, ...
                    'simElapsed_s',   NaN, ...
                    'phase',          '');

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

        function res = finalizeRunOutput(res, out, iRun, runSpec, cfg, runTic, cfgNote, workerLabel, progressSink, rapidTargetKey)
            % Shared post-processing for Normal, FastRestart, and Rapid Accelerator runs:
            % extract OutBus/logsout Dataset, apply signal filters, save MAT, emit run_done.
            if nargin < 10
                rapidTargetKey = '';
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

            res.status       = 'OK';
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
                'rapidTargetKey', char(rapidTargetKey), ...
                'tweaksDesc', res.tweaksDesc, ...
                'fastRestartUsed', res.fastRestartUsed, 'outSource', outSource, ...
                'simEndTime_s', simEndTime, 'wallTime_s', res.wallTime_s, ...
                'numElements', data.numElements, 'matFile', matPath, ...
                'fileSizeMB', fileSizeMB, 'message', cfgNote, ...
                'mem', batch_sim.BatchLog.sampleMemory()));
        end

        function res = recordRunFailure(res, ME, iRun, runSpec, runTic, defaultSimMode, workerLabel, progressSink)
            res.status = 'FAILED';
            if isempty(res.simMode)
                res.simMode = defaultSimMode;
            end
            res.wallTime_s = toc(runTic);
            res.message    = ME.message;
            errReport = batch_sim.BatchLog.formatException(ME);
            batch_sim.Progress.emit(progressSink, struct( ...
                'type', 'run_fail', 'workerLabel', workerLabel, ...
                'workerPid', batch_sim.Util.currentPid(), ...
                'index', iRun, 'maneuver', runSpec.maneuver, 'tag', runSpec.tag, ...
                'wallTime_s', res.wallTime_s, 'message', ME.message, ...
                'errorId', ME.identifier, 'errorReport', errReport, ...
                'runSpec', runSpec, 'mem', batch_sim.BatchLog.sampleMemory()));
        end

        function cleanupGroupState(mdl, startHook)
            batch_sim.Workspace.disableFastRestart(mdl);
            batch_sim.ResourceGate.restoreStartFcn(startHook);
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
            mfMuStr = batch_sim.Tweaks.effectiveMfmbodyMuKey(runSpec, tireCls);
            if ~isempty(mfMuStr)
                key = [key '|' mfMuStr];
            end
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
    end
end

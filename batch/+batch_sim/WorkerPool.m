classdef WorkerPool
%BATCH_SIM.WORKERPOOL Multi-process headless MATLAB worker pool, atomic file
%   queue, stall/timeout watchdog, and R2026b headless TerminateProcess guard.

    methods (Static)
        function records = runParallel(cfg, compiledIdx, targetDirs, records, monitor, trimCoordinator)
            %RUNPARALLEL Dispatch compiled runs across bounded headless MATLAB workers.
            if nargin < 6, trimCoordinator = true; end
            queueDir = fullfile(cfg.outputDir, '.queue');
            batch_sim.WorkerPool.safeRmdir(queueDir);
            mkdir(queueDir);
            cCleanQ = onCleanup(@() batch_sim.WorkerPool.safeRmdir(queueDir));

            compiledIdx = batch_sim.WorkerPool.orderByLpt(cfg, compiledIdx);
            [workerPath, workerRelPaths, workerVars] = batch_sim.WorkerPool.resolveWorkerBundle(targetDirs{compiledIdx(1)}, monitor);
            save(fullfile(queueDir, 'batch_jobs.mat'), ...
                'cfg', 'compiledIdx', 'targetDirs', 'workerPath', 'workerRelPaths', 'workerVars');
            batch_sim.WorkerPool.trimCoordinatorMemory(trimCoordinator);

            nWorkers = min(cfg.workers, numel(compiledIdx));
            stagger  = batch_sim.WorkerPool.computeStaggerPolicy(cfg, nWorkers, compiledIdx);
            monitor.log('[parallel] Dispatching %d compiled run(s) across up to %d worker(s) (serialized load + mem release, maxConcurrentInit=%d)...', ...
                numel(compiledIdx), nWorkers, stagger.maxConcurrentInit);

            procs            = cell(1, nWorkers);
            wSpawned         = false(1, nWorkers);
            wAlive           = false(1, nWorkers);
            wLoaded          = false(1, nWorkers);
            wInitSince       = nan(1, nWorkers);
            wIdleSince       = zeros(1, nWorkers);
            wHasBootstrapped = false(1, nWorkers);
            wActive          = false(1, nWorkers);
            wTrimmedForRun   = false(1, nWorkers);

            % Spawn W1 first; remaining workers spawn incrementally once prior sm_car load & memory release complete.
            nowUtc = posixtime(datetime('now', 'TimeZone', 'UTC'));
            batch_sim.WorkerPool.clearWorkerSignals(queueDir, 1);
            procs{1}      = batch_sim.WorkerPool.spawn(queueDir, 1);
            wSpawned(1)   = true;
            wAlive(1)     = true;
            wActive(1)    = true;
            wIdleSince(1) = nowUtc;

            doneSet          = false(numel(cfg.runs), 1);
            respawns         = 0;
            maxRespawns      = nWorkers * 2;
            wLastRunIdx      = zeros(1, nWorkers);
            wLastProgT       = nan(1, nWorkers);
            wLastProgWall    = nan(1, nWorkers);
            wCpuSnap         = cell(1, nWorkers);
            wCpuLastSample   = nan(1, nWorkers);
            wLastCpuActive   = nan(1, nWorkers);
            wCpuSinceProg    = zeros(1, nWorkers);
            wStallExtLogWall = -inf(1, nWorkers);
            cpuSampleStepS   = 10.0;
            if cfg.stallTimeoutS > 0
                cpuSampleStepS = min(10.0, max(2.0, cfg.stallTimeoutS / 4));
            end
            cKill            = onCleanup(@() batch_sim.WorkerPool.cleanup(procs));

            while true
                % 1. Harvest completed results
                for k = 1:numel(compiledIdx)
                    idx = compiledIdx(k);
                    if doneSet(idx), continue; end
                    resFile = fullfile(queueDir, sprintf('result_%03d.mat', idx));
                    if isfile(resFile)
                        d = load(resFile);
                        doneSet(idx) = true;
                        records = batch_sim.Engine.recordAndPersist(records, idx, d.rec, cfg, monitor, true);
                    end
                end

                % 2. Poll spawned workers' progress, trim idle MATLAB WS once stepping, enforce timeouts, handle crashes
                anyAlive = false;
                nowUtc   = posixtime(datetime('now', 'TimeZone', 'UTC'));
                for w = 1:nWorkers
                    if ~wSpawned(w), continue; end
                    alive      = batch_sim.WorkerPool.isAlive(procs{w});
                    wAlive(w)  = alive;
                    activeFile = fullfile(queueDir, sprintf('active_W%d.json', w));
                    loadedFile = fullfile(queueDir, sprintf('loaded_W%d.flag', w));
                    if alive
                        anyAlive = true;
                        if ~wLoaded(w) && (isfile(loadedFile) || isfile(activeFile))
                            wLoaded(w)    = true;
                            wInitSince(w) = nowUtc;
                        end
                        if ~isfile(activeFile)
                            [isHung, capS, hangKind] = batch_sim.WorkerPool.isBootstrapOrIdleHung( ...
                                wHasBootstrapped(w), nowUtc - wIdleSince(w), cfg.stallTimeoutS, cfg.runTimeoutS);
                            if isHung
                                if strcmp(hangKind, 'bootstrap')
                                    monitor.log('[parallel] Worker W%d hung during bootstrap (>%.0fs); terminating.', w, capS);
                                    rsReason = 'bootstrap hang';
                                else
                                    monitor.log('[parallel] Worker W%d hung between jobs/exiting (>%.0fs); terminating.', w, capS);
                                    rsReason = 'idle hang';
                                end
                                batch_sim.WorkerPool.kill(procs{w});
                                batch_sim.WorkerPool.clearWorkerSignals(queueDir, w);
                                [procs, respawns, didSpawn] = batch_sim.WorkerPool.maybeRespawn( ...
                                    w, rsReason, queueDir, cfg, doneSet, procs, respawns, maxRespawns, compiledIdx, monitor);
                                if didSpawn
                                    wIdleSince(w)       = nowUtc;
                                    wHasBootstrapped(w) = false;
                                    wLoaded(w)          = false;
                                    wInitSince(w)       = NaN;
                                    wLastProgT(w)       = NaN;
                                    wTrimmedForRun(w)   = false;
                                    wCpuSnap{w}         = [];
                                    wCpuLastSample(w)   = NaN;
                                    wLastCpuActive(w)   = NaN;
                                    wCpuSinceProg(w)    = 0;
                                    wStallExtLogWall(w) = -inf;
                                else
                                    wActive(w) = false;
                                    wAlive(w)  = false;
                                end
                            end
                            continue;
                        end

                        wHasBootstrapped(w) = true;
                        wIdleSince(w)       = nowUtc;

                        try
                            a = jsondecode(fileread(activeFile));
                        catch
                            continue;
                        end
                        if ~isstruct(a) || ~isfield(a, 'runIndex') || ~isfield(a, 'startedAt')
                            continue;
                        end
                        wallEl   = nowUtc - double(a.startedAt);
                        seedPids = batch_sim.WorkerPool.workerSeedPids(procs{w}, a);
                        if wLastRunIdx(w) ~= a.runIndex
                            wLastRunIdx(w)      = a.runIndex;
                            wLastProgT(w)       = NaN;
                            wLastProgWall(w)    = nowUtc;
                            wInitSince(w)       = nowUtc;
                            wTrimmedForRun(w)   = false;
                            wCpuSinceProg(w)    = 0;
                            wStallExtLogWall(w) = -inf;
                            wCpuLastSample(w)   = nowUtc;
                            if cfg.stallTimeoutS > 0 && ~isempty(seedPids)
                                wCpuSnap{w} = batch_sim.WorkerPool.sampleProcessTreeCpu(seedPids);
                                if wCpuSnap{w}.ok
                                    wLastCpuActive(w) = nowUtc;
                                else
                                    wLastCpuActive(w) = NaN;
                                end
                            else
                                wCpuSnap{w}       = [];
                                wLastCpuActive(w) = NaN;
                            end
                        end
                        try
                            prog = monitor.pollProgress(w, cfg.runs(a.runIndex), a.runWorkDir, a.stopTime, wallEl, 4.0);
                            if ~isempty(prog) && (isnan(wLastProgT(w)) || prog.t > wLastProgT(w) + 1e-4)
                                wLastProgT(w)       = prog.t;
                                wLastProgWall(w)    = nowUtc;
                                wCpuSinceProg(w)    = 0;
                                wStallExtLogWall(w) = -inf;
                                if isfinite(wLastCpuActive(w))
                                    wLastCpuActive(w) = nowUtc;
                                end
                            end
                        catch
                        end

                        % Sample worker + child (matlab_sim_host) process-tree CPU time periodically
                        if cfg.stallTimeoutS > 0 && ~isempty(seedPids) && ...
                                (isnan(wCpuLastSample(w)) || (nowUtc - wCpuLastSample(w)) >= cpuSampleStepS)
                            dtSample = nowUtc - wCpuLastSample(w);
                            if ~isfinite(dtSample) || dtSample <= 0
                                dtSample = cpuSampleStepS;
                            end
                            curSnap = batch_sim.WorkerPool.sampleProcessTreeCpu(seedPids);
                            [dCpu, cpuAct] = batch_sim.WorkerPool.processTreeCpuDelta(wCpuSnap{w}, curSnap, dtSample);
                            wCpuLastSample(w) = nowUtc;
                            if curSnap.ok
                                wCpuSnap{w} = curSnap;
                                if isfinite(dCpu)
                                    wCpuSinceProg(w) = wCpuSinceProg(w) + dCpu;
                                end
                                if cpuAct || isnan(wLastCpuActive(w))
                                    wLastCpuActive(w) = nowUtc;
                                end
                            end
                        end

                        % Once matlab_sim_host crosses t >= 0.5 s, parent MATLAB.exe is idle: trim its working set.
                        if ~wTrimmedForRun(w) && isfinite(wLastProgT(w)) && wLastProgT(w) >= 0.5 && ...
                                isfield(a, 'pid') && isfinite(double(a.pid)) && double(a.pid) > 0
                            batch_sim.WorkerPool.trimPidWorkingSet(double(a.pid));
                            wTrimmedForRun(w) = true;
                        end

                        cpuIdleS = NaN;
                        if isfinite(wLastCpuActive(w))
                            cpuIdleS = max(0, nowUtc - wLastCpuActive(w));
                        end
                        hitRunCap = cfg.runTimeoutS > 0 && wallEl > cfg.runTimeoutS;
                        [hitStall, stallCap, stallKind] = batch_sim.WorkerPool.isStalled( ...
                            wLastProgT(w), nowUtc - wLastProgWall(w), cfg.stallTimeoutS, cpuIdleS);
                        if ~hitStall && strcmp(stallKind, 'extended') && (nowUtc - wStallExtLogWall(w)) >= 120
                            if isnan(wLastProgT(w))
                                monitor.log('[parallel] Worker W%d no progress.json yet (%.0fs), but process tree is CPU-active (%.1fs CPU); extending stall cap to %.0fs.', ...
                                    w, nowUtc - wLastProgWall(w), wCpuSinceProg(w), stallCap);
                            else
                                monitor.log('[parallel] Worker W%d no progress.json tick for %.0fs (t=%.2fs), but process tree is CPU-active (%.1fs CPU since last tick); extending stall cap to %.0fs.', ...
                                    w, nowUtc - wLastProgWall(w), wLastProgT(w), wCpuSinceProg(w), stallCap);
                            end
                            wStallExtLogWall(w) = nowUtc;
                        end
                        if (hitRunCap || hitStall) && ~doneSet(a.runIndex)
                            resFile = fullfile(queueDir, sprintf('result_%03d.mat', a.runIndex));
                            if isfile(resFile)
                                d = load(resFile);
                                doneSet(a.runIndex) = true;
                                records = batch_sim.Engine.recordAndPersist(records, a.runIndex, d.rec, cfg, monitor, true);
                                continue;
                            end
                            if hitStall
                                if strcmp(stallKind, 'hard_cap')
                                    if isnan(wLastProgT(w))
                                        msg = sprintf('Worker W%d produced no progress.json for >%.0fs (hard cap; CPU-active with %.1fs CPU).', w, stallCap, wCpuSinceProg(w));
                                    else
                                        msg = sprintf('Worker W%d livelocked at t=%.2fs for >%.0fs (hard cap; CPU-active with %.1fs CPU since last tick).', w, wLastProgT(w), stallCap, wCpuSinceProg(w));
                                    end
                                elseif strcmp(stallKind, 'cpu_idle')
                                    if isnan(wLastProgT(w))
                                        msg = sprintf('Worker W%d produced no progress.json for >%.0fs (CPU-idle for %.0fs).', w, stallCap, cpuIdleS);
                                    else
                                        msg = sprintf('Worker W%d stalled at t=%.2fs for >%.0fs (CPU-idle for %.0fs).', w, wLastProgT(w), stallCap, cpuIdleS);
                                    end
                                elseif isnan(wLastProgT(w))
                                    msg = sprintf('Worker W%d produced no progress.json for >%.0fs.', w, stallCap);
                                else
                                    msg = sprintf('Worker W%d stalled at t=%.2fs for >%.0fs.', w, wLastProgT(w), stallCap);
                                end
                            else
                                msg = sprintf('Worker W%d exceeded runTimeoutS (%.0fs).', w, cfg.runTimeoutS);
                            end
                            batch_sim.WorkerPool.kill(procs{w});
                            batch_sim.WorkerPool.clearWorkerSignals(queueDir, w);
                            batch_sim.WorkerPool.safeDelete(fullfile(a.runWorkDir, 'progress.json'));
                            wLastRunIdx(w) = 0;
                            [records, doneSet, procs, respawns, didSpawn] = batch_sim.WorkerPool.handleFailure( ...
                                w, a.runIndex, 'TIMEOUT', msg, wallEl, queueDir, cfg, records, ...
                                doneSet, procs, respawns, maxRespawns, compiledIdx, monitor);
                            if didSpawn
                                wIdleSince(w)       = nowUtc;
                                wHasBootstrapped(w) = false;
                                wLoaded(w)          = false;
                                wInitSince(w)       = NaN;
                                wLastProgT(w)       = NaN;
                                wTrimmedForRun(w)   = false;
                                wCpuSnap{w}         = [];
                                wCpuLastSample(w)   = NaN;
                                wLastCpuActive(w)   = NaN;
                                wCpuSinceProg(w)    = 0;
                                wStallExtLogWall(w) = -inf;
                            else
                                wActive(w) = false;
                                wAlive(w)  = false;
                            end
                        end
                    elseif isfile(activeFile)
                        a = [];
                        try
                            a = jsondecode(fileread(activeFile));
                        catch
                        end
                        batch_sim.WorkerPool.clearWorkerSignals(queueDir, w);
                        wLastRunIdx(w) = 0;
                        if isstruct(a) && isfield(a, 'runIndex')
                            if isfield(a, 'runWorkDir')
                                batch_sim.WorkerPool.safeDelete(fullfile(a.runWorkDir, 'progress.json'));
                            end
                            if ~doneSet(a.runIndex)
                                resFile = fullfile(queueDir, sprintf('result_%03d.mat', a.runIndex));
                                if isfile(resFile)
                                    d = load(resFile);
                                    doneSet(a.runIndex) = true;
                                    records = batch_sim.Engine.recordAndPersist(records, a.runIndex, d.rec, cfg, monitor, true);
                                else
                                    msg = sprintf('Worker W%d terminated unexpectedly.', w);
                                    [records, doneSet, procs, respawns, didSpawn] = batch_sim.WorkerPool.handleFailure( ...
                                        w, a.runIndex, 'ERROR', msg, NaN, queueDir, cfg, records, ...
                                        doneSet, procs, respawns, maxRespawns, compiledIdx, monitor);
                                    anyAlive = anyAlive || didSpawn;
                                    if didSpawn
                                        wIdleSince(w)       = nowUtc;
                                        wHasBootstrapped(w) = false;
                                        wLoaded(w)          = false;
                                        wInitSince(w)       = NaN;
                                        wLastProgT(w)       = NaN;
                                        wTrimmedForRun(w)   = false;
                                        wCpuSnap{w}         = [];
                                        wCpuLastSample(w)   = NaN;
                                        wLastCpuActive(w)   = NaN;
                                        wCpuSinceProg(w)    = 0;
                                        wStallExtLogWall(w) = -inf;
                                        wAlive(w)           = true;
                                    else
                                        wActive(w) = false;
                                        wAlive(w)  = false;
                                    end
                                end
                            end
                        end
                    elseif wActive(w)
                        batch_sim.WorkerPool.clearWorkerSignals(queueDir, w);
                        [procs, respawns, didSpawn] = batch_sim.WorkerPool.maybeRespawn( ...
                            w, 'early exit', queueDir, cfg, doneSet, procs, respawns, maxRespawns, compiledIdx, monitor);
                        if didSpawn
                            anyAlive            = true;
                            wAlive(w)           = true;
                            wIdleSince(w)       = nowUtc;
                            wHasBootstrapped(w) = false;
                            wLoaded(w)          = false;
                            wInitSince(w)       = NaN;
                            wLastProgT(w)       = NaN;
                            wTrimmedForRun(w)   = false;
                            wCpuSnap{w}         = [];
                            wCpuLastSample(w)   = NaN;
                            wLastCpuActive(w)   = NaN;
                            wCpuSinceProg(w)    = 0;
                            wStallExtLogWall(w) = -inf;
                        else
                            wActive(w) = false;
                            wAlive(w)  = false;
                        end
                    end
                end

                % 3. Incrementally spawn next worker once serialized sm_car load & init-stagger gate allow
                nextW = find(~wSpawned, 1);
                if ~isempty(nextW)
                    hasUnclaimed = batch_sim.WorkerPool.hasUnclaimedRuns(queueDir, compiledIdx, doneSet);
                    stopReq      = batch_sim.Monitor.hasStopNow(cfg.outputDir, false) || ...
                                   batch_sim.Monitor.hasStopLap(cfg.outputDir, false);
                    initElapsed  = nowUtc - wInitSince;
                    if batch_sim.WorkerPool.canSpawnNextWorker( ...
                            wSpawned, wAlive, wLoaded, wLastProgT, initElapsed, hasUnclaimed, stopReq, stagger)
                        batch_sim.WorkerPool.clearWorkerSignals(queueDir, nextW);
                        monitor.log('[parallel] Spawning worker W%d/%d...', nextW, nWorkers);
                        procs{nextW}            = batch_sim.WorkerPool.spawn(queueDir, nextW);
                        wSpawned(nextW)         = true;
                        wAlive(nextW)           = true;
                        wActive(nextW)          = true;
                        wIdleSince(nextW)       = nowUtc;
                        wHasBootstrapped(nextW) = false;
                        wLoaded(nextW)          = false;
                        wInitSince(nextW)       = NaN;
                        wLastProgT(nextW)       = NaN;
                        wTrimmedForRun(nextW)   = false;
                        wCpuSnap{nextW}         = [];
                        wCpuLastSample(nextW)   = NaN;
                        wLastCpuActive(nextW)   = NaN;
                        wCpuSinceProg(nextW)    = 0;
                        wStallExtLogWall(nextW) = -inf;
                        anyAlive                = true;
                    end
                end

                if all(doneSet(compiledIdx)) || ~anyAlive
                    break;
                end
                pause(0.5);
            end

            % Allow workers a brief moment to finish haltIfHeadless and release log handles
            for wWait = 1:30
                if ~any(cellfun(@(p) batch_sim.WorkerPool.isAlive(p), procs)), break; end
                pause(0.1);
            end

            % Mark any remaining unstarted runs
            stopNow = batch_sim.Monitor.hasStopNow(cfg.outputDir, false);
            stopLap = batch_sim.Monitor.hasStopLap(cfg.outputDir, false);
            for k = 1:numel(compiledIdx)
                idx = compiledIdx(k);
                if doneSet(idx), continue; end
                resFile = fullfile(queueDir, sprintf('result_%03d.mat', idx));
                if isfile(resFile)
                    d = load(resFile);
                    records(idx) = batch_sim.Engine.finalizeRecord(d.rec, cfg.runs(idx), monitor);
                elseif stopNow || stopLap
                    reason = 'stop_lap';
                    if stopNow, reason = 'stop_now'; end
                    records(idx).status = 'STOPPED';
                    records(idx).metrics.stopReason = reason;
                else
                    rec = batch_sim.Engine.newRecord(cfg.runs(idx), 'ERROR', ...
                        'Worker pool exited before completing run.', batch_sim.WorkerPool.collectLogs(queueDir, nWorkers));
                    records(idx) = batch_sim.Engine.finalizeRecord(rec, cfg.runs(idx), monitor);
                end
            end
            monitor.updateManifest(records);
            monitor.updateMetrics(records, cfg.runs);
            clear cKill cCleanQ;
        end

        function workerMain(queueDir, workerId)
            %WORKERMAIN Entry point for headless multi-process worker instances.
            exitCode = 0;
            try
                qData       = load(fullfile(queueDir, 'batch_jobs.mat'));
                cfg         = qData.cfg;
                compiledIdx = qData.compiledIdx;
                targetDirs  = qData.targetDirs;

                batch_sim.WorkerPool.bootstrapWorker(qData, queueDir, workerId);

                activeFile = fullfile(queueDir, sprintf('active_W%d.json', workerId));
                cClean     = onCleanup(@() batch_sim.WorkerPool.safeDelete(activeFile));
                selfPid    = double(matlabProcessID);

                for k = 1:numel(compiledIdx)
                    if batch_sim.Monitor.hasStopNow(cfg.outputDir, false) || ...
                            batch_sim.Monitor.hasStopLap(cfg.outputDir, false)
                        break;
                    end
                    idx = compiledIdx(k);
                    if ~batch_sim.WorkerPool.atomicClaim(fullfile(queueDir, sprintf('claim_%03d', idx)))
                        continue;
                    end

                    runSpec    = cfg.runs(idx);
                    targetDir  = targetDirs{idx};
                    runWorkDir = batch_sim.WorkerPool.prepareRunWorkDir(fullfile(cfg.outputDir, sprintf('.run_%03d', idx)));
                    startedUtc = posixtime(datetime('now', 'TimeZone', 'UTC'));
                    initStopT  = NaN;
                    if ~isempty(runSpec.stopTime) && isfinite(runSpec.stopTime)
                        initStopT = double(runSpec.stopTime);
                    end
                    batch_sim.WorkerPool.writeJson(activeFile, struct( ...
                        'workerId', workerId, 'pid', selfPid, 'runIndex', idx, ...
                        'runWorkDir', runWorkDir, 'stopTime', initStopT, ...
                        'startedAt', startedUtc));

                    tMeta = load(fullfile(targetDir, 'target_meta.mat'));
                    stopT = batch_sim.Engine.resolveStopTime(runSpec, tMeta.nativeStopTime);
                    batch_sim.WorkerPool.writeJson(activeFile, struct( ...
                        'workerId', workerId, 'pid', selfPid, 'runIndex', idx, ...
                        'runWorkDir', runWorkDir, 'stopTime', stopT, ...
                        'startedAt', startedUtc));

                    rec = batch_sim.Engine.executeCompiledRun(runSpec, targetDir, tMeta, cfg, runWorkDir);
                    batch_sim.WorkerPool.saveResultAtomic(queueDir, idx, rec);
                    batch_sim.WorkerPool.safeRmdir(runWorkDir);
                    batch_sim.WorkerPool.releaseMemory();
                    batch_sim.WorkerPool.safeDelete(activeFile);
                end
                clear cClean;
            catch ME
                fprintf(2, '[Worker %d FATAL] %s\n', workerId, getReport(ME, 'extended', 'hyperlinks', 'off'));
                exitCode = 1;
            end
            batch_sim.WorkerPool.haltIfHeadless(exitCode);
        end

        function tf = isTopLevelHeadless()
            %ISTOPLEVELHEADLESS True only when invoked directly from top-level matlab -batch.
            tf = batchStartupOptionUsed && numel(dbstack) <= 2;
        end

        function haltIfHeadless(exitCode)
            %HALTIFHEADLESS Terminate headless -batch MATLAB cleanly (avoids R2026b shutdown hang).
            if nargin < 1, exitCode = 0; end
            if ~batchStartupOptionUsed, return; end
            try
                if usejava('jvm')
                    java.lang.System.out.flush();
                    java.lang.System.err.flush();
                end
            catch
            end
            try pause(0.05); catch, end

            if ispc
                try
                    if NET.isNETSupported
                        ab = System.Reflection.Emit.AssemblyBuilder.DefineDynamicAssembly( ...
                            System.Reflection.AssemblyName('BatchSimExit'), ...
                            System.Reflection.Emit.AssemblyBuilderAccess.Run);
                        mb = ab.DefineDynamicModule('M');
                        tb = mb.DefineType('K32', bitor( ...
                            System.Reflection.TypeAttributes.Public, ...
                            System.Reflection.TypeAttributes.Abstract));
                        pTypes = NET.createArray('System.Type', 2);
                        pTypes(1) = System.Type.GetType('System.IntPtr');
                        pTypes(2) = System.Type.GetType('System.UInt32');
                        tb.DefinePInvokeMethod('TerminateProcess', 'kernel32.dll', ...
                            bitor(System.Reflection.MethodAttributes.Public, System.Reflection.MethodAttributes.Static), ...
                            System.Reflection.CallingConventions.Standard, ...
                            System.Type.GetType('System.Boolean'), pTypes, ...
                            System.Runtime.InteropServices.CallingConvention.Winapi, ...
                            System.Runtime.InteropServices.CharSet.Auto);
                        mi = tb.CreateType().GetMethod('TerminateProcess');
                        args = NET.createArray('System.Object', 2);
                        args(1) = System.IntPtr(-1);
                        args(2) = uint32(max(0, round(double(exitCode))));
                        mi.Invoke([], args);
                    end
                catch
                end
            end
            try
                if usejava('jvm')
                    java.lang.Runtime.getRuntime().halt(int32(exitCode));
                end
            catch
            end
        end

        function writeJson(p, s)
            tmp = [p '.tmp'];
            fid = fopen(tmp, 'w');
            if fid ~= -1
                c = onCleanup(@() fclose(fid));
                fprintf(fid, '%s\n', jsonencode(s));
                clear c;
                movefile(tmp, p, 'f');
            end
        end

        function [stalled, capS, kind] = isStalled(lastProgT, elapsedSinceProgS, stallTimeoutS, cpuIdleS)
            %ISSTALLED Differentiate CPU-active stiff integration from true 0%-CPU deadlocks.
            %   Without cpuIdleS (or when NaN), enforces the classic soft cap:
            %     - stepping (t > 1e-4): stallTimeoutS
            %     - init/startup (NaN or t <= 1e-4): max(stallTimeoutS * 2, 600)
            %   With finite cpuIdleS (wall seconds since worker+child tree was last CPU-active):
            %     - <= softCapS: not stalled ('ok')
            %     - > softCapS and cpuIdleS > min(softCapS, 120): deadlocked ('cpu_idle')
            %     - > softCapS and CPU-active, <= hardCapS: extended ('extended', not stalled)
            %       where hardCapS = 3*softCapS (stepping) or 2*softCapS (init)
            %     - > hardCapS: livelocked ('hard_cap')
            baseS = double(stallTimeoutS);
            if ~isfinite(baseS) || baseS <= 0
                stalled = false;
                capS    = 0;
                kind    = 'ok';
                return;
            end

            isInit = isnan(lastProgT) || lastProgT <= 1e-4;
            if isInit
                softCapS = max(baseS * 2, 600);
                hardCapS = softCapS * 2;
            else
                softCapS = baseS;
                hardCapS = softCapS * 3;
            end

            elS = double(elapsedSinceProgS);
            if ~isfinite(elS) || elS <= softCapS
                stalled = false;
                capS    = softCapS;
                kind    = 'ok';
                return;
            end

            if nargin < 4 || isempty(cpuIdleS) || ~isfinite(cpuIdleS)
                stalled = true;
                capS    = softCapS;
                kind    = 'stall';
                return;
            end

            idleGraceS = min(softCapS, 120);
            if elS > hardCapS
                stalled = true;
                capS    = hardCapS;
                kind    = 'hard_cap';
            elseif double(cpuIdleS) > idleGraceS
                stalled = true;
                capS    = softCapS;
                kind    = 'cpu_idle';
            else
                stalled = false;
                capS    = hardCapS;
                kind    = 'extended';
            end
        end

        function snap = sampleProcessTreeCpu(seedPids)
            %SAMPLEPROCESSTREECPU Sample cumulative kernel+user CPU seconds for seedPids and all descendants.
            snap = struct('ok', false, 'pids', zeros(1, 0), 'cpuS', zeros(1, 0), 'totalCpuS', 0);
            if nargin < 1 || isempty(seedPids), return; end
            roots = unique(round(double(seedPids(:))'));
            roots = roots(isfinite(roots) & roots > 0);
            if isempty(roots), return; end

            if ispc && NET.isNETSupported
                snap = batch_sim.WorkerPool.sampleProcessTreeCpuWin(roots);
            elseif isunix
                snap = batch_sim.WorkerPool.sampleProcessTreeCpuUnix(roots);
            end
        end

        function [deltaCpuS, isActive] = processTreeCpuDelta(prevSnap, curSnap, dtWallS)
            %PROCESSTREECPUDELTA Compute positive per-PID CPU delta across a worker process tree.
            %   New child PIDs (e.g., newly spawned matlab_sim_host) contribute their full CPU time;
            %   exited children never cause negative jumps that mask active sibling/parent work.
            if nargin < 3 || isempty(dtWallS) || ~isfinite(dtWallS), dtWallS = 10.0; end
            if ~isstruct(curSnap) || ~isfield(curSnap, 'ok') || ~curSnap.ok || isempty(curSnap.pids)
                deltaCpuS = NaN;
                isActive  = false;
                return;
            end
            if ~isstruct(prevSnap) || ~isfield(prevSnap, 'ok') || ~prevSnap.ok || isempty(prevSnap.pids)
                deltaCpuS = 0;
                isActive  = false;
                return;
            end

            deltaCpuS = 0;
            prevPids  = double(prevSnap.pids(:)');
            prevCpu   = double(prevSnap.cpuS(:)');
            curPids   = double(curSnap.pids(:)');
            curCpu    = double(curSnap.cpuS(:)');
            for i = 1:numel(curPids)
                c = curCpu(i);
                if ~isfinite(c) || c < 0, continue; end
                j = find(prevPids == curPids(i), 1);
                if ~isempty(j) && isfinite(prevCpu(j))
                    deltaCpuS = deltaCpuS + max(0, c - prevCpu(j));
                else
                    deltaCpuS = deltaCpuS + c;
                end
            end

            dt = max(1.0, double(dtWallS));
            minActiveCpuS = max(0.15, 0.02 * dt);
            isActive = isfinite(deltaCpuS) && (deltaCpuS >= minActiveCpuS);
        end

        function [hung, capS, kind] = isBootstrapOrIdleHung(hasBootstrapped, idleElapsedS, stallTimeoutS, runTimeoutS)
            %ISBOOTSTRAPORIDLEHUNG True when a worker without active_W*.json exceeded bootstrap or post-job idle grace.
            if nargin < 4, runTimeoutS = 0; end
            bootCap = 0;
            if double(stallTimeoutS) > 0, bootCap = max(double(stallTimeoutS) * 2, 600); end
            if double(runTimeoutS) > 0
                if bootCap > 0, bootCap = min(bootCap, double(runTimeoutS)); else, bootCap = double(runTimeoutS); end
            end
            if ~logical(hasBootstrapped)
                kind = 'bootstrap';
                capS = bootCap;
            else
                kind = 'idle';
                if bootCap > 0
                    capS = min(bootCap, 120);
                else
                    capS = 0;
                end
            end
            hung = (capS > 0) && (double(idleElapsedS) > capS);
        end

        function policy = computeStaggerPolicy(cfg, nWorkers, compiledIdx, ramGB)
            %COMPUTESTAGGERPOLICY Determine serialized load and adaptive t=0 init stagger policy.
            %   Always serializes sm_car loading + explicit memory release. For long runs,
            %   high worker counts (N >= 6), or full-output sweeps, caps concurrent t < 0.5 s
            %   initializations to avoid RAM spikes, OpenCRG init thrashing, and .mat storms.
            if nargin < 4 || isempty(ramGB) || ~isfinite(ramGB)
                ramGB = batch_sim.WorkerPool.detectSystemRamGB();
            end
            nW = max(1, double(nWorkers));

            isShortBatch = true;
            for k = 1:numel(compiledIdx)
                r  = cfg.runs(compiledIdx(k));
                st = r.stopTime;
                isCrg = startsWith(lower(batch_sim.Engine.canonicalizeManeuver(r.maneuver)), 'crg ');
                if isempty(st) || ~isfinite(st)
                    isShortBatch = false;
                    break;
                end
                shortCap = 12.0;
                if isCrg, shortCap = 5.0; end
                if double(st) > shortCap
                    isShortBatch = false;
                    break;
                end
            end

            ramTight = isfinite(ramGB) && (ramGB / nW) < 6.5;
            if isShortBatch && nW < 6
                maxInit = nW;
            elseif nW >= 6 || ramTight
                maxInit = 1;
            else
                maxInit = min(2, nW);
            end

            initCap = 600;
            if isfield(cfg, 'stallTimeoutS') && isfinite(cfg.stallTimeoutS) && cfg.stallTimeoutS > 0
                initCap = max(double(cfg.stallTimeoutS) * 2, 600);
            end
            policy = struct( ...
                'serializeLoad',     true, ...
                'maxConcurrentInit', maxInit, ...
                'isShortBatch',      isShortBatch, ...
                'initWaitCapS',      initCap);
        end

        function ok = canSpawnNextWorker(wSpawned, wAlive, wLoaded, wLastProgT, initElapsedS, hasUnclaimed, stopReq, policy)
            %CANSPAWNNEXTWORKER Gate incremental worker spawning on serialized sm_car load & init stagger.
            if stopReq || ~hasUnclaimed
                ok = false;
                return;
            end
            liveMask = logical(wSpawned) & logical(wAlive);
            if policy.serializeLoad && any(liveMask & ~logical(wLoaded))
                ok = false;
                return;
            end
            inInitMask = liveMask & logical(wLoaded) & ...
                (isnan(wLastProgT) | (wLastProgT < 0.5)) & ...
                (isnan(initElapsedS) | (initElapsedS <= policy.initWaitCapS));
            ok = sum(inInitMask) < policy.maxConcurrentInit;
        end

        function info = releaseMemory()
            %RELEASEMEMORY Explicitly release unused committed heap buffers and trim working set.
            %   On Windows: flushes Intel TBB allocator buffers (tbbmalloc), trims CRT heap
            %   (_heapmin), compacts/decommits all Win32 process heaps (HeapCompact), and
            %   empties unused resident pages (K32EmptyWorkingSet / SetProcessWorkingSetSize).
            info = struct('tbbCleaned', false, 'heapMinOk', false, ...
                'heapsCompacted', 0, 'wsTrimmed', false);
            if usejava('jvm')
                try java.lang.System.gc(); catch, end
            end
            if ~ispc || ~NET.isNETSupported
                return;
            end
            try
                nt     = batch_sim.WorkerPool.nativeMemType();
                emptyA = NET.createArray('System.Object', 0);

                % 1. Flush Intel TBB scalable allocator buffers (committed free lists -> OS)
                try
                    aTbb = NET.createArray('System.Object', 2);
                    aTbb(1) = int32(0); % TBBMALLOC_CLEAN_ALL_BUFFERS
                    aTbb(2) = System.IntPtr.Zero;
                    rc0 = double(nt.GetMethod('scalable_allocation_command').Invoke([], aTbb));
                    aTbb(1) = int32(1); % TBBMALLOC_CLEAN_THREAD_BUFFERS
                    rc1 = double(nt.GetMethod('scalable_allocation_command').Invoke([], aTbb));
                    info.tbbCleaned = (rc0 == 0) || (rc1 == 0);
                catch
                end

                % 2. Return unused UCRT C-runtime heap blocks to OS
                try
                    rcHm = double(nt.GetMethod('_heapmin').Invoke([], emptyA));
                    info.heapMinOk = (rcHm == 0);
                catch
                end

                % 3. Compact & decommit free pages across all Win32 process heaps
                try
                    maxH = uint32(256);
                    ptrSz = int32(System.IntPtr.Size);
                    buf  = System.Runtime.InteropServices.Marshal.AllocHGlobal(int32(256) * ptrSz);
                    cBuf = onCleanup(@() System.Runtime.InteropServices.Marshal.FreeHGlobal(buf));
                    aGph = NET.createArray('System.Object', 2);
                    aGph(1) = maxH;
                    aGph(2) = buf;
                    nHeaps = double(nt.GetMethod('GetProcessHeaps').Invoke([], aGph));
                    nCmp   = 0;
                    mCmp   = nt.GetMethod('HeapCompact');
                    for i = 0:(min(nHeaps, 256) - 1)
                        hHeap = System.Runtime.InteropServices.Marshal.ReadIntPtr(buf, int32(i) * ptrSz);
                        aHc   = NET.createArray('System.Object', 2);
                        aHc(1) = hHeap;
                        aHc(2) = uint32(0);
                        try
                            if double(mCmp.Invoke([], aHc)) > 0
                                nCmp = nCmp + 1;
                            end
                        catch
                        end
                    end
                    clear cBuf;
                    info.heapsCompacted = nCmp;
                catch
                end

                % 4. Trim resident physical working set of current process
                try
                    hSelf = nt.GetMethod('GetCurrentProcess').Invoke([], emptyA);
                    aEws  = NET.createArray('System.Object', 1);
                    aEws(1) = hSelf;
                    rcWs  = double(nt.GetMethod('K32EmptyWorkingSet').Invoke([], aEws));
                    if rcWs == 0
                        aSws = NET.createArray('System.Object', 3);
                        aSws(1) = hSelf;
                        aSws(2) = int64(-1);
                        aSws(3) = int64(-1);
                        rcWs = double(nt.GetMethod('SetProcessWorkingSetSize').Invoke([], aSws));
                    end
                    info.wsTrimmed = (rcWs ~= 0);
                catch
                end
            catch
            end
        end

        function ok = trimPidWorkingSet(pid)
            %TRIMPIDWORKINGSET Trim resident working set of another local MATLAB worker PID.
            ok = false;
            if ~ispc || ~NET.isNETSupported || ~isfinite(pid) || pid <= 0
                return;
            end
            try
                nt = batch_sim.WorkerPool.nativeMemType();
                % PROCESS_SET_QUOTA (0x0100) | PROCESS_QUERY_INFORMATION (0x0400) = 0x0500
                aOp = NET.createArray('System.Object', 3);
                aOp(1) = uint32(1280);
                aOp(2) = int32(0);
                aOp(3) = uint32(round(double(pid)));
                hProc = nt.GetMethod('OpenProcess').Invoke([], aOp);
                if hProc == System.IntPtr.Zero
                    return;
                end
                cClose = onCleanup(@() batch_sim.WorkerPool.closeWinHandle(nt, hProc));
                aEws = NET.createArray('System.Object', 1);
                aEws(1) = hProc;
                rc = double(nt.GetMethod('K32EmptyWorkingSet').Invoke([], aEws));
                if rc == 0
                    aSws = NET.createArray('System.Object', 3);
                    aSws(1) = hProc;
                    aSws(2) = int64(-1);
                    aSws(3) = int64(-1);
                    rc = double(nt.GetMethod('SetProcessWorkingSetSize').Invoke([], aSws));
                end
                ok = (rc ~= 0);
                clear cClose;
            catch
            end
        end

        function ordered = orderByLpt(cfg, compiledIdx)
            %ORDERBYLPT Sort compiled run indices by descending stopTime (LPT) to avoid tail stragglers.
            if numel(compiledIdx) <= 1
                ordered = compiledIdx;
                return;
            end
            est = zeros(size(compiledIdx));
            for k = 1:numel(compiledIdx)
                st = cfg.runs(compiledIdx(k)).stopTime;
                if ~isempty(st) && isfinite(st)
                    est(k) = double(st);
                else
                    est(k) = 1e6; % Unknown/native stopTime scheduled early
                end
            end
            [~, perm] = sort(est, 'descend');
            ordered = compiledIdx(perm);
        end

        function runWorkDir = prepareRunWorkDir(runWorkDir)
            %PREPARERUNWORKDIR Ensure run working dir exists and has no stale progress.json.
            if ~isfolder(runWorkDir), mkdir(runWorkDir); end
            batch_sim.WorkerPool.safeDelete(fullfile(runWorkDir, 'progress.json'));
        end

        function wv = captureWorkerWorkspace()
            %CAPTUREWORKERWORKSPACE Snapshot lightweight base vars needed by Rapid workers.
            wv = struct();
            for vn = {'Vehicle', 'Control', 'Visual', 'Init', 'Maneuver', 'Driver'}
                if evalin('base', sprintf('exist(''%s'', ''var'')', vn{1}))
                    wv.(vn{1}) = evalin('base', vn{1});
                end
            end
        end

        function rel = captureProjectRelPaths()
            %CAPTUREPROJECTRELPATHS Capture MATLAB path entries under projectRoot as relative paths.
            rootDir = batch_sim.Config.projectRoot();
            pParts  = strsplit(path, pathsep);
            prefix  = [rootDir filesep];
            rel     = {};
            for i = 1:numel(pParts)
                p = pParts{i};
                if strcmpi(p, rootDir)
                    rel{end+1} = '.'; %#ok<AGROW>
                elseif startsWith(p, prefix, 'IgnoreCase', ispc)
                    rel{end+1} = strrep(p((numel(prefix) + 1):end), '\', '/'); %#ok<AGROW>
                end
            end
            rel = unique(rel, 'stable');
        end

        function absPaths = resolveProjectPaths(relPaths)
            %RESOLVEPROJECTPATHS Expand relative project paths against current projectRoot.
            rootDir  = batch_sim.Config.projectRoot();
            absPaths = {};
            for i = 1:numel(relPaths)
                r = strtrim(char(string(relPaths{i})));
                if isempty(r), continue; end
                if strcmp(r, '.')
                    cand = rootDir;
                else
                    cand = fullfile(rootDir, strrep(r, '/', filesep));
                end
                if isfolder(cand)
                    absPaths{end+1} = cand; %#ok<AGROW>
                end
            end
        end

        function ok = atomicClaim(claimDir)
            %ATOMICCLAIM Exclusively claim a queue slot (kernel-atomic on Windows -nojvm and JVM).
            if ispc && NET.isNETSupported
                ok = batch_sim.WorkerPool.tryCreateLockFile([claimDir '.lock'], '1');
                if ok && ~isfolder(claimDir)
                    try mkdir(claimDir); catch, end
                end
            elseif usejava('jvm')
                ok = logical(java.io.File(claimDir).mkdir());
            else
                [st, ~, msgId] = mkdir(claimDir);
                ok = (st == 1) && isempty(msgId);
            end
        end

        function safeDelete(p)
            if isfile(p), try delete(p); catch, end; end
        end

        function safeRmdir(d)
            if isfolder(d), try rmdir(d, 's'); catch, end; end
        end
    end

    methods (Static, Access = private)
        function [records, doneSet, procs, respawns, didSpawn] = handleFailure( ...
                w, idx, status, msg, wallEl, queueDir, cfg, records, doneSet, procs, ...
                respawns, maxRespawns, compiledIdx, monitor)
            wLog = fullfile(queueDir, sprintf('worker_%d.log', w));
            logTxt = '';
            if isfile(wLog), logTxt = fileread(wLog); end

            rec = batch_sim.Engine.newRecord(cfg.runs(idx), status, msg, sprintf('%s\n\n%s', msg, logTxt));
            rec.wallTimeS = wallEl;
            if strcmp(status, 'TIMEOUT'), rec.metrics.stopReason = 'timeout'; end
            doneSet(idx) = true;
            records = batch_sim.Engine.recordAndPersist(records, idx, rec, cfg, monitor, true);

            [procs, respawns, didSpawn] = batch_sim.WorkerPool.maybeRespawn( ...
                w, lower(status), queueDir, cfg, doneSet, procs, respawns, maxRespawns, compiledIdx, monitor);
        end

        function [procs, respawns, didSpawn] = maybeRespawn( ...
                w, reason, queueDir, cfg, doneSet, procs, respawns, maxRespawns, compiledIdx, monitor)
            didSpawn = false;
            hasUnclaimed = batch_sim.WorkerPool.hasUnclaimedRuns(queueDir, compiledIdx, doneSet);
            stopReq = batch_sim.Monitor.hasStopNow(cfg.outputDir, false) || ...
                      batch_sim.Monitor.hasStopLap(cfg.outputDir, false);
            if cfg.continueOnError && respawns < maxRespawns && ~stopReq && hasUnclaimed
                respawns = respawns + 1;
                monitor.log('[parallel] Respawning worker W%d after %s (attempt %d)...', w, reason, respawns);
                batch_sim.WorkerPool.clearWorkerSignals(queueDir, w);
                procs{w} = batch_sim.WorkerPool.spawn(queueDir, w);
                didSpawn = true;
            end
        end

        function tf = hasUnclaimedRuns(queueDir, compiledIdx, doneSet)
            tf = any(arrayfun(@(i) ~doneSet(i) && ...
                ~isfolder(fullfile(queueDir, sprintf('claim_%03d', i))) && ...
                ~isfile(fullfile(queueDir, sprintf('claim_%03d.lock', i))), compiledIdx));
        end

        function clearWorkerSignals(queueDir, workerId)
            batch_sim.WorkerPool.safeDelete(fullfile(queueDir, sprintf('active_W%d.json', workerId)));
            batch_sim.WorkerPool.safeDelete(fullfile(queueDir, sprintf('loaded_W%d.flag', workerId)));
        end

        function writeLoadedFlag(queueDir, workerId)
            flagPath = fullfile(queueDir, sprintf('loaded_W%d.flag', workerId));
            tmpPath  = [flagPath '.tmp'];
            fid = fopen(tmpPath, 'w');
            if fid ~= -1
                cF = onCleanup(@() fclose(fid));
                fprintf(fid, '%d\n', double(matlabProcessID));
                clear cF;
                movefile(tmpPath, flagPath, 'f');
            end
        end

        function ramGB = detectSystemRamGB()
            ramGB = NaN;
            try
                ramBytes = NaN;
                if ispc
                    [~, sys] = memory;
                    ramBytes = double(sys.PhysicalMemory.Total);
                elseif usejava('jvm')
                    osBean = java.lang.management.ManagementFactory.getOperatingSystemMXBean();
                    ramBytes = double(osBean.getTotalPhysicalMemorySize());
                elseif isunix
                    if isfile('/proc/meminfo')
                        txt = fileread('/proc/meminfo');
                        tok = regexp(txt, 'MemTotal:\s*(\d+)\s*kB', 'tokens', 'once');
                        if ~isempty(tok), ramBytes = str2double(tok{1}) * 1024; end
                    elseif ismac
                        [st, out] = system('sysctl -n hw.memsize');
                        if st == 0, ramBytes = str2double(strtrim(out)); end
                    end
                end
                if isfinite(ramBytes) && ramBytes > 0
                    ramGB = ramBytes / (1024^3);
                end
            catch
            end
        end

        function nt = nativeMemType()
            persistent cachedType
            if ~isempty(cachedType)
                nt = cachedType;
                return;
            end
            ab = System.Reflection.Emit.AssemblyBuilder.DefineDynamicAssembly( ...
                System.Reflection.AssemblyName('BatchSimNativeMem'), ...
                System.Reflection.Emit.AssemblyBuilderAccess.Run);
            mb = ab.DefineDynamicModule('M');
            tb = mb.DefineType('NativeMem', bitor( ...
                System.Reflection.TypeAttributes.Public, ...
                System.Reflection.TypeAttributes.Abstract));
            ps   = bitor(System.Reflection.MethodAttributes.Public, System.Reflection.MethodAttributes.Static);
            sc   = System.Reflection.CallingConventions.Standard;
            wa   = System.Runtime.InteropServices.CallingConvention.Winapi;
            cd   = System.Runtime.InteropServices.CallingConvention.Cdecl;
            cs   = System.Runtime.InteropServices.CharSet.Auto;
            psig = System.Reflection.MethodImplAttributes.PreserveSig;

            tP   = System.Type.GetType('System.IntPtr');
            tI32 = System.Type.GetType('System.Int32');
            tU32 = System.Type.GetType('System.UInt32');
            tU64 = System.Type.GetType('System.UInt64');
            tI64 = System.Type.GetType('System.Int64');
            p0   = NET.createArray('System.Type', 0);

            m1 = tb.DefinePInvokeMethod('GetCurrentProcess', 'kernel32.dll', ps, sc, tP, p0, wa, cs);
            m1.SetImplementationFlags(psig);

            pG = NET.createArray('System.Type', 2); pG(1) = tU32; pG(2) = tP;
            m2 = tb.DefinePInvokeMethod('GetProcessHeaps', 'kernel32.dll', ps, sc, tU32, pG, wa, cs);
            m2.SetImplementationFlags(psig);

            pH = NET.createArray('System.Type', 2); pH(1) = tP; pH(2) = tU32;
            m3 = tb.DefinePInvokeMethod('HeapCompact', 'kernel32.dll', ps, sc, tU64, pH, wa, cs);
            m3.SetImplementationFlags(psig);

            pE = NET.createArray('System.Type', 1); pE(1) = tP;
            m4 = tb.DefinePInvokeMethod('K32EmptyWorkingSet', 'kernel32.dll', ps, sc, tI32, pE, wa, cs);
            m4.SetImplementationFlags(psig);

            pS = NET.createArray('System.Type', 3); pS(1) = tP; pS(2) = tI64; pS(3) = tI64;
            m5 = tb.DefinePInvokeMethod('SetProcessWorkingSetSize', 'kernel32.dll', ps, sc, tI32, pS, wa, cs);
            m5.SetImplementationFlags(psig);

            pO = NET.createArray('System.Type', 3); pO(1) = tU32; pO(2) = tI32; pO(3) = tU32;
            m6 = tb.DefinePInvokeMethod('OpenProcess', 'kernel32.dll', ps, sc, tP, pO, wa, cs);
            m6.SetImplementationFlags(psig);

            pC = NET.createArray('System.Type', 1); pC(1) = tP;
            m7 = tb.DefinePInvokeMethod('CloseHandle', 'kernel32.dll', ps, sc, tI32, pC, wa, cs);
            m7.SetImplementationFlags(psig);

            pT = NET.createArray('System.Type', 2); pT(1) = tI32; pT(2) = tP;
            m8 = tb.DefinePInvokeMethod('scalable_allocation_command', 'tbbmalloc.dll', ps, sc, tI32, pT, cd, cs);
            m8.SetImplementationFlags(psig);

            m9 = tb.DefinePInvokeMethod('_heapmin', 'ucrtbase.dll', ps, sc, tI32, p0, cd, cs);
            m9.SetImplementationFlags(psig);

            pSn = NET.createArray('System.Type', 2); pSn(1) = tU32; pSn(2) = tU32;
            m10 = tb.DefinePInvokeMethod('CreateToolhelp32Snapshot', 'kernel32.dll', ps, sc, tP, pSn, wa, cs);
            m10.SetImplementationFlags(psig);

            pPe = NET.createArray('System.Type', 2); pPe(1) = tP; pPe(2) = tP;
            m11 = tb.DefinePInvokeMethod('Process32FirstW', 'kernel32.dll', ps, sc, tI32, pPe, wa, cs);
            m11.SetImplementationFlags(psig);

            m12 = tb.DefinePInvokeMethod('Process32NextW', 'kernel32.dll', ps, sc, tI32, pPe, wa, cs);
            m12.SetImplementationFlags(psig);

            pGt = NET.createArray('System.Type', 5);
            for kGt = 1:5, pGt(kGt) = tP; end
            m13 = tb.DefinePInvokeMethod('GetProcessTimes', 'kernel32.dll', ps, sc, tI32, pGt, wa, cs);
            m13.SetImplementationFlags(psig);

            cachedType = tb.CreateType();
            nt = cachedType;
        end

        function seedPids = workerSeedPids(proc, activeStruct)
            vals = nan(1, 2);
            if isstruct(activeStruct) && isfield(activeStruct, 'pid') && isfinite(double(activeStruct.pid)) && double(activeStruct.pid) > 0
                vals(1) = round(double(activeStruct.pid));
            end
            if isstruct(proc) && isfield(proc, 'pid') && isfinite(double(proc.pid)) && double(proc.pid) > 0
                vals(2) = round(double(proc.pid));
            end
            seedPids = unique(vals(isfinite(vals) & vals > 0), 'stable');
        end

        function snap = sampleProcessTreeCpuWin(roots)
            snap = struct('ok', false, 'pids', zeros(1, 0), 'cpuS', zeros(1, 0), 'totalCpuS', 0);
            try
                nt = batch_sim.WorkerPool.nativeMemType();
                aSnap = NET.createArray('System.Object', 2);
                aSnap(1) = uint32(2); % TH32CS_SNAPPROCESS
                aSnap(2) = uint32(0);
                hSnap = nt.GetMethod('CreateToolhelp32Snapshot').Invoke([], aSnap);
                if hSnap == System.IntPtr.Zero || hSnap == System.IntPtr(-1)
                    return;
                end
                cSnap = onCleanup(@() batch_sim.WorkerPool.closeWinHandle(nt, hSnap));

                if int32(System.IntPtr.Size) == 8
                    peSize  = int32(568);
                    ppidOff = int32(32);
                else
                    peSize  = int32(556);
                    ppidOff = int32(24);
                end
                peBuf = System.Runtime.InteropServices.Marshal.AllocHGlobal(peSize);
                cPe   = onCleanup(@() System.Runtime.InteropServices.Marshal.FreeHGlobal(peBuf));
                System.Runtime.InteropServices.Marshal.WriteInt32(peBuf, int32(0), peSize);

                aPe = NET.createArray('System.Object', 2);
                aPe(1) = hSnap;
                aPe(2) = peBuf;
                mFirst = nt.GetMethod('Process32FirstW');
                mNext  = nt.GetMethod('Process32NextW');

                cap      = 512;
                allPids  = zeros(1, cap);
                allPpids = zeros(1, cap);
                nProc    = 0;
                ok       = double(mFirst.Invoke([], aPe));
                while ok ~= 0 && nProc < 65536
                    nProc = nProc + 1;
                    if nProc > cap
                        cap = cap * 2;
                        allPids(cap)  = 0;
                        allPpids(cap) = 0;
                    end
                    rawPid  = int32(System.Runtime.InteropServices.Marshal.ReadInt32(peBuf, int32(8)));
                    rawPpid = int32(System.Runtime.InteropServices.Marshal.ReadInt32(peBuf, ppidOff));
                    allPids(nProc)  = double(typecast(rawPid, 'uint32'));
                    allPpids(nProc) = double(typecast(rawPpid, 'uint32'));
                    ok = double(mNext.Invoke([], aPe));
                end
                clear cPe cSnap;
                allPids  = allPids(1:nProc);
                allPpids = allPpids(1:nProc);

                % Collect roots and all descendant PIDs via BFS
                treePids = roots;
                iter = 0;
                while iter < 64
                    iter = iter + 1;
                    kids = allPids(ismember(allPpids, treePids));
                    kids = setdiff(kids(kids > 0), treePids);
                    if isempty(kids), break; end
                    treePids = [treePids, kids]; %#ok<AGROW>
                end

                tBuf = System.Runtime.InteropServices.Marshal.AllocHGlobal(int32(32));
                cTB  = onCleanup(@() System.Runtime.InteropServices.Marshal.FreeHGlobal(tBuf));
                mOpen = nt.GetMethod('OpenProcess');
                mTime = nt.GetMethod('GetProcessTimes');
                aOp   = NET.createArray('System.Object', 3);
                aOp(1) = uint32(4096); % PROCESS_QUERY_LIMITED_INFORMATION
                aOp(2) = int32(0);
                aTm = NET.createArray('System.Object', 5);
                aTm(2) = tBuf;
                aTm(3) = System.IntPtr.Add(tBuf, int32(8));
                aTm(4) = System.IntPtr.Add(tBuf, int32(16));
                aTm(5) = System.IntPtr.Add(tBuf, int32(24));

                outPids = zeros(1, numel(treePids));
                outCpu  = zeros(1, numel(treePids));
                nOut    = 0;
                for i = 1:numel(treePids)
                    pid = treePids(i);
                    aOp(3) = uint32(pid);
                    hProc  = mOpen.Invoke([], aOp);
                    if hProc == System.IntPtr.Zero, continue; end
                    aTm(1) = hProc;
                    rTm    = double(mTime.Invoke([], aTm));
                    batch_sim.WorkerPool.closeWinHandle(nt, hProc);
                    if rTm ~= 0
                        kTicks = double(System.Runtime.InteropServices.Marshal.ReadInt64(tBuf, int32(16)));
                        uTicks = double(System.Runtime.InteropServices.Marshal.ReadInt64(tBuf, int32(24)));
                        if isfinite(kTicks) && isfinite(uTicks) && kTicks >= 0 && uTicks >= 0
                            nOut = nOut + 1;
                            outPids(nOut) = pid;
                            outCpu(nOut)  = (kTicks + uTicks) * 1e-7;
                        end
                    end
                end
                clear cTB;

                if nOut > 0
                    snap.ok        = true;
                    snap.pids      = outPids(1:nOut);
                    snap.cpuS      = outCpu(1:nOut);
                    snap.totalCpuS = sum(snap.cpuS);
                end
            catch
            end
        end

        function snap = sampleProcessTreeCpuUnix(roots)
            snap = struct('ok', false, 'pids', zeros(1, 0), 'cpuS', zeros(1, 0), 'totalCpuS', 0);
            try
                [st, out] = system('ps -eo pid=,ppid=,cputime= 2>/dev/null');
                if st ~= 0 || isempty(strtrim(out)), return; end
                lines    = strsplit(strtrim(out), newline);
                nL       = numel(lines);
                allPids  = zeros(1, nL);
                allPpids = zeros(1, nL);
                allCpu   = nan(1, nL);
                nProc    = 0;
                for i = 1:nL
                    parts = regexp(strtrim(lines{i}), '\s+', 'split');
                    if numel(parts) < 3, continue; end
                    pid  = str2double(parts{1});
                    ppid = str2double(parts{2});
                    cpuS = batch_sim.WorkerPool.parseCpuTimeStr(parts{3});
                    if isfinite(pid) && pid > 0 && isfinite(ppid) && isfinite(cpuS)
                        nProc = nProc + 1;
                        allPids(nProc)  = pid;
                        allPpids(nProc) = ppid;
                        allCpu(nProc)   = cpuS;
                    end
                end
                allPids  = allPids(1:nProc);
                allPpids = allPpids(1:nProc);
                allCpu   = allCpu(1:nProc);

                treePids = roots;
                iter = 0;
                while iter < 64
                    iter = iter + 1;
                    kids = allPids(ismember(allPpids, treePids));
                    kids = setdiff(kids(kids > 0), treePids);
                    if isempty(kids), break; end
                    treePids = [treePids, kids]; %#ok<AGROW>
                end
                mask = ismember(allPids, treePids);
                if any(mask)
                    snap.ok        = true;
                    snap.pids      = allPids(mask);
                    snap.cpuS      = allCpu(mask);
                    snap.totalCpuS = sum(snap.cpuS);
                end
            catch
            end
        end

        function sec = parseCpuTimeStr(str)
            sec  = NaN;
            txt  = strtrim(char(string(str)));
            if isempty(txt), return; end
            days = 0;
            dashIdx = find(txt == '-', 1);
            if ~isempty(dashIdx)
                days = str2double(txt(1:(dashIdx - 1)));
                txt  = txt((dashIdx + 1):end);
            end
            toks = strsplit(txt, ':');
            vals = str2double(toks);
            if any(~isfinite(vals)) || ~isfinite(days), return; end
            if numel(vals) == 3
                sec = days * 86400 + vals(1) * 3600 + vals(2) * 60 + vals(3);
            elseif numel(vals) == 2
                sec = days * 86400 + vals(1) * 60 + vals(2);
            elseif isscalar(vals)
                sec = days * 86400 + vals(1);
            end
        end

        function closeWinHandle(nt, h)
            try
                a = NET.createArray('System.Object', 1);
                a(1) = h;
                nt.GetMethod('CloseHandle').Invoke([], a);
            catch
            end
        end

        function [workerPath, workerRelPaths, workerVars] = resolveWorkerBundle(sampleTargetDir, monitor)
            %RESOLVEWORKERBUNDLE Prefer cached target_meta bundle in thin headless mode; else capture live.
            workerPath     = '';
            workerRelPaths = {};
            hasLiveProj    = ~isempty(which('sm_car_outbus.sldd')) && ...
                             ~isempty(which('sm_car_config_maneuver')) && ...
                             evalin('base', 'exist(''Vehicle'', ''var'')');
            if hasLiveProj
                workerPath = path;
                workerVars = batch_sim.WorkerPool.captureWorkerWorkspace();
                return;
            end
            metaPath = fullfile(sampleTargetDir, 'target_meta.mat');
            if isfile(metaPath)
                try
                    m = load(metaPath, 'workerVars', 'relPaths');
                    if isfield(m, 'workerVars') && isstruct(m.workerVars) && ...
                            isfield(m.workerVars, 'Vehicle') && ...
                            isfield(m, 'relPaths') && ~isempty(m.relPaths)
                        workerRelPaths = m.relPaths;
                        workerVars     = m.workerVars;
                        monitor.log('[parallel] Thin coordinator mode active (skipped openProject; using cached worker bundle).');
                        return;
                    end
                catch
                end
            end
            % Fallback for legacy targets built before workerVars/relPaths caching
            batch_sim.Config.ensureProjectLoaded();
            workerPath = path;
            workerVars = batch_sim.WorkerPool.captureWorkerWorkspace();
        end

        function bootstrapWorker(qData, queueDir, workerId)
            if isfield(qData, 'workerPath') && ~isempty(qData.workerPath)
                path(qData.workerPath);
            elseif isfield(qData, 'workerRelPaths') && ~isempty(qData.workerRelPaths)
                absP = batch_sim.WorkerPool.resolveProjectPaths(qData.workerRelPaths);
                if ~isempty(absP), addpath(absP{:}); end
            end
            if isfield(qData, 'workerVars') && isstruct(qData.workerVars)
                fns = fieldnames(qData.workerVars);
                for i = 1:numel(fns)
                    assignin('base', fns{i}, qData.workerVars.(fns{i}));
                end
            end
            batch_sim.Config.ensureProjectLoaded();
            try limitDerivativePerturbations(); catch, end
            try daesscSetMultibody(); catch, end

            % Strictly serialize sm_car loading and explicitly free committed/working-set memory
            % before releasing load_gate.lock and signaling coordinator to spawn the next worker.
            cGate = batch_sim.WorkerPool.acquireLoadGate(queueDir); %#ok<NASGU>
            batch_sim.Engine.loadSmCarQuiet();
            batch_sim.WorkerPool.releaseMemory();
            batch_sim.WorkerPool.writeLoadedFlag(queueDir, workerId);
            clear cGate;
        end

        function trimCoordinatorMemory(trimWorkspace)
            try
                if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
            catch
            end
            if trimWorkspace && (batchStartupOptionUsed || strcmp(getenv('SM_CAR_HEADLESS'), '1'))
                try
                    evalin('base', 'clear IDatabase MDatabase DDatabase CDatabase Scene');
                catch
                end
            end
            batch_sim.WorkerPool.releaseMemory();
        end

        function cGate = acquireLoadGate(queueDir)
            lockFile = fullfile(queueDir, 'load_gate.lock');
            token    = sprintf('%d_%d', matlabProcessID, randi(999999999));
            tWait    = tic;
            while toc(tWait) < 300
                if batch_sim.WorkerPool.tryCreateLockFile(lockFile, token)
                    cGate = onCleanup(@() batch_sim.WorkerPool.releaseLoadGate(lockFile, token));
                    return;
                end
                if isfile(lockFile)
                    d = dir(lockFile);
                    if ~isempty(d) && seconds(datetime('now') - datetime(d(1).datenum, 'ConvertFrom', 'datenum')) > 240
                        batch_sim.WorkerPool.safeDelete(lockFile);
                        continue;
                    end
                elseif isfolder(lockFile)
                    d = dir(lockFile);
                    dotIdx = find(strcmp({d.name}, '.'), 1);
                    if isempty(dotIdx), dotIdx = 1; end
                    if ~isempty(d) && seconds(datetime('now') - datetime(d(dotIdx).datenum, 'ConvertFrom', 'datenum')) > 240
                        batch_sim.WorkerPool.safeRmdir(lockFile);
                        continue;
                    end
                end
                pause(0.5);
            end
            cGate = onCleanup(@() []);
        end

        function releaseLoadGate(lockFile, token)
            if isfile(lockFile)
                try
                    if strcmp(strtrim(fileread(lockFile)), token)
                        delete(lockFile);
                    end
                catch
                end
            elseif isfolder(lockFile)
                tokFile = fullfile(lockFile, 'owner.txt');
                try
                    if isfile(tokFile) && strcmp(strtrim(fileread(tokFile)), token)
                        rmdir(lockFile, 's');
                    end
                catch
                end
            end
        end

        function ok = tryCreateLockFile(lockFile, token)
            if ispc && NET.isNETSupported
                try
                    fs = System.IO.File.Open(lockFile, ...
                        System.IO.FileMode.CreateNew, ...
                        System.IO.FileAccess.Write, ...
                        System.IO.FileShare.None);
                    cFs = onCleanup(@() fs.Dispose());
                    bytes = uint8(token);
                    if ~isempty(bytes)
                        fs.Write(bytes, 0, numel(bytes));
                    end
                    clear cFs;
                    ok = true;
                catch
                    ok = false;
                end
            elseif usejava('jvm')
                try
                    ok = logical(java.io.File(lockFile).createNewFile());
                    if ok
                        fid = fopen(lockFile, 'w');
                        if fid ~= -1
                            cF = onCleanup(@() fclose(fid));
                            fprintf(fid, '%s', token);
                        end
                    end
                catch
                    ok = false;
                end
            else
                [st, ~, msgId] = mkdir(lockFile);
                ok = (st == 1) && isempty(msgId);
                if ok
                    fid = fopen(fullfile(lockFile, 'owner.txt'), 'w');
                    if fid ~= -1
                        cF = onCleanup(@() fclose(fid));
                        fprintf(fid, '%s', token);
                    end
                end
            end
        end

        function proc = spawn(queueDir, workerId)
            rootDir  = batch_sim.Config.projectRoot();
            batchDir = fullfile(rootDir, 'batch');
            logFile  = fullfile(queueDir, sprintf('worker_%d.log', workerId));
            cmdStr   = sprintf('addpath(''%s''); batch_sim.WorkerPool.workerMain(''%s'', %d);', ...
                strrep(batchDir, '''', ''''''), strrep(queueDir, '''', ''''''), workerId);

            if ispc
                prevH = getenv('SM_CAR_HEADLESS');
                setenv('SM_CAR_HEADLESS', '1');
                cEnv = onCleanup(@() setenv('SM_CAR_HEADLESS', prevH));

                psi = System.Diagnostics.ProcessStartInfo();
                psi.FileName         = fullfile(matlabroot, 'bin', 'matlab.exe');
                psi.Arguments        = sprintf('-nojvm -batch "%s" -logfile "%s"', strrep(cmdStr, '"', '\"'), logFile);
                psi.WorkingDirectory = rootDir;
                psi.UseShellExecute  = false;
                psi.CreateNoWindow   = true;

                p = System.Diagnostics.Process.Start(psi);
                try p.PriorityClass = System.Diagnostics.ProcessPriorityClass.BelowNormal; catch, end
                proc = struct('isWin', true, 'handle', p, 'pid', double(p.Id));
            else
                matlabBin = fullfile(matlabroot, 'bin', 'matlab');
                escCmd = strrep(strrep(strrep(cmdStr, '\', '\\'), '"', '\"'), '$', '\$');
                escCmd = strrep(escCmd, '`', '\`');
                shCmd = sprintf(['if command -v setsid >/dev/null 2>&1; then ' ...
                    'SM_CAR_HEADLESS=1 setsid nice -n 10 "%s" -batch "%s" > "%s" 2>&1 & echo $!; ' ...
                    'else SM_CAR_HEADLESS=1 nice -n 10 "%s" -batch "%s" > "%s" 2>&1 & echo $!; fi'], ...
                    matlabBin, escCmd, logFile, matlabBin, escCmd, logFile);
                [~, out] = system(shCmd);
                proc = struct('isWin', false, 'handle', [], 'pid', str2double(strtrim(out)));
            end
        end

        function alive = isAlive(proc)
            alive = false;
            if isempty(proc), return; end
            if proc.isWin
                try alive = ~logical(proc.handle.HasExited); catch, end
            elseif isfinite(proc.pid) && proc.pid > 0
                [st, ~] = system(sprintf('kill -0 %d 2>/dev/null', round(proc.pid)));
                alive = (st == 0);
            end
        end

        function kill(p)
            if isempty(p) || ~batch_sim.WorkerPool.isAlive(p), return; end
            if p.isWin
                if isfinite(p.pid) && p.pid > 0
                    try system(sprintf('taskkill /F /T /PID %d >nul 2>&1', round(p.pid))); catch, end
                end
                try p.handle.Kill(); catch, end
            else
                pid = round(p.pid);
                try system(sprintf('pkill -TERM -P %d 2>/dev/null; kill -TERM -%d %d 2>/dev/null', pid, pid, pid)); catch, end
                pause(0.5);
                if batch_sim.WorkerPool.isAlive(p)
                    try system(sprintf('pkill -KILL -P %d 2>/dev/null; kill -KILL -%d %d 2>/dev/null', pid, pid, pid)); catch, end
                end
            end
        end

        function cleanup(procs)
            for i = 1:numel(procs)
                batch_sim.WorkerPool.kill(procs{i});
            end
        end

        function saveResultAtomic(queueDir, idx, rec)
            finalPath = fullfile(queueDir, sprintf('result_%03d.mat', idx));
            tmpPath   = fullfile(queueDir, sprintf('result_%03d.tmp.mat', idx));
            save(tmpPath, 'rec');
            movefile(tmpPath, finalPath, 'f');
        end

        function txt = collectLogs(queueDir, nWorkers)
            parts = {};
            for w = 1:nWorkers
                f = fullfile(queueDir, sprintf('worker_%d.log', w));
                if isfile(f)
                    parts{end+1} = sprintf('=== worker_%d.log ===\n%s', w, fileread(f)); %#ok<AGROW>
                end
            end
            txt = strjoin(parts, newline);
        end
    end
end

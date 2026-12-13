classdef WorkerPool
%BATCH_SIM.WORKERPOOL Multi-process headless MATLAB worker pool, atomic file
%   queue, stall/timeout watchdog, and R2026b headless TerminateProcess guard.

    methods (Static)
        function records = runParallel(cfg, compiledIdx, targetDirs, records, monitor, trimCoordinator)
            %RUNPARALLEL Dispatch compiled runs across bounded headless MATLAB workers.
            if nargin < 6, trimCoordinator = true; end
            queueDir = fullfile(cfg.outputDir, '.queue');
            if ~isfolder(queueDir), mkdir(queueDir); end
            cCleanQ = onCleanup(@() batch_sim.WorkerPool.safeRmdir(queueDir));

            compiledIdx = batch_sim.WorkerPool.orderByLpt(cfg, compiledIdx);
            [workerPath, workerRelPaths, workerVars] = batch_sim.WorkerPool.resolveWorkerBundle(targetDirs{compiledIdx(1)}, monitor);
            save(fullfile(queueDir, 'batch_jobs.mat'), ...
                'cfg', 'compiledIdx', 'targetDirs', 'workerPath', 'workerRelPaths', 'workerVars');
            batch_sim.WorkerPool.trimCoordinatorMemory(trimCoordinator);

            nWorkers = min(cfg.workers, numel(compiledIdx));
            monitor.log('[parallel] Spawning %d headless worker process(es) for %d compiled run(s)...', ...
                nWorkers, numel(compiledIdx));

            procs = cell(1, nWorkers);
            for w = 1:nWorkers
                if w > 1, pause(2.0); end % Brief stagger for process startup I/O
                procs{w} = batch_sim.WorkerPool.spawn(queueDir, w);
            end

            doneSet       = false(numel(cfg.runs), 1);
            respawns      = 0;
            maxRespawns   = nWorkers * 2;
            wLastRunIdx   = zeros(1, nWorkers);
            wLastProgT    = nan(1, nWorkers);
            wLastProgWall = nan(1, nWorkers);
            cKill         = onCleanup(@() batch_sim.WorkerPool.cleanup(procs));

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

                % 2. Poll active workers' progress, enforce timeouts, and handle crashes
                anyAlive = false;
                nowUtc   = posixtime(datetime('now', 'TimeZone', 'UTC'));
                for w = 1:nWorkers
                    alive      = batch_sim.WorkerPool.isAlive(procs{w});
                    activeFile = fullfile(queueDir, sprintf('active_W%d.json', w));
                    if alive
                        anyAlive = true;
                        if ~isfile(activeFile), continue; end
                        try
                            a      = jsondecode(fileread(activeFile));
                            wallEl = nowUtc - double(a.startedAt);
                            if wLastRunIdx(w) ~= a.runIndex
                                wLastRunIdx(w)   = a.runIndex;
                                wLastProgT(w)    = NaN;
                                wLastProgWall(w) = nowUtc;
                            end
                            prog = monitor.pollProgress(w, cfg.runs(a.runIndex), a.runWorkDir, a.stopTime, wallEl, 4.0);
                            if ~isempty(prog) && (isnan(wLastProgT(w)) || prog.t > wLastProgT(w) + 1e-4)
                                wLastProgT(w)    = prog.t;
                                wLastProgWall(w) = nowUtc;
                            end

                            hitRunCap = cfg.runTimeoutS > 0 && wallEl > cfg.runTimeoutS;
                            [hitStall, stallCap] = batch_sim.WorkerPool.isStalled( ...
                                wLastProgT(w), nowUtc - wLastProgWall(w), cfg.stallTimeoutS);
                            if (hitRunCap || hitStall) && ~doneSet(a.runIndex)
                                if hitStall
                                    if isnan(wLastProgT(w))
                                        msg = sprintf('Worker W%d produced no progress.json for >%.0fs.', w, stallCap);
                                    else
                                        msg = sprintf('Worker W%d stalled at t=%.2fs for >%.0fs.', w, wLastProgT(w), stallCap);
                                    end
                                else
                                    msg = sprintf('Worker W%d exceeded runTimeoutS (%.0fs).', w, cfg.runTimeoutS);
                                end
                                batch_sim.WorkerPool.kill(procs{w});
                                batch_sim.WorkerPool.safeDelete(activeFile);
                                batch_sim.WorkerPool.safeDelete(fullfile(a.runWorkDir, 'progress.json'));
                                wLastRunIdx(w) = 0;
                                [records, doneSet, procs, respawns] = batch_sim.WorkerPool.handleFailure( ...
                                    w, a.runIndex, 'TIMEOUT', msg, wallEl, queueDir, cfg, records, ...
                                    doneSet, procs, respawns, maxRespawns, compiledIdx, monitor);
                            end
                        catch
                        end
                    elseif isfile(activeFile)
                        try
                            a = jsondecode(fileread(activeFile));
                            batch_sim.WorkerPool.safeDelete(activeFile);
                            batch_sim.WorkerPool.safeDelete(fullfile(a.runWorkDir, 'progress.json'));
                            wLastRunIdx(w) = 0;
                            if ~doneSet(a.runIndex)
                                msg = sprintf('Worker W%d terminated unexpectedly.', w);
                                [records, doneSet, procs, respawns, didSpawn] = batch_sim.WorkerPool.handleFailure( ...
                                    w, a.runIndex, 'ERROR', msg, NaN, queueDir, cfg, records, ...
                                    doneSet, procs, respawns, maxRespawns, compiledIdx, monitor);
                                anyAlive = anyAlive || didSpawn;
                            end
                        catch
                            batch_sim.WorkerPool.safeDelete(activeFile);
                        end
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
            stopActive = batch_sim.Monitor.hasStopNow(cfg.outputDir);
            for k = 1:numel(compiledIdx)
                idx = compiledIdx(k);
                if doneSet(idx), continue; end
                resFile = fullfile(queueDir, sprintf('result_%03d.mat', idx));
                if isfile(resFile)
                    d = load(resFile);
                    records(idx) = batch_sim.Engine.finalizeRecord(d.rec, cfg.runs(idx), monitor);
                elseif stopActive
                    records(idx).status = 'STOPPED';
                    records(idx).metrics.stopReason = 'stop_now';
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

                batch_sim.WorkerPool.bootstrapWorker(qData, queueDir);

                activeFile = fullfile(queueDir, sprintf('active_W%d.json', workerId));
                cClean     = onCleanup(@() batch_sim.WorkerPool.safeDelete(activeFile));

                for k = 1:numel(compiledIdx)
                    if batch_sim.Monitor.hasStopNow(cfg.outputDir), break; end
                    idx = compiledIdx(k);
                    if ~batch_sim.WorkerPool.atomicClaim(fullfile(queueDir, sprintf('claim_%03d', idx)))
                        continue;
                    end

                    runSpec    = cfg.runs(idx);
                    targetDir  = targetDirs{idx};
                    runWorkDir = batch_sim.WorkerPool.prepareRunWorkDir(fullfile(cfg.outputDir, sprintf('.run_%03d', idx)));

                    tMeta = load(fullfile(targetDir, 'target_meta.mat'));
                    stopT = batch_sim.Engine.resolveStopTime(runSpec, tMeta.nativeStopTime);
                    batch_sim.WorkerPool.writeJson(activeFile, struct( ...
                        'workerId', workerId, 'runIndex', idx, ...
                        'runWorkDir', runWorkDir, 'stopTime', stopT, ...
                        'startedAt', posixtime(datetime('now', 'TimeZone', 'UTC'))));

                    rec = batch_sim.Engine.executeCompiledRun(runSpec, targetDir, tMeta, cfg, runWorkDir);
                    batch_sim.WorkerPool.saveResultAtomic(queueDir, idx, rec);
                    batch_sim.WorkerPool.safeDelete(activeFile);
                    batch_sim.WorkerPool.safeRmdir(runWorkDir);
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

        function [stalled, capS] = isStalled(lastProgT, elapsedSinceProgS, stallTimeoutS)
            %ISSTALLED True when worker has exceeded stall timeout (with init/startup grace window).
            capS = double(stallTimeoutS);
            if capS <= 0
                stalled = false;
                return;
            end
            if isnan(lastProgT) || lastProgT <= 1e-4
                capS = max(capS * 2, 600);
            end
            stalled = double(elapsedSinceProgS) > capS;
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
            didSpawn = false;
            wLog = fullfile(queueDir, sprintf('worker_%d.log', w));
            logTxt = '';
            if isfile(wLog), logTxt = fileread(wLog); end

            rec = batch_sim.Engine.newRecord(cfg.runs(idx), status, msg, sprintf('%s\n\n%s', msg, logTxt));
            rec.wallTimeS = wallEl;
            if strcmp(status, 'TIMEOUT'), rec.metrics.stopReason = 'timeout'; end
            doneSet(idx) = true;
            records = batch_sim.Engine.recordAndPersist(records, idx, rec, cfg, monitor, true);

            hasUnclaimed = any(arrayfun(@(i) ~doneSet(i) && ...
                ~isfolder(fullfile(queueDir, sprintf('claim_%03d', i))), compiledIdx));
            if cfg.continueOnError && respawns < maxRespawns && ...
                    ~batch_sim.Monitor.hasStopNow(cfg.outputDir) && hasUnclaimed
                respawns = respawns + 1;
                monitor.log('[parallel] Respawning worker W%d after %s (attempt %d)...', w, lower(status), respawns);
                procs{w} = batch_sim.WorkerPool.spawn(queueDir, w);
                didSpawn = true;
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

        function bootstrapWorker(qData, queueDir)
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

            cGate = batch_sim.WorkerPool.acquireLoadGate(queueDir); %#ok<NASGU>
            batch_sim.Engine.loadSmCarQuiet();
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
            try
                if usejava('jvm'), java.lang.System.gc(); end
            catch
            end
        end

        function cGate = acquireLoadGate(queueDir)
            lockDir = fullfile(queueDir, 'load_gate.lock');
            tWait = tic;
            while toc(tWait) < 240
                if batch_sim.WorkerPool.atomicClaim(lockDir)
                    cGate = onCleanup(@() batch_sim.WorkerPool.safeRmdir(lockDir));
                    return;
                end
                if isfolder(lockDir)
                    d = dir(lockDir);
                    if ~isempty(d) && seconds(datetime('now') - datetime(d(1).datenum, 'ConvertFrom', 'datenum')) > 180
                        batch_sim.WorkerPool.safeRmdir(lockDir);
                        continue;
                    end
                end
                pause(0.5);
            end
            cGate = onCleanup(@() []);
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
                psi.Arguments        = sprintf('-nojvm -batch "%s" -logfile "%s"', cmdStr, logFile);
                psi.WorkingDirectory = rootDir;
                psi.UseShellExecute  = false;
                psi.CreateNoWindow   = true;

                p = System.Diagnostics.Process.Start(psi);
                try p.PriorityClass = System.Diagnostics.ProcessPriorityClass.BelowNormal; catch, end
                proc = struct('isWin', true, 'handle', p, 'pid', double(p.Id));
            else
                matlabBin = fullfile(matlabroot, 'bin', 'matlab');
                shCmd = sprintf('SM_CAR_HEADLESS=1 nice -n 10 "%s" -batch "%s" > "%s" 2>&1 & echo $!', ...
                    matlabBin, strrep(cmdStr, '"', '\"'), logFile);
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
                try system(sprintf('kill -TERM %d 2>/dev/null', round(p.pid))); catch, end
            end
        end

        function cleanup(procs)
            for i = 1:numel(procs)
                batch_sim.WorkerPool.kill(procs{i});
            end
        end

        function ok = atomicClaim(claimDir)
            if usejava('jvm')
                ok = logical(java.io.File(claimDir).mkdir());
            else
                [~, ~, msgId] = mkdir(claimDir);
                ok = ~strcmp(msgId, 'MATLAB:MKDIR:DirectoryExists');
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

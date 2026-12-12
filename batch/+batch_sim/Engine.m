classdef Engine
%BATCH_SIM.ENGINE Rapid Accelerator target cache/build, multi-process worker
%   orchestration, single-worker in-process execution, and slim Normal fallback.

    methods (Static)
        function records = runBatch(cfg, monitor)
            %RUNBATCH Execute all runs in a normalized v2 config.
            nRuns = numel(cfg.runs);
            records = batch_sim.Engine.initRecords(cfg.runs);
            monitor.updateManifest(records);

            compiledIdx = [];
            normalIdx   = [];
            for i = 1:nRuns
                useNormal = strcmp(cfg.mode, 'normal') || ~isempty(cfg.runs(i).preSimHook);
                if useNormal
                    normalIdx(end+1) = i; %#ok<AGROW>
                else
                    compiledIdx(end+1) = i; %#ok<AGROW>
                end
            end

            % --- 1. Compiled (Rapid Accelerator) runs ---
            if ~isempty(compiledIdx)
                targetMap = batch_sim.Engine.prepareTargets(cfg, compiledIdx, monitor);
                if cfg.workers <= 1 || isscalar(compiledIdx)
                    records = batch_sim.Engine.runCompiledSerial(cfg, compiledIdx, targetMap, records, monitor);
                else
                    records = batch_sim.Engine.runCompiledParallel(cfg, compiledIdx, targetMap, records, monitor);
                end
            end

            % --- 2. Normal-mode / custom-hook runs ---
            if ~isempty(normalIdx)
                records = batch_sim.Engine.runNormalSerial(cfg, normalIdx, records, monitor);
            end
        end

        function workerMain(queueDir, workerId)
            %WORKERMAIN Entry point for headless multi-process worker instances.
            exitCode = 0;
            try
                rootDir = batch_sim.Config.projectRoot();
                if isempty(which('sm_car_outbus.sldd')) || isempty(which('sm_car_config_maneuver'))
                    openProject(fullfile(rootDir, 'SSVT_FSAE.prj'));
                end
                if ~bdIsLoaded('sm_car')
                    load_system('sm_car');
                end

                qData = load(fullfile(queueDir, 'batch_jobs.mat'));
                cfg         = qData.cfg;
                compiledIdx = qData.compiledIdx;
                targetDirs  = qData.targetDirs;
                activeFile  = fullfile(queueDir, sprintf('active_W%d.json', workerId));
                cClean = onCleanup(@() batch_sim.Engine.safeDelete(activeFile));

                for k = 1:numel(compiledIdx)
                    if batch_sim.Monitor.hasStopNow(cfg.outputDir)
                        break;
                    end
                    idx = compiledIdx(k);
                    claimDir = fullfile(queueDir, sprintf('claim_%03d', idx));
                    if ~batch_sim.Engine.atomicClaim(claimDir)
                        continue;
                    end

                    runSpec    = cfg.runs(idx);
                    targetDir  = targetDirs{idx};
                    runWorkDir = fullfile(cfg.outputDir, sprintf('.run_%03d', idx));
                    if ~isfolder(runWorkDir), mkdir(runWorkDir); end

                    tMeta = load(fullfile(targetDir, 'target_meta.mat'));
                    stopT = batch_sim.Engine.resolveStopTime(runSpec, tMeta.nativeStopTime);
                    batch_sim.Engine.writeJsonFile(activeFile, struct( ...
                        'workerId', workerId, 'runIndex', idx, ...
                        'runWorkDir', runWorkDir, 'stopTime', stopT, ...
                        'startedAt', posixtime(datetime('now', 'TimeZone', 'UTC'))));

                    rec = batch_sim.Engine.executeCompiledRun(runSpec, targetDir, tMeta, cfg, runWorkDir);
                    batch_sim.Engine.saveResultAtomic(queueDir, idx, rec);
                    batch_sim.Engine.safeDelete(activeFile);
                    batch_sim.Engine.safeRmdir(runWorkDir);
                end
            catch ME
                fprintf(2, '[Worker %d FATAL] %s\n', workerId, getReport(ME, 'extended', 'hyperlinks', 'off'));
                exitCode = 1;
            end
            batch_sim.Engine.haltIfHeadless(exitCode);
        end

        function hash = targetKeyHash(maneuver, stParams)
            %TARGETKEYHASH Compute deterministic 12-hex-char structural cache key.
            rootDir = batch_sim.Config.projectRoot();
            fpFiles = { ...
                fullfile(rootDir, 'sm_car.slx'), ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Utilities', 'Body_Utilities.slx'), ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Tire', 'MFMbody', 'MFMbody', 'Tire_MFMbody.slx'), ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Brakes.xlsx'), ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Chassis.xlsx'), ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Powertrain.xlsx')};

            md = java.security.MessageDigest.getInstance('SHA-256');
            ccName = 'default';
            try
                cc = mex.getCompilerConfigurations('C', 'Selected');
                if ~isempty(cc) && ~isempty(cc(1).ShortName)
                    ccName = char(cc(1).ShortName);
                end
            catch
            end
            header = sprintf('v2_bp2|%s|dF=%.6g|dR=%.6g|%s|%s|', ...
                lower(strtrim(char(maneuver))), ...
                double(stParams.damperScale_F), double(stParams.damperScale_R), ...
                version('-release'), ccName);
            md.update(uint8(header));

            for i = 1:numel(fpFiles)
                f = fpFiles{i};
                if isfile(f)
                    fid = fopen(f, 'r');
                    if fid ~= -1
                        bytes = fread(fid, inf, '*uint8');
                        fclose(fid);
                        md.update(bytes);
                    end
                end
            end
            digest = typecast(md.digest(), 'uint8');
            hexStr = lower(reshape(dec2hex(digest, 2).', 1, []));
            hash = hexStr(1:12);
        end

        function haltIfHeadless(exitCode)
            %HALTIFHEADLESS Terminate headless -batch MATLAB cleanly (avoids R2026b shutdown hang).
            if nargin < 1, exitCode = 0; end
            if ~batchStartupOptionUsed
                return;
            end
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
    end

    methods (Static, Access = private)
        function records = initRecords(runs)
            n = numel(runs);
            records = repmat(struct( ...
                'runIndex',  0, ...
                'tag',       '', ...
                'maneuver',  '', ...
                'status',    'PENDING', ...
                'wallTimeS', NaN, ...
                'metrics',   batch_sim.Outputs.emptyMetrics(), ...
                'matFile',   '', ...
                'matBytes',  0, ...
                'errorMsg',  '', ...
                'errorFile', ''), n, 1);
            for i = 1:n
                records(i).runIndex = runs(i).index;
                records(i).tag      = runs(i).tag;
                records(i).maneuver = runs(i).maneuver;
            end
        end

        function targetDirs = prepareTargets(cfg, compiledIdx, monitor)
            rootDir    = batch_sim.Config.projectRoot();
            targetsRoot = fullfile(rootDir, 'work', 'targets');
            if ~isfolder(targetsRoot), mkdir(targetsRoot); end

            targetDirs = cell(numel(cfg.runs), 1);
            seenKeys   = containers.Map('KeyType', 'char', 'ValueType', 'char');
            baseVehicle = [];

            for k = 1:numel(compiledIdx)
                idx = compiledIdx(k);
                r   = cfg.runs(idx);
                st  = batch_sim.Params.structuralParams(r.params);
                key = batch_sim.Engine.targetKeyHash(r.maneuver, st);
                tDir = fullfile(targetsRoot, key);
                targetDirs{idx} = tDir;

                if isKey(seenKeys, key)
                    continue;
                end
                seenKeys(key) = tDir;

                if ~cfg.rebuild && batch_sim.Engine.isValidTarget(tDir)
                    monitor.log('[target] Cache HIT: %s (maneuver="%s", damper=[%.2g,%.2g])', ...
                        key, r.maneuver, st.damperScale_F, st.damperScale_R);
                else
                    if isempty(baseVehicle)
                        baseVehicle = batch_sim.Engine.captureBaseVehicle();
                    end
                    batch_sim.Engine.buildTarget(r.maneuver, st, baseVehicle, tDir, key, monitor);
                end
            end
        end

        function tf = isValidTarget(tDir)
            metaFile = fullfile(tDir, 'target_meta.mat');
            if ~isfile(metaFile)
                tf = false;
                return;
            end
            rDir = fullfile(tDir, 'slprj', 'raccel', 'sm_car');
            if ispc
                tf = isfile(fullfile(rDir, 'sm_car.dll')) || isfile(fullfile(rDir, 'sm_car.exe'));
            else
                tf = isfile(fullfile(rDir, 'sm_car.so')) || ...
                     isfile(fullfile(rDir, 'sm_car.dylib')) || ...
                     isfile(fullfile(rDir, 'sm_car'));
            end
        end

        function baseVehicle = captureBaseVehicle()
            if evalin('base', 'exist(''Vehicle'', ''var'')')
                baseVehicle = evalin('base', 'Vehicle');
            else
                baseVehicle = sm_car_read_database;
                assignin('base', 'Vehicle', baseVehicle);
            end
        end

        function buildTarget(maneuver, stParams, baseVehicle, targetDir, key, monitor)
            monitor.log('[target] Building Rapid Accelerator target %s (maneuver="%s", damper=[%.2g,%.2g])...', ...
                key, maneuver, stParams.damperScale_F, stParams.damperScale_R);
            t0 = tic;

            if ~isfolder(targetDir), mkdir(targetDir); end
            % Invalidate meta upfront so an interrupted build can never masquerade as a valid cache hit
            batch_sim.Engine.safeDelete(fullfile(targetDir, 'target_meta.mat'));
            origDir = pwd;
            origFgc = Simulink.fileGenControl('getConfig');
            cRestore = onCleanup(@() batch_sim.Engine.restoreBuildEnv(origDir, origFgc, baseVehicle));

            Simulink.fileGenControl('set', 'CacheFolder', targetDir, ...
                'CodeGenFolder', targetDir, 'createDir', true);
            cd(targetDir);

            if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
            assignin('base', 'Vehicle', baseVehicle);
            load_system('sm_car');

            sm_car_config_maneuver('sm_car', maneuver);
            nativeStopTime = str2double(get_param('sm_car', 'StopTime'));
            batch_sim.Params.applyStructural(stParams, baseVehicle);
            bindInfo = batch_sim.Params.bindToModel('sm_car');
            set_param('sm_car', ...
                'SimCompilerOptimization', 'on', ...
                'SimscapeLogType', 'none', ...
                'SignalLogging', 'off', ...
                'SaveOutput', 'on');

            wState = warning('off', 'all');
            cWarn = onCleanup(@() warning(wState));
            rtp = Simulink.BlockDiagram.buildRapidAcceleratorTarget('sm_car');
            clear cWarn;

            buildTimeS = toc(t0);
            meta = struct( ...
                'rtp',              rtp, ...
                'baseDefaults',     bindInfo.baseDefaults, ...
                'boundVars',        {bindInfo.boundVars}, ...
                'nativeStopTime',   nativeStopTime, ...
                'maneuver',         char(maneuver), ...
                'structuralParams', stParams, ...
                'buildTimeS',       buildTimeS, ...
                'builtAt',          char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
            save(fullfile(targetDir, 'target_meta.mat'), '-struct', 'meta');

            monitor.log('[target] Built %s in %.1fs (%d tunable bp_* vars).', ...
                key, buildTimeS, numel(batch_sim.Params.rtpVarNames(rtp)));
        end

        function restoreBuildEnv(origDir, origFgc, baseVehicle)
            try
                if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
            catch
            end
            try assignin('base', 'Vehicle', baseVehicle); catch, end
            try cd(origDir); catch, end
            try Simulink.fileGenControl('setConfig', 'config', origFgc); catch, end
        end

        function records = runCompiledSerial(cfg, compiledIdx, targetDirs, records, monitor)
            if ~bdIsLoaded('sm_car'), load_system('sm_car'); end
            for k = 1:numel(compiledIdx)
                idx = compiledIdx(k);
                if batch_sim.Monitor.hasStopNow(cfg.outputDir)
                    records(idx).status = 'STOPPED';
                    records(idx).metrics.stopReason = 'stop_now';
                    monitor.log('[W1] #%02d %s skipped (stop_now.flag active).', idx, cfg.runs(idx).tag);
                    continue;
                end

                runSpec    = cfg.runs(idx);
                targetDir  = targetDirs{idx};
                tMeta      = load(fullfile(targetDir, 'target_meta.mat'));
                stopT      = batch_sim.Engine.resolveStopTime(runSpec, tMeta.nativeStopTime);
                runWorkDir = fullfile(cfg.outputDir, sprintf('.run_%03d', idx));
                if ~isfolder(runWorkDir), mkdir(runWorkDir); end

                tStart = tic;
                tmr = timer('ExecutionMode', 'fixedSpacing', 'Period', 4.0, ...
                    'TimerFcn', @(~,~) monitor.pollProgress(1, runSpec, runWorkDir, stopT, toc(tStart), 3.5));
                cTmr = onCleanup(@() batch_sim.Engine.stopTimer(tmr));
                start(tmr);

                rec = batch_sim.Engine.executeCompiledRun(runSpec, targetDir, tMeta, cfg, runWorkDir);
                clear cTmr;
                batch_sim.Engine.safeRmdir(runWorkDir);

                records(idx) = batch_sim.Engine.finalizeRecord(rec, runSpec, monitor);
                monitor.updateManifest(records);
                monitor.updateMetrics(records, cfg.runs);

                if strcmp(records(idx).status, 'ERROR') && ~cfg.continueOnError
                    error('batch_sim:RunFailed', 'Run #%d (%s) failed: %s', idx, runSpec.tag, records(idx).errorMsg);
                end
            end
        end

        function records = runCompiledParallel(cfg, compiledIdx, targetDirs, records, monitor)
            queueDir = fullfile(cfg.outputDir, '.queue');
            if ~isfolder(queueDir), mkdir(queueDir); end
            cCleanQ = onCleanup(@() batch_sim.Engine.safeRmdir(queueDir));

            save(fullfile(queueDir, 'batch_jobs.mat'), 'cfg', 'compiledIdx', 'targetDirs');

            nWorkers = min(cfg.workers, numel(compiledIdx));
            monitor.log('[parallel] Spawning %d headless worker process(es) for %d compiled run(s)...', ...
                nWorkers, numel(compiledIdx));

            procs = cell(1, nWorkers);
            for w = 1:nWorkers
                procs{w} = batch_sim.Engine.spawnWorker(queueDir, w);
            end

            doneSet  = false(numel(cfg.runs), 1);
            respawns = 0;
            maxRespawns = nWorkers * 2;
            cKill = onCleanup(@() batch_sim.Engine.cleanupWorkers(procs));

            while true
                % 1. Harvest newly completed run results
                for k = 1:numel(compiledIdx)
                    idx = compiledIdx(k);
                    if doneSet(idx), continue; end
                    resFile = fullfile(queueDir, sprintf('result_%03d.mat', idx));
                    if isfile(resFile)
                        d = load(resFile);
                        records(idx) = batch_sim.Engine.finalizeRecord(d.rec, cfg.runs(idx), monitor);
                        doneSet(idx) = true;
                        monitor.updateManifest(records);
                        monitor.updateMetrics(records, cfg.runs);
                        if strcmp(records(idx).status, 'ERROR') && ~cfg.continueOnError
                            batch_sim.Monitor.requestStopNow(cfg.outputDir);
                            error('batch_sim:RunFailed', 'Run #%d (%s) failed: %s', ...
                                idx, cfg.runs(idx).tag, records(idx).errorMsg);
                        end
                    end
                end

                % 2. Poll active workers' progress.json & monitor crashes
                anyAlive = false;
                for w = 1:nWorkers
                    alive = batch_sim.Engine.isWorkerAlive(procs{w});
                    activeFile = fullfile(queueDir, sprintf('active_W%d.json', w));
                    if alive
                        anyAlive = true;
                        if isfile(activeFile)
                            try
                                a = jsondecode(fileread(activeFile));
                                wallEl = posixtime(datetime('now', 'TimeZone', 'UTC')) - double(a.startedAt);
                                monitor.pollProgress(w, cfg.runs(a.runIndex), a.runWorkDir, a.stopTime, wallEl, 4.0);
                            catch
                            end
                        end
                    elseif isfile(activeFile)
                        % Worker exited while holding an active run without writing result
                        try
                            a = jsondecode(fileread(activeFile));
                            idx = a.runIndex;
                            if ~doneSet(idx)
                                wLog = fullfile(queueDir, sprintf('worker_%d.log', w));
                                logTxt = '';
                                if isfile(wLog), logTxt = fileread(wLog); end
                                rec = batch_sim.Engine.makeErrorRecord(cfg.runs(idx), ...
                                    sprintf('Worker W%d terminated unexpectedly.', w), logTxt);
                                records(idx) = batch_sim.Engine.finalizeRecord(rec, cfg.runs(idx), monitor);
                                doneSet(idx) = true;
                                monitor.updateManifest(records);
                                monitor.updateMetrics(records, cfg.runs);
                            end
                        catch
                        end
                        batch_sim.Engine.safeDelete(activeFile);

                        % Respawn if unclaimed runs remain and continueOnError
                        if cfg.continueOnError && respawns < maxRespawns && ...
                                ~batch_sim.Monitor.hasStopNow(cfg.outputDir) && ...
                                any(~doneSet(compiledIdx))
                            respawns = respawns + 1;
                            monitor.log('[parallel] Respawning worker W%d (attempt %d)...', w, respawns);
                            procs{w} = batch_sim.Engine.spawnWorker(queueDir, w);
                            anyAlive = true;
                        end
                    end
                end

                if all(doneSet(compiledIdx)) || ~anyAlive
                    break;
                end
                pause(0.5);
            end

            % Mark any remaining unstarted runs
            stopFlagActive = batch_sim.Monitor.hasStopNow(cfg.outputDir);
            for k = 1:numel(compiledIdx)
                idx = compiledIdx(k);
                if ~doneSet(idx)
                    resFile = fullfile(queueDir, sprintf('result_%03d.mat', idx));
                    if isfile(resFile)
                        d = load(resFile);
                        records(idx) = batch_sim.Engine.finalizeRecord(d.rec, cfg.runs(idx), monitor);
                    elseif stopFlagActive
                        records(idx).status = 'STOPPED';
                        records(idx).metrics.stopReason = 'stop_now';
                    else
                        wLogTxt = batch_sim.Engine.collectWorkerLogs(queueDir, nWorkers);
                        rec = batch_sim.Engine.makeErrorRecord(cfg.runs(idx), ...
                            'Worker pool exited before completing run.', wLogTxt);
                        records(idx) = batch_sim.Engine.finalizeRecord(rec, cfg.runs(idx), monitor);
                    end
                end
            end
            monitor.updateManifest(records);
            monitor.updateMetrics(records, cfg.runs);
        end

        function rec = executeCompiledRun(runSpec, targetDir, targetMeta, cfg, runWorkDir)
            t0 = tic;
            rec = struct( ...
                'runIndex',  runSpec.index, ...
                'tag',       runSpec.tag, ...
                'maneuver',  runSpec.maneuver, ...
                'status',    'OK', ...
                'wallTimeS', NaN, ...
                'metrics',   batch_sim.Outputs.emptyMetrics(), ...
                'matFile',   '', ...
                'matBytes',  0, ...
                'errorMsg',  '', ...
                'errorReport', '');

            origDir = pwd;
            origFgc = Simulink.fileGenControl('getConfig');
            wState  = warning('off', 'all');
            cRest   = onCleanup(@() batch_sim.Engine.restoreRunEnv(origDir, origFgc, wState));

            try
                Simulink.fileGenControl('set', 'CacheFolder', targetDir, ...
                    'CodeGenFolder', targetDir, 'createDir', false);
                cd(runWorkDir);

                stopT  = batch_sim.Engine.resolveStopTime(runSpec, targetMeta.nativeStopTime);
                rtpRun = batch_sim.Params.applyToRtp(targetMeta.rtp, runSpec.params, targetMeta, 1);

                simOut = sim('sm_car', ...
                    'SimulationMode', 'rapid', ...
                    'RapidAcceleratorUpToDateCheck', 'off', ...
                    'RapidAcceleratorParameterSets', rtpRun, ...
                    'StopTime', num2str(stopT, 12), ...
                    'ReturnWorkspaceOutputs', 'on', ...
                    'SaveOutput', 'on', ...
                    'SignalLogging', 'off', ...
                    'SimscapeLogType', 'none');

                meta = struct( ...
                    'stopTime',        stopT, ...
                    'stopNowDetected', batch_sim.Monitor.hasStopNow(runWorkDir), ...
                    'stopLapDetected', batch_sim.Monitor.hasStopLap(runWorkDir));
                [kpi, matFile, matBytes] = batch_sim.Outputs.processRunOutput(simOut, runSpec, cfg, meta);

                rec.metrics   = kpi;
                rec.matFile   = matFile;
                rec.matBytes  = matBytes;
                rec.wallTimeS = toc(t0);
            catch ME
                rec.status      = 'ERROR';
                rec.wallTimeS   = toc(t0);
                rec.errorMsg    = ME.message;
                rec.errorReport = getReport(ME, 'extended', 'hyperlinks', 'off');
            end
        end

        function records = runNormalSerial(cfg, normalIdx, records, monitor)
            baseVehicle = batch_sim.Engine.captureBaseVehicle();
            origDir = pwd;
            cRest   = onCleanup(@() batch_sim.Engine.restoreNormalEnv(origDir, baseVehicle));

            for k = 1:numel(normalIdx)
                idx = normalIdx(k);
                if batch_sim.Monitor.hasStopNow(cfg.outputDir)
                    records(idx).status = 'STOPPED';
                    records(idx).metrics.stopReason = 'stop_now';
                    monitor.log('[Normal] #%02d %s skipped (stop_now.flag active).', idx, cfg.runs(idx).tag);
                    continue;
                end

                runSpec    = cfg.runs(idx);
                runWorkDir = fullfile(cfg.outputDir, sprintf('.run_%03d', idx));
                if ~isfolder(runWorkDir), mkdir(runWorkDir); end

                t0  = tic;
                rec = struct('runIndex', idx, 'tag', runSpec.tag, 'maneuver', runSpec.maneuver, ...
                    'status', 'OK', 'wallTimeS', NaN, 'metrics', batch_sim.Outputs.emptyMetrics(), ...
                    'matFile', '', 'matBytes', 0, 'errorMsg', '', 'errorReport', '');

                try
                    if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
                    assignin('base', 'Vehicle', baseVehicle);
                    load_system('sm_car');
                    sm_car_config_maneuver('sm_car', runSpec.maneuver);
                    nativeStop = str2double(get_param('sm_car', 'StopTime'));
                    stopT      = batch_sim.Engine.resolveStopTime(runSpec, nativeStop);

                    batch_sim.Params.applyNormal('sm_car', runSpec.params, struct('Vehicle', baseVehicle), 1);
                    if ~isempty(runSpec.preSimHook)
                        feval(runSpec.preSimHook, 'sm_car', runSpec);
                    end

                    cd(runWorkDir);
                    wState = warning('off', 'all');
                    cWarn  = onCleanup(@() warning(wState));
                    simOut = sim('sm_car', ...
                        'SimulationMode', 'normal', ...
                        'StopTime', num2str(stopT, 12), ...
                        'ReturnWorkspaceOutputs', 'on', ...
                        'SaveOutput', 'on', ...
                        'SignalLogging', 'off', ...
                        'SimscapeLogType', 'none');
                    clear cWarn;
                    cd(origDir);

                    meta = struct( ...
                        'stopTime',        stopT, ...
                        'stopNowDetected', batch_sim.Monitor.hasStopNow(runWorkDir), ...
                        'stopLapDetected', batch_sim.Monitor.hasStopLap(runWorkDir));
                    [kpi, matFile, matBytes] = batch_sim.Outputs.processRunOutput(simOut, runSpec, cfg, meta);
                    rec.metrics   = kpi;
                    rec.matFile   = matFile;
                    rec.matBytes  = matBytes;
                    rec.wallTimeS = toc(t0);
                catch ME
                    cd(origDir);
                    rec.status      = 'ERROR';
                    rec.wallTimeS   = toc(t0);
                    rec.errorMsg    = ME.message;
                    rec.errorReport = getReport(ME, 'extended', 'hyperlinks', 'off');
                end

                batch_sim.Engine.safeRmdir(runWorkDir);
                records(idx) = batch_sim.Engine.finalizeRecord(rec, runSpec, monitor);
                monitor.updateManifest(records);
                monitor.updateMetrics(records, cfg.runs);

                if strcmp(records(idx).status, 'ERROR') && ~cfg.continueOnError
                    error('batch_sim:RunFailed', 'Run #%d (%s) failed: %s', idx, runSpec.tag, records(idx).errorMsg);
                end
            end
        end

        function restoreRunEnv(origDir, origFgc, wState)
            try warning(wState); catch, end
            try cd(origDir); catch, end
            try Simulink.fileGenControl('setConfig', 'config', origFgc); catch, end
        end

        function restoreNormalEnv(origDir, baseVehicle)
            try cd(origDir); catch, end
            try
                if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
            catch
            end
            try assignin('base', 'Vehicle', baseVehicle); catch, end
        end

        function rec = finalizeRecord(rawRec, runSpec, monitor)
            rec = struct( ...
                'runIndex',  rawRec.runIndex, ...
                'tag',       rawRec.tag, ...
                'maneuver',  rawRec.maneuver, ...
                'status',    rawRec.status, ...
                'wallTimeS', rawRec.wallTimeS, ...
                'metrics',   rawRec.metrics, ...
                'matFile',   rawRec.matFile, ...
                'matBytes',  rawRec.matBytes, ...
                'errorMsg',  rawRec.errorMsg, ...
                'errorFile', '');

            if strcmp(rec.status, 'OK')
                monitor.log('[OK] #%02d %s | wall=%.1fs | t=%.2fs | dist=%.1fm | maxVx=%.2fm/s | stop=%s', ...
                    rec.runIndex, rec.tag, rec.wallTimeS, rec.metrics.endTime, ...
                    rec.metrics.distance, rec.metrics.maxVx, rec.metrics.stopReason);
            else
                rep = rawRec.errorMsg;
                if isfield(rawRec, 'errorReport') && ~isempty(rawRec.errorReport)
                    rep = rawRec.errorReport;
                end
                rec.errorFile = monitor.recordError(runSpec, rep);
                monitor.log('[ERR] #%02d %s | %s (see %s)', rec.runIndex, rec.tag, rec.errorMsg, rec.errorFile);
            end
        end

        function rec = makeErrorRecord(runSpec, errMsg, errReport)
            rec = struct( ...
                'runIndex',    runSpec.index, ...
                'tag',         runSpec.tag, ...
                'maneuver',    runSpec.maneuver, ...
                'status',      'ERROR', ...
                'wallTimeS',   NaN, ...
                'metrics',     batch_sim.Outputs.emptyMetrics(), ...
                'matFile',     '', ...
                'matBytes',    0, ...
                'errorMsg',    errMsg, ...
                'errorReport', errReport);
        end

        function proc = spawnWorker(queueDir, workerId)
            rootDir  = batch_sim.Config.projectRoot();
            batchDir = fullfile(rootDir, 'batch');
            logFile  = fullfile(queueDir, sprintf('worker_%d.log', workerId));
            cmdStr   = sprintf('addpath(''%s''); batch_sim.Engine.workerMain(''%s'', %d);', ...
                strrep(batchDir, '''', ''''''), strrep(queueDir, '''', ''''''), workerId);

            if ispc
                prevH = getenv('SM_CAR_HEADLESS');
                setenv('SM_CAR_HEADLESS', '1');
                cEnv = onCleanup(@() setenv('SM_CAR_HEADLESS', prevH));

                psi = System.Diagnostics.ProcessStartInfo();
                psi.FileName         = fullfile(matlabroot, 'bin', 'matlab.exe');
                psi.Arguments        = sprintf('-batch "%s" -logfile "%s"', cmdStr, logFile);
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

        function alive = isWorkerAlive(proc)
            alive = false;
            if isempty(proc), return; end
            if proc.isWin
                try alive = ~logical(proc.handle.HasExited); catch, end
            else
                if isfinite(proc.pid) && proc.pid > 0
                    [st, ~] = system(sprintf('kill -0 %d 2>/dev/null', round(proc.pid)));
                    alive = (st == 0);
                end
            end
        end

        function cleanupWorkers(procs)
            for i = 1:numel(procs)
                p = procs{i};
                if isempty(p), continue; end
                if batch_sim.Engine.isWorkerAlive(p)
                    if p.isWin
                        try p.handle.Kill(); catch, end
                    else
                        try system(sprintf('kill -TERM %d 2>/dev/null', round(p.pid))); catch, end
                    end
                end
            end
        end

        function ok = atomicClaim(claimDir)
            try
                ok = logical(java.io.File(claimDir).mkdir());
            catch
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

        function stopT = resolveStopTime(runSpec, nativeStopTime)
            if ~isempty(runSpec.stopTime) && isfinite(runSpec.stopTime)
                stopT = double(runSpec.stopTime);
            elseif isfinite(nativeStopTime) && nativeStopTime > 0
                stopT = double(nativeStopTime);
            else
                stopT = 40.0;
            end
        end

        function writeJsonFile(p, s)
            tmp = [p '.tmp'];
            fid = fopen(tmp, 'w');
            if fid ~= -1
                c = onCleanup(@() fclose(fid));
                fprintf(fid, '%s\n', jsonencode(s));
                clear c;
                movefile(tmp, p, 'f');
            end
        end

        function stopTimer(tmr)
            try stop(tmr); catch, end
            try delete(tmr); catch, end
        end

        function txt = collectWorkerLogs(queueDir, nWorkers)
            parts = {};
            for w = 1:nWorkers
                f = fullfile(queueDir, sprintf('worker_%d.log', w));
                if isfile(f)
                    parts{end+1} = sprintf('=== worker_%d.log ===\n%s', w, fileread(f)); %#ok<AGROW>
                end
            end
            txt = strjoin(parts, newline);
        end

        function safeDelete(p)
            if isfile(p), try delete(p); catch, end; end
        end

        function safeRmdir(d)
            if isfolder(d), try rmdir(d, 's'); catch, end; end
        end
    end
end

classdef Engine
%BATCH_SIM.ENGINE Rapid Accelerator target cache/build, compiled & Normal
%   execution, resume support, and batch orchestration.

    methods (Static)
        function records = runBatch(cfg, monitor)
            %RUNBATCH Execute all runs in a normalized v2 config.
            records = arrayfun(@(r) batch_sim.Engine.newRecord(r, 'PENDING'), cfg.runs(:));

            if cfg.resume
                records = batch_sim.Engine.loadResumedRecords(cfg, records, monitor);
            end
            monitor.updateManifest(records);

            pending     = arrayfun(@(r) ~strcmp(r.status, 'OK'), records);
            isNormal    = arrayfun(@(r) strcmp(cfg.mode, 'normal') || ~isempty(r.preSimHook), cfg.runs(:));
            compiledIdx = find(pending & ~isNormal)';
            normalIdx   = find(pending &  isNormal)';

            if ~isempty(compiledIdx)
                targetDirs = batch_sim.Engine.prepareTargets(cfg, compiledIdx, monitor);
                if cfg.workers <= 1 || isscalar(compiledIdx)
                    records = batch_sim.Engine.runCompiledSerial(cfg, compiledIdx, targetDirs, records, monitor);
                else
                    records = batch_sim.WorkerPool.runParallel(cfg, compiledIdx, targetDirs, records, monitor, isempty(normalIdx));
                end
            end

            if ~isempty(normalIdx)
                records = batch_sim.Engine.runNormalSerial(cfg, normalIdx, records, monitor);
            end
        end

        function hash = targetKeyHash(maneuver, stParams)
            %TARGETKEYHASH Compute deterministic 12-hex-char structural cache key.
            rootDir = batch_sim.Config.projectRoot();
            fpFiles = batch_sim.Engine.fingerprintFiles(rootDir);

            md = java.security.MessageDigest.getInstance('SHA-256');
            ccName = 'default';
            try
                cc = mex.getCompilerConfigurations('C', 'Selected');
                if ~isempty(cc) && ~isempty(cc(1).ShortName)
                    ccName = char(cc(1).ShortName);
                end
            catch
            end
            header = sprintf('v2_bp3|%s|dF=%.6g|dR=%.6g|%s|%s|', ...
                lower(strtrim(char(maneuver))), ...
                double(stParams.damperScale_F), double(stParams.damperScale_R), ...
                version('-release'), ccName);
            md.update(uint8(header));

            rootPrefix = [rootDir filesep];
            for i = 1:numel(fpFiles)
                fp = fpFiles{i};
                if isfile(fp)
                    rel = fp;
                    if startsWith(rel, rootPrefix)
                        rel = rel((numel(rootPrefix) + 1):end);
                    end
                    md.update(uint8([strrep(rel, '\', '/') '|']));
                    fid = fopen(fp, 'r');
                    if fid ~= -1
                        md.update(fread(fid, inf, '*uint8'));
                        fclose(fid);
                    end
                end
            end
            digest = typecast(md.digest(), 'uint8');
            hexStr = lower(reshape(dec2hex(digest, 2).', 1, []));
            hash = hexStr(1:12);
        end

        function files = fingerprintFiles(rootDir)
            %FINGERPRINTFILES Return sorted list of structural model, tire, and event files.
            if nargin < 1 || isempty(rootDir)
                rootDir = batch_sim.Config.projectRoot();
            end
            fixed = { ...
                fullfile(rootDir, 'sm_car.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Utilities', 'Body_Utilities.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Tire', 'MFMbody', 'MFMbody', 'Tire_MFMbody.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Linkage', 'DW Pushrod', 'DWPUSH.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Dampers', 'Damper', 'Damper_Nonlinear.slx'); ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Brakes.xlsx'); ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Chassis.xlsx'); ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Powertrain.xlsx')};

            globs = { ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Tire', 'Data_TIR', '*.tir'); ...
                fullfile(rootDir, 'Scripts_Data', 'Configure_Event', '*.m'); ...
                fullfile(rootDir, 'Libraries', 'Event', '*.m'); ...
                fullfile(rootDir, 'Libraries', 'Event', 'Scene', '**', '*.m')};

            dyn = {};
            for g = 1:numel(globs)
                dd = dir(globs{g});
                for k = 1:numel(dd)
                    if ~dd(k).isdir
                        dyn{end+1, 1} = fullfile(dd(k).folder, dd(k).name); %#ok<AGROW>
                    end
                end
            end
            files = unique([fixed; sort(dyn)], 'stable');
        end

        function rec = executeCompiledRun(runSpec, targetDir, targetMeta, cfg, runWorkDir)
            %EXECUTECOMPILEDRUN Run a single pre-built Rapid Accelerator target.
            t0      = tic;
            origDir = pwd;
            origFgc = Simulink.fileGenControl('getConfig');
            cWarn   = batch_sim.Engine.quietSimWarnings(); %#ok<NASGU>
            cRest   = onCleanup(@() batch_sim.Engine.restoreRunEnv(origDir, origFgc));

            try
                Simulink.fileGenControl('set', 'CacheFolder', targetDir, ...
                    'CodeGenFolder', targetDir, 'createDir', false);
                cd(runWorkDir);

                stopT  = batch_sim.Engine.resolveStopTime(runSpec, targetMeta.nativeStopTime);
                rtpRun = batch_sim.Params.applyToRtp(targetMeta.rtp, runSpec.params, targetMeta, 1);

                lastwarn('');
                simOut = sim('sm_car', ...
                    'SimulationMode', 'rapid', ...
                    'RapidAcceleratorUpToDateCheck', 'off', ...
                    'RapidAcceleratorParameterSets', rtpRun, ...
                    'StopTime', num2str(stopT, 12), ...
                    'ReturnWorkspaceOutputs', 'on', ...
                    'SaveOutput', 'on', ...
                    'SignalLogging', 'off', ...
                    'SimscapeLogType', 'none');

                [wMsg, ~] = lastwarn;
                if contains(wMsg, 'Unable to tune', 'IgnoreCase', true)
                    error('batch_sim:ParamNotTunable', 'Rapid Accelerator rejected tuned parameter: %s', wMsg);
                end

                rec = batch_sim.Engine.captureRunResult(simOut, runSpec, cfg, runWorkDir, stopT, toc(t0));
            catch ME
                rec = batch_sim.Engine.captureRunError(runSpec, ME, toc(t0));
            end
            clear cWarn cRest;
        end

        function rec = newRecord(runSpec, status, errMsg, errReport)
            %NEWRECORD Create a normalized run record struct.
            if nargin < 2, status = 'PENDING'; end
            if nargin < 3, errMsg = ''; end
            rec = struct( ...
                'runIndex',  runSpec.index, ...
                'tag',       runSpec.tag, ...
                'maneuver',  runSpec.maneuver, ...
                'status',    status, ...
                'wallTimeS', NaN, ...
                'metrics',   batch_sim.Outputs.emptyMetrics(), ...
                'matFile',   '', ...
                'matBytes',  0, ...
                'errorMsg',  errMsg, ...
                'errorFile', '');
            if nargin >= 4 && ~isempty(errReport)
                rec.errorReport = errReport;
            end
        end

        function records = recordAndPersist(records, idx, rawRec, cfg, monitor, stopPoolOnFail)
            if nargin < 6, stopPoolOnFail = false; end
            records(idx) = batch_sim.Engine.finalizeRecord(rawRec, cfg.runs(idx), monitor);
            monitor.updateManifest(records);
            monitor.updateMetrics(records, cfg.runs);
            if any(strcmp(records(idx).status, {'ERROR', 'TIMEOUT'})) && ~cfg.continueOnError
                if stopPoolOnFail
                    batch_sim.Monitor.requestStopNow(cfg.outputDir);
                end
                error('batch_sim:RunFailed', 'Run #%d (%s) failed: %s', ...
                    idx, cfg.runs(idx).tag, records(idx).errorMsg);
            end
        end

        function rec = finalizeRecord(rawRec, runSpec, monitor)
            rec = batch_sim.Engine.newRecord(runSpec, rawRec.status, rawRec.errorMsg);
            rec.wallTimeS = rawRec.wallTimeS;
            rec.metrics   = rawRec.metrics;
            rec.matFile   = rawRec.matFile;
            rec.matBytes  = rawRec.matBytes;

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

        function stopT = resolveStopTime(runSpec, nativeStopTime)
            if ~isempty(runSpec.stopTime) && isfinite(runSpec.stopTime)
                stopT = double(runSpec.stopTime);
            elseif isfinite(nativeStopTime) && nativeStopTime > 0
                stopT = double(nativeStopTime);
            else
                stopT = 40.0;
            end
        end

        function loadSmCarQuiet()
            if bdIsLoaded('sm_car'), return; end
            cWarn = batch_sim.Engine.quietSimWarnings(); %#ok<NASGU>
            load_system('sm_car');
        end

        function records = loadResumedRecords(cfg, records, monitor)
            %LOADRESUMEDRECORDS Restore previously completed OK runs from manifest.csv/metrics.csv.
            for fl = {'stop_now.flag', 'stop_lap.flag'}
                fp = fullfile(cfg.outputDir, fl{1});
                if isfile(fp)
                    batch_sim.WorkerPool.safeDelete(fp);
                    monitor.log('[resume] Cleared stale %s', fl{1});
                end
            end
            if ~isfile(monitor.manifestPath), return; end
            try manTbl = readtable(monitor.manifestPath, 'TextType', 'string'); catch, return; end
            metTbl = table();
            if isfile(monitor.metricsPath)
                try metTbl = readtable(monitor.metricsPath, 'TextType', 'string'); catch, end
            end

            nResumed = 0;
            kpiNames = fieldnames(batch_sim.Outputs.emptyMetrics());
            for i = 1:numel(records)
                match = find(manTbl.tag == string(records(i).tag) & ...
                             manTbl.maneuver == string(records(i).maneuver) & ...
                             manTbl.status == "OK", 1, 'last');
                if isempty(match), continue; end

                matF = '';
                if any(strcmp(manTbl.Properties.VariableNames, 'matFile'))
                    rawMatF = manTbl.matFile(match);
                    if ~ismissing(rawMatF)
                        matF = strtrim(char(string(rawMatF)));
                    end
                end
                if strcmp(cfg.outputMode, 'full') && (isempty(matF) || ~isfile(matF))
                    continue;
                end

                records(i).status    = 'OK';
                records(i).wallTimeS = double(manTbl.wallTimeS(match));
                records(i).matFile   = matF;
                if ~isempty(matF) && isfile(matF)
                    d = dir(matF);
                    if ~isempty(d), records(i).matBytes = d(1).bytes; end
                end
                if ~isempty(metTbl)
                    mIdx = find(metTbl.tag == string(records(i).tag) & ...
                                metTbl.maneuver == string(records(i).maneuver), 1, 'last');
                    if ~isempty(mIdx)
                        mVars = metTbl.Properties.VariableNames;
                        for j = 1:numel(kpiNames)
                            kn = kpiNames{j};
                            if ~any(strcmp(mVars, kn)), continue; end
                            val = metTbl.(kn)(mIdx);
                            if strcmp(kn, 'completed')
                                records(i).metrics.(kn) = logical(val);
                            elseif strcmp(kn, 'stopReason')
                                if ~ismissing(val)
                                    records(i).metrics.(kn) = char(string(val));
                                end
                            else
                                records(i).metrics.(kn) = double(val);
                            end
                        end
                    end
                end
                nResumed = nResumed + 1;
            end
            if nResumed > 0
                monitor.log('[resume] Restored %d/%d previously completed run(s); %d remaining.', ...
                    nResumed, numel(records), numel(records) - nResumed);
            end
        end
    end

    methods (Static, Access = private)
        function rec = captureRunResult(simOut, runSpec, cfg, runWorkDir, stopT, wallS)
            meta = struct( ...
                'stopTime',        stopT, ...
                'stopNowDetected', batch_sim.Monitor.hasStopNow(runWorkDir), ...
                'stopLapDetected', batch_sim.Monitor.hasStopLap(runWorkDir));
            [kpi, matFile, matBytes] = batch_sim.Outputs.processRunOutput(simOut, runSpec, cfg, meta);
            rec           = batch_sim.Engine.newRecord(runSpec, 'OK');
            rec.metrics   = kpi;
            rec.matFile   = matFile;
            rec.matBytes  = matBytes;
            rec.wallTimeS = wallS;
        end

        function rec = captureRunError(runSpec, ME, wallS)
            rec = batch_sim.Engine.newRecord(runSpec, 'ERROR', ME.message, ...
                getReport(ME, 'extended', 'hyperlinks', 'off'));
            rec.wallTimeS = wallS;
        end

        function cWarn = quietSimWarnings()
            %QUIETSIMWARNINGS Suppress benign Simulink/MFEval chatter; keeps "Unable to tune" enabled.
            wIds = { ...
                'Simulink:Commands:SetParamLinkChangeWarn', ...
                'Simulink:Blocks:ParamOverrideInsideLibLink', ...
                'Simulink:Engine:OutputNotConnected', ...
                'Simulink:blocks:TDelayTimeTooSmall', ...
                'Simulink:SL_DataStoreNotRead', ...
                'MATLAB:strrep:InvalidInputType', ...
                'Simulink:Commands:FindSystemInvalidParamValue', ...
                'mfeval:eval:OutOfBounds'};
            prev  = cellfun(@(id) warning('off', id), wIds, 'UniformOutput', false);
            cWarn = onCleanup(@() cellfun(@warning, prev));
        end

        function targetDirs = prepareTargets(cfg, compiledIdx, monitor)
            targetsRoot = fullfile(batch_sim.Config.projectRoot(), 'work', 'targets');
            if ~isfolder(targetsRoot), mkdir(targetsRoot); end

            targetDirs  = cell(numel(cfg.runs), 1);
            seenKeys    = containers.Map('KeyType', 'char', 'ValueType', 'char');
            baseVehicle = [];

            for k = 1:numel(compiledIdx)
                idx  = compiledIdx(k);
                r    = cfg.runs(idx);
                st   = batch_sim.Params.structuralParams(r.params);
                key  = batch_sim.Engine.targetKeyHash(r.maneuver, st);
                tDir = fullfile(targetsRoot, key);
                targetDirs{idx} = tDir;

                if isKey(seenKeys, key), continue; end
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
            if ~isfile(fullfile(tDir, 'target_meta.mat'))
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

            batch_sim.WorkerPool.safeDelete(fullfile(targetDir, 'target_meta.mat'));
            batch_sim.WorkerPool.safeDelete(fullfile(targetDir, 'sm_car.slxc'));
            batch_sim.WorkerPool.safeRmdir(fullfile(targetDir, 'slprj'));
            if ~isfolder(targetDir), mkdir(targetDir); end

            origDir  = pwd;
            origFgc  = Simulink.fileGenControl('getConfig');
            cRestore = onCleanup(@() batch_sim.Engine.restoreBuildEnv(origDir, origFgc, baseVehicle));

            Simulink.fileGenControl('set', 'CacheFolder', targetDir, ...
                'CodeGenFolder', targetDir, 'createDir', true);
            cd(targetDir);

            if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
            assignin('base', 'Vehicle', baseVehicle);
            batch_sim.Engine.loadSmCarQuiet();

            sm_car_config_maneuver('sm_car', maneuver);
            nativeStopTime = str2double(get_param('sm_car', 'StopTime'));
            batch_sim.Params.applyStructural(stParams, baseVehicle);
            bindInfo = batch_sim.Params.bindToModel('sm_car');
            set_param('sm_car', ...
                'SimCompilerOptimization', 'on', ...
                'SimscapeLogType', 'none', ...
                'SimMechanicsOpenEditorOnUpdate', 'off', ...
                'SignalLogging', 'off', ...
                'SaveOutput', 'on');

            cWarn = batch_sim.Engine.quietSimWarnings(); %#ok<NASGU>
            rtp   = Simulink.BlockDiagram.buildRapidAcceleratorTarget('sm_car');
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

        function records = runCompiledSerial(cfg, compiledIdx, targetDirs, records, monitor)
            batch_sim.Engine.loadSmCarQuiet();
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
                runWorkDir = batch_sim.WorkerPool.prepareRunWorkDir(fullfile(cfg.outputDir, sprintf('.run_%03d', idx)));

                cTmr = batch_sim.Engine.startProgressTimer(monitor, 1, runSpec, runWorkDir, stopT); %#ok<NASGU>
                rec  = batch_sim.Engine.executeCompiledRun(runSpec, targetDir, tMeta, cfg, runWorkDir);
                clear cTmr;
                batch_sim.WorkerPool.safeRmdir(runWorkDir);

                records = batch_sim.Engine.recordAndPersist(records, idx, rec, cfg, monitor);
            end
        end

        function records = runNormalSerial(cfg, normalIdx, records, monitor)
            baseVehicle   = batch_sim.Engine.captureBaseVehicle();
            origDir       = pwd;
            cRest         = onCleanup(@() batch_sim.Engine.restoreNormalEnv(origDir, baseVehicle));
            lastManeuver  = '';
            dirtyFromHook = false;
            nativeStop    = 40.0;

            for k = 1:numel(normalIdx)
                idx = normalIdx(k);
                if batch_sim.Monitor.hasStopNow(cfg.outputDir)
                    records(idx).status = 'STOPPED';
                    records(idx).metrics.stopReason = 'stop_now';
                    monitor.log('[Normal] #%02d %s skipped (stop_now.flag active).', idx, cfg.runs(idx).tag);
                    continue;
                end

                runSpec    = cfg.runs(idx);
                runWorkDir = batch_sim.WorkerPool.prepareRunWorkDir(fullfile(cfg.outputDir, sprintf('.run_%03d', idx)));

                t0 = tic;
                try
                    if ~bdIsLoaded('sm_car') || ~strcmpi(lastManeuver, runSpec.maneuver) || dirtyFromHook
                        if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
                        assignin('base', 'Vehicle', baseVehicle);
                        batch_sim.Engine.loadSmCarQuiet();
                        sm_car_config_maneuver('sm_car', runSpec.maneuver);
                        set_param('sm_car', 'SimMechanicsOpenEditorOnUpdate', 'off');
                        nativeStop    = str2double(get_param('sm_car', 'StopTime'));
                        lastManeuver  = runSpec.maneuver;
                        dirtyFromHook = false;
                    end
                    stopT = batch_sim.Engine.resolveStopTime(runSpec, nativeStop);

                    batch_sim.Params.applyNormal('sm_car', runSpec.params, struct('Vehicle', baseVehicle), 1);
                    if ~isempty(runSpec.preSimHook)
                        feval(runSpec.preSimHook, 'sm_car', runSpec);
                        dirtyFromHook = true;
                    end

                    cd(runWorkDir);
                    cTmr   = batch_sim.Engine.startProgressTimer(monitor, 1, runSpec, runWorkDir, stopT); %#ok<NASGU>
                    wState = warning('off', 'all');
                    cWarn  = onCleanup(@() warning(wState));
                    simOut = sim('sm_car', ...
                        'SimulationMode', 'normal', ...
                        'StopTime', num2str(stopT, 12), ...
                        'ReturnWorkspaceOutputs', 'on', ...
                        'SaveOutput', 'on', ...
                        'SignalLogging', 'off', ...
                        'SimscapeLogType', 'none', ...
                        'SimMechanicsOpenEditorOnUpdate', 'off');
                    clear cWarn cTmr;
                    cd(origDir);

                    rec = batch_sim.Engine.captureRunResult(simOut, runSpec, cfg, runWorkDir, stopT, toc(t0));
                catch ME
                    cd(origDir);
                    dirtyFromHook = true;
                    rec = batch_sim.Engine.captureRunError(runSpec, ME, toc(t0));
                end

                batch_sim.WorkerPool.safeRmdir(runWorkDir);
                records = batch_sim.Engine.recordAndPersist(records, idx, rec, cfg, monitor);
            end
        end

        function cTmr = startProgressTimer(monitor, workerId, runSpec, runWorkDir, stopT)
            tStart = tic;
            tmr = timer('ExecutionMode', 'fixedSpacing', 'Period', 4.0, ...
                'TimerFcn', @(~,~) monitor.pollProgress(workerId, runSpec, runWorkDir, stopT, toc(tStart), 3.5));
            cTmr = onCleanup(@() batch_sim.Engine.stopTimer(tmr));
            start(tmr);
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

        function restoreRunEnv(origDir, origFgc)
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

        function stopTimer(tmr)
            try stop(tmr); catch, end
            try delete(tmr); catch, end
        end
    end
end

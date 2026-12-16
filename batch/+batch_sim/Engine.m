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

            % Thin headless coordinator: skip ~2 GB / ~40 s openProject when all remaining
            % runs dispatch to multi-process compiled workers (builds run isolated in children).
            isHeadless  = batchStartupOptionUsed || strcmp(getenv('SM_CAR_HEADLESS'), '1');
            thinCoord   = isHeadless && isempty(normalIdx) && cfg.workers > 1 && numel(compiledIdx) > 1;
            if ~thinCoord && (~isempty(compiledIdx) || ~isempty(normalIdx))
                batch_sim.Config.ensureProjectLoaded();
            end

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
            man     = batch_sim.Engine.canonicalizeManeuver(maneuver);
            tClass  = batch_sim.Engine.resolveTireClass(man);
            if isempty(tClass), tClass = 'default'; end

            ccName = 'default';
            try
                cc = mex.getCompilerConfigurations('C', 'Selected');
                if ~isempty(cc) && ~isempty(cc(1).ShortName)
                    ccName = char(cc(1).ShortName);
                end
            catch
            end
            header = sprintf('v2_bp4|%s|tire=%s|dF=%.6g|dR=%.6g|%s|%s|%s|', ...
                lower(man), lower(tClass), ...
                double(stParams.damperScale_F), double(stParams.damperScale_R), ...
                version('-release'), computer('arch'), ccName);

            hexStr = batch_sim.Engine.sha256Files(uint8(header), fpFiles, rootDir);
            hash   = hexStr(1:12);
        end

        function hexStr = sha256Files(headerBytes, fpFiles, rootDir, forceNet)
            %SHA256FILES Compute SHA-256 hex digest using JVM or .NET fallback (-nojvm safe on Windows).
            if nargin < 4, forceNet = false; end
            rootPrefix = [rootDir filesep];
            useJavaHash = ~forceNet && usejava('jvm');
            if useJavaHash
                md = java.security.MessageDigest.getInstance('SHA-256');
                md.update(uint8(headerBytes));
            elseif ispc && NET.isNETSupported
                ms = System.IO.MemoryStream();
                cMs = onCleanup(@() ms.Dispose());
                if ~isempty(headerBytes)
                    ms.Write(uint8(headerBytes), 0, numel(headerBytes));
                end
            else
                error('batch_sim:NoSha256', 'SHA-256 requires JVM (or .NET on Windows).');
            end

            for i = 1:numel(fpFiles)
                fp = fpFiles{i};
                if isfile(fp)
                    rel = fp;
                    if startsWith(rel, rootPrefix)
                        rel = rel((numel(rootPrefix) + 1):end);
                    end
                    tagB = uint8([strrep(rel, '\', '/') '|']);
                    fid = fopen(fp, 'r');
                    if fid ~= -1
                        dataB = fread(fid, inf, '*uint8');
                        fclose(fid);
                        if useJavaHash
                            md.update(tagB);
                            if ~isempty(dataB), md.update(dataB); end
                        else
                            ms.Write(tagB, 0, numel(tagB));
                            if ~isempty(dataB), ms.Write(dataB, 0, numel(dataB)); end
                        end
                    end
                end
            end

            if useJavaHash
                digest = typecast(md.digest(), 'uint8');
            else
                ms.Position = 0;
                sha = System.Security.Cryptography.SHA256.Create();
                cSha = onCleanup(@() sha.Dispose());
                digest = uint8(sha.ComputeHash(ms));
                clear cSha cMs;
            end
            hexStr = lower(reshape(dec2hex(digest, 2).', 1, []));
        end

        function files = fingerprintFiles(rootDir)
            %FINGERPRINTFILES Return sorted list of structural model, tire, and event files.
            if nargin < 1 || isempty(rootDir)
                rootDir = batch_sim.Config.projectRoot();
            end
            fixed = { ...
                fullfile(rootDir, 'sm_car.slx'); ...
                fullfile(rootDir, 'Scripts_Data', 'sm_car_outbus.sldd'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Utilities', 'Body_Utilities.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Utilities', 'Custom_lib.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Tire', 'MFMbody', 'MFMbody', 'Tire_MFMbody.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Tire', 'MFEval', 'Tire_MFEval.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Linkage', 'DW Pushrod', 'DWPUSH.slx'); ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Dampers', 'Damper', 'Damper_Nonlinear.slx'); ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Brakes.xlsx'); ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Chassis.xlsx'); ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', 'sm_car_ARTTU_Powertrain.xlsx'); ...
                fullfile(rootDir, 'batch', '+batch_sim', 'Params.m')};

            globs = { ...
                fullfile(rootDir, 'Libraries', 'Vehicle', 'Tire', 'Data_TIR', '*.tir'); ...
                fullfile(rootDir, 'Scripts_Data', 'Data_Vehicle', '*.m'); ...
                fullfile(rootDir, 'Scripts_Data', 'Configure_Event', '*.m'); ...
                fullfile(rootDir, 'Libraries', 'Event', '*.m'); ...
                fullfile(rootDir, 'Libraries', 'Event', 'Scene', '**', '*.m'); ...
                fullfile(rootDir, 'Libraries', 'Event', 'Scene', '**', '*.crg'); ...
                fullfile(rootDir, 'Libraries', 'Event', 'Scene', '**', '*.mat')};

            dyn = {};
            for g = 1:numel(globs)
                dd = dir(globs{g});
                for k = 1:numel(dd)
                    if ~dd(k).isdir && ~strcmpi(dd(k).name, 'Double_Lane_Change_trajectory_default.mat')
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
                batch_sim.Engine.assertNoUntunableDiagnostic(simOut);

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
            elseif strcmp(rec.status, 'STOPPED')
                monitor.log('[STOP] #%02d %s | wall=%.1fs | t=%.2fs | stop=%s', ...
                    rec.runIndex, rec.tag, rec.wallTimeS, rec.metrics.endTime, rec.metrics.stopReason);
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

        function man = canonicalizeManeuver(rawName)
            %CANONICALIZEMANEUVER Map sm_car.slx hyperlink labels to sm_car_config_maneuver names.
            man = strtrim(char(string(rawName)));
            switch lower(man)
                case 'balkans',           man = 'CRG Balkans';
                case 'balkans endurance', man = 'CRG Balkans End';
                case 'fsg',               man = 'CRG Germania';
                case 'constant speed',    man = 'Straight Constant Speed';
            end
        end

        function tClass = resolveTireClass(maneuver)
            %RESOLVETIRECLASS Match sm_car.slx hyperlinks & sm_car_config_road tire requirements.
            m = lower(batch_sim.Engine.canonicalizeManeuver(maneuver));
            if startsWith(m, 'crg ')
                tClass = 'MFMbody';
            elseif any(strcmp(m, { ...
                    'wot braking', 'turn', 'ramp steer', 'slalom', ...
                    'double lane change', 'skidpad', 'straight constant speed', ...
                    'ice patch', 'plateau z only', 'rough road z only', ...
                    'low speed steer', 'mallory park', 'mallory park ccw', ...
                    'fishhook', 'sine with dwell', 'constant radius closed-loop'}))
                tClass = 'MFEval';
            else
                tClass = '';
            end
        end

        function [man, tClass] = configureManeuver(mdl, maneuver)
            %CONFIGUREMANEUVER Set required Tire.class and invoke sm_car_config_maneuver.
            man    = batch_sim.Engine.canonicalizeManeuver(maneuver);
            tClass = batch_sim.Engine.resolveTireClass(man);
            if ~isempty(tClass) && evalin('base', 'exist(''Vehicle'', ''var'')')
                V = evalin('base', 'Vehicle');
                if isstruct(V) && isfield(V, 'Chassis') && isfield(V.Chassis, 'Tire') && ...
                        isfield(V.Chassis.Tire, 'class')
                    V.Chassis.Tire.class.Value = tClass;
                    assignin('base', 'Vehicle', V);
                end
            end
            sm_car_config_maneuver(mdl, man);
        end

        function buildTargetMain(maneuver, dF, dR, targetDir, key)
            %BUILDTARGETMAIN Entry point for isolated child MATLAB Rapid target builds.
            exitCode = 0;
            try
                batch_sim.Config.ensureProjectLoaded();
                baseVehicle = batch_sim.Engine.captureBaseVehicle();
                stParams    = struct('damperScale_F', double(dF), 'damperScale_R', double(dR));
                batch_sim.Engine.buildTarget(maneuver, stParams, baseVehicle, targetDir, key, []);
            catch ME
                fprintf(2, '[buildTargetMain FATAL] %s\n', getReport(ME, 'extended', 'hyperlinks', 'off'));
                exitCode = 1;
            end
            batch_sim.WorkerPool.haltIfHeadless(exitCode);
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
            try
                manTbl = batch_sim.Engine.readCsvWithStringCols(monitor.manifestPath, ...
                    {'tag','maneuver','status','stopReason','matFile','errorMsg'});
            catch
                return;
            end
            if ~all(ismember({'tag','maneuver','status'}, manTbl.Properties.VariableNames))
                return;
            end
            metTbl = table();
            if isfile(monitor.metricsPath)
                try
                    metTbl = batch_sim.Engine.readCsvWithStringCols(monitor.metricsPath, ...
                        {'tag','maneuver','stopReason'});
                catch
                end
            end

            nResumed = 0;
            kpiNames = fieldnames(batch_sim.Outputs.emptyMetrics());
            hasStopReason = any(strcmp(manTbl.Properties.VariableNames, 'stopReason'));
            hasWallTime   = any(strcmp(manTbl.Properties.VariableNames, 'wallTimeS'));
            for i = 1:numel(records)
                try
                    okMask = manTbl.tag == string(records(i).tag) & ...
                             manTbl.maneuver == string(records(i).maneuver) & ...
                             manTbl.status == "OK";
                    if hasStopReason
                        okMask = okMask & (ismissing(manTbl.stopReason) | manTbl.stopReason ~= "stop_now");
                    end
                    match = find(okMask, 1, 'last');
                    if isempty(match), continue; end

                    matF = '';
                    if any(strcmp(manTbl.Properties.VariableNames, 'matFile'))
                        rawMatF = manTbl.matFile(match);
                        if ~ismissing(rawMatF)
                            matF = strtrim(char(string(rawMatF)));
                        end
                    end
                    if ~isempty(matF) && ~isfile(matF)
                        [~, bn, ext] = fileparts(matF);
                        cand = fullfile(cfg.outputDir, [bn ext]);
                        if isfile(cand), matF = cand; end
                    end
                    matBytes = 0;
                    if ~isempty(matF) && isfile(matF)
                        d = dir(matF);
                        if ~isempty(d), matBytes = d(1).bytes; end
                    end
                    if strcmp(cfg.outputMode, 'full') && (isempty(matF) || matBytes <= 0)
                        continue;
                    end

                    rec = records(i);
                    rec.status   = 'OK';
                    rec.matFile  = matF;
                    rec.matBytes = matBytes;
                    if hasWallTime
                        rec.wallTimeS = double(manTbl.wallTimeS(match));
                    end
                    if ~isempty(metTbl) && all(ismember({'tag','maneuver'}, metTbl.Properties.VariableNames))
                        mIdx = find(metTbl.tag == string(records(i).tag) & ...
                                    metTbl.maneuver == string(records(i).maneuver), 1, 'last');
                        if ~isempty(mIdx)
                            mVars = metTbl.Properties.VariableNames;
                            for j = 1:numel(kpiNames)
                                kn = kpiNames{j};
                                if ~any(strcmp(mVars, kn)), continue; end
                                val = metTbl.(kn)(mIdx);
                                if strcmp(kn, 'completed')
                                    if islogical(val)
                                        rec.metrics.(kn) = val;
                                    elseif isnumeric(val) && isfinite(val)
                                        rec.metrics.(kn) = logical(val);
                                    else
                                        rec.metrics.(kn) = false;
                                    end
                                elseif strcmp(kn, 'stopReason')
                                    if ~ismissing(val)
                                        rec.metrics.(kn) = char(string(val));
                                    end
                                else
                                    rec.metrics.(kn) = double(val);
                                end
                            end
                        end
                    end
                    records(i) = rec;
                    nResumed = nResumed + 1;
                catch
                end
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
                'stopNowDetected', batch_sim.Monitor.hasStopNow(runWorkDir, true), ...
                'stopLapDetected', batch_sim.Monitor.hasStopLap(runWorkDir, true));
            [kpi, matFile, matBytes] = batch_sim.Outputs.processRunOutput(simOut, runSpec, cfg, meta);
            status = 'OK';
            if strcmp(kpi.stopReason, 'stop_now')
                status = 'STOPPED';
            end
            rec           = batch_sim.Engine.newRecord(runSpec, status);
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
            %QUIETSIMWARNINGS Suppress benign Simulink/MFeval 4.0 chatter; keeps "Unable to tune" enabled.
            wIds = { ...
                'Simulink:Commands:SetParamLinkChangeWarn', ...
                'Simulink:Blocks:ParamOverrideInsideLibLink', ...
                'Simulink:Engine:OutputNotConnected', ...
                'Simulink:blocks:TDelayTimeTooSmall', ...
                'Simulink:SL_DataStoreNotRead', ...
                'MATLAB:strrep:InvalidInputType', ...
                'Simulink:Commands:FindSystemInvalidParamValue', ...
                'MFeval:Results:Muy', ...
                'Solver:Limits:Exceeded', ...
                'Solver:CoeffChecks:Ex', ...
                'Solver:CoeffChecks:EHyp', ...
                'Solver:CoeffChecks:Ey', ...
                'Solver:CoeffChecks:Et', ...
                'Solver:CoeffChecks:Exa', ...
                'Solver:CoeffChecks:Eyk', ...
                'Solver:Radius:NegativeRho'};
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
                elseif cfg.workers > 1 && numel(compiledIdx) > 1
                    batch_sim.Engine.buildTargetIsolated(r.maneuver, st, tDir, key, monitor);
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

        function buildTargetIsolated(maneuver, stParams, targetDir, key, monitor)
            %BUILDTARGETISOLATED Build Rapid target in a short-lived child MATLAB process
            %   so ~6-10 GB C-codegen/MSVC build heap returns to OS before parallel workers launch.
            monitor.log('[target] Spawning isolated builder for %s (maneuver="%s", damper=[%.2g,%.2g])...', ...
                key, maneuver, stParams.damperScale_F, stParams.damperScale_R);
            t0 = tic;
            rootDir  = batch_sim.Config.projectRoot();
            batchDir = fullfile(rootDir, 'batch');
            if ~isfolder(targetDir), mkdir(targetDir); end
            logFile  = fullfile(targetDir, 'build.log');
            cmdStr   = sprintf( ...
                'addpath(''%s''); batch_sim.Engine.buildTargetMain(''%s'', %.12g, %.12g, ''%s'', ''%s'');', ...
                strrep(batchDir, '''', ''''''), strrep(char(maneuver), '''', ''''''), ...
                double(stParams.damperScale_F), double(stParams.damperScale_R), ...
                strrep(targetDir, '''', ''''''), strrep(key, '''', ''''''));

            prevH = getenv('SM_CAR_HEADLESS');
            setenv('SM_CAR_HEADLESS', '1');
            cEnv = onCleanup(@() setenv('SM_CAR_HEADLESS', prevH));
            outTxt = '';
            if ispc
                matlabBin = fullfile(matlabroot, 'bin', 'matlab.exe');
                psi = System.Diagnostics.ProcessStartInfo();
                psi.FileName               = matlabBin;
                psi.Arguments              = sprintf('-batch "%s" -logfile "%s"', strrep(cmdStr, '"', '\"'), logFile);
                psi.UseShellExecute        = false;
                psi.CreateNoWindow         = true;
                psi.RedirectStandardOutput = false;
                psi.RedirectStandardError  = false;
                p = System.Diagnostics.Process.Start(psi);
                cKill = onCleanup(@() batch_sim.Engine.killBuildProcess(p));
                p.WaitForExit();
                st = double(p.ExitCode);
                clear cKill;
            else
                matlabBin = fullfile(matlabroot, 'bin', 'matlab');
                escCmd = strrep(strrep(strrep(cmdStr, '\', '\\'), '"', '\"'), '$', '\$');
                escCmd = strrep(escCmd, '`', '\`');
                shCmd = sprintf('"%s" -batch "%s" > "%s" 2>&1', matlabBin, escCmd, logFile);
                [st, outTxt] = system(shCmd);
            end
            clear cEnv;
            if st ~= 0 || ~batch_sim.Engine.isValidTarget(targetDir)
                logTxt = outTxt;
                if isfile(logFile), logTxt = fileread(logFile); end
                error('batch_sim:IsolatedBuildFailed', ...
                    'Isolated target build failed for %s (exit=%d):\n%s', key, st, logTxt);
            end
            meta = load(fullfile(targetDir, 'target_meta.mat'), 'rtp');
            monitor.log('[target] Built %s in %.1fs (%d tunable bp_* vars, isolated heap released).', ...
                key, toc(t0), numel(batch_sim.Params.rtpVarNames(meta.rtp)));
        end

        function buildTarget(maneuver, stParams, baseVehicle, targetDir, key, monitor)
            if ~isempty(monitor)
                monitor.log('[target] Building Rapid Accelerator target %s (maneuver="%s", damper=[%.2g,%.2g])...', ...
                    key, maneuver, stParams.damperScale_F, stParams.damperScale_R);
            end
            t0 = tic;

            batch_sim.WorkerPool.safeDelete(fullfile(targetDir, 'target_meta.mat'));
            batch_sim.WorkerPool.safeDelete(fullfile(targetDir, 'sm_car.slxc'));
            batch_sim.WorkerPool.safeRmdir(fullfile(targetDir, 'slprj'));
            if ~isfolder(targetDir), mkdir(targetDir); end

            % Guard Windows 260-char MAX_PATH on long clone paths (>115 chars)
            useTempStage = ispc && strlength(targetDir) > 115;
            if useTempStage
                buildDir = fullfile(tempdir, sprintf('smr_%s_%d_%d', key, matlabProcessID, randi(999999)));
                batch_sim.WorkerPool.safeRmdir(buildDir);
                mkdir(buildDir);
                cStage = onCleanup(@() batch_sim.WorkerPool.safeRmdir(buildDir));
            else
                buildDir = targetDir;
            end

            origDir  = pwd;
            origFgc  = Simulink.fileGenControl('getConfig');
            wsSnap   = batch_sim.Engine.snapshotBaseVars();
            wsSnap.Vehicle = baseVehicle;
            cRestore = onCleanup(@() batch_sim.Engine.restoreModelEnv(origDir, wsSnap, origFgc));

            Simulink.fileGenControl('set', 'CacheFolder', buildDir, ...
                'CodeGenFolder', buildDir, 'createDir', true);
            cd(buildDir);

            if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
            assignin('base', 'Vehicle', baseVehicle);
            batch_sim.Engine.loadSmCarQuiet();

            [manCanon, tClass] = batch_sim.Engine.configureManeuver('sm_car', maneuver);
            nativeStopTime = str2double(get_param('sm_car', 'StopTime'));
            workerVars     = batch_sim.WorkerPool.captureWorkerWorkspace();
            relPaths       = batch_sim.WorkerPool.captureProjectRelPaths();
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
                'workerVars',       workerVars, ...
                'relPaths',         {relPaths}, ...
                'nativeStopTime',   nativeStopTime, ...
                'maneuver',         manCanon, ...
                'tireClass',        tClass, ...
                'structuralParams', stParams, ...
                'buildTimeS',       buildTimeS, ...
                'builtAt',          char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
            if useTempStage
                srcRaccel = fullfile(buildDir, 'slprj', 'raccel', 'sm_car');
                dstRaccel = fullfile(targetDir, 'slprj', 'raccel', 'sm_car');
                if ~isfolder(dstRaccel), mkdir(dstRaccel); end
                copyfile(srcRaccel, dstRaccel);
                if isfile(fullfile(buildDir, 'sm_car.slxc'))
                    copyfile(fullfile(buildDir, 'sm_car.slxc'), fullfile(targetDir, 'sm_car.slxc'));
                end
            end
            % Publish target_meta.mat atomically last so isValidTarget never sees a partial build
            tmpMeta = fullfile(targetDir, 'target_meta.tmp.mat');
            save(tmpMeta, '-struct', 'meta');
            movefile(tmpMeta, fullfile(targetDir, 'target_meta.mat'), 'f');
            if useTempStage, clear cStage; end
            clear cRestore;

            if ~isempty(monitor)
                monitor.log('[target] Built %s in %.1fs (%d tunable bp_* vars).', ...
                    key, buildTimeS, numel(batch_sim.Params.rtpVarNames(rtp)));
            end
        end

        function records = runCompiledSerial(cfg, compiledIdx, targetDirs, records, monitor)
            batch_sim.Engine.loadSmCarQuiet();
            batch_sim.WorkerPool.releaseMemory();
            for k = 1:numel(compiledIdx)
                idx = compiledIdx(k);
                stopNow = batch_sim.Monitor.hasStopNow(cfg.outputDir, false);
                stopLap = batch_sim.Monitor.hasStopLap(cfg.outputDir, false);
                if stopNow || stopLap
                    reason = 'stop_lap';
                    if stopNow, reason = 'stop_now'; end
                    records(idx).status = 'STOPPED';
                    records(idx).metrics.stopReason = reason;
                    monitor.log('[W1] #%02d %s skipped (%s.flag active).', idx, cfg.runs(idx).tag, reason);
                    continue;
                end

                runSpec    = cfg.runs(idx);
                targetDir  = targetDirs{idx};
                tMeta      = load(fullfile(targetDir, 'target_meta.mat'));
                stopT      = batch_sim.Engine.resolveStopTime(runSpec, tMeta.nativeStopTime);
                runWorkDir = batch_sim.WorkerPool.prepareRunWorkDir(fullfile(cfg.outputDir, sprintf('.run_%03d', idx)));

                cTmr = batch_sim.Engine.startProgressTimer(monitor, 1, runSpec, runWorkDir, stopT, cfg.runTimeoutS); %#ok<NASGU>
                rec  = batch_sim.Engine.executeCompiledRun(runSpec, targetDir, tMeta, cfg, runWorkDir);
                clear cTmr;
                batch_sim.WorkerPool.safeRmdir(runWorkDir);
                batch_sim.WorkerPool.releaseMemory();

                records = batch_sim.Engine.recordAndPersist(records, idx, rec, cfg, monitor);
            end
        end

        function records = runNormalSerial(cfg, normalIdx, records, monitor)
            baseVehicle   = batch_sim.Engine.captureBaseVehicle();
            wsSnap        = batch_sim.Engine.snapshotBaseVars();
            wsSnap.Vehicle = baseVehicle;
            preSdiIds     = batch_sim.Engine.safeSdiRunIds();
            origDir       = pwd;
            cRest         = onCleanup(@() batch_sim.Engine.restoreModelEnv(origDir, wsSnap));
            lastManeuver  = '';
            dirtyFromHook = false;
            nativeStop    = 40.0;
            manBaseline   = struct('Vehicle', baseVehicle);

            for k = 1:numel(normalIdx)
                idx = normalIdx(k);
                stopNow = batch_sim.Monitor.hasStopNow(cfg.outputDir, false);
                stopLap = batch_sim.Monitor.hasStopLap(cfg.outputDir, false);
                if stopNow || stopLap
                    reason = 'stop_lap';
                    if stopNow, reason = 'stop_now'; end
                    records(idx).status = 'STOPPED';
                    records(idx).metrics.stopReason = reason;
                    monitor.log('[Normal] #%02d %s skipped (%s.flag active).', idx, cfg.runs(idx).tag, reason);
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
                        batch_sim.Engine.configureManeuver('sm_car', runSpec.maneuver);
                        set_param('sm_car', 'SimMechanicsOpenEditorOnUpdate', 'off');
                        nativeStop    = str2double(get_param('sm_car', 'StopTime'));
                        manBaseline   = batch_sim.Engine.captureManeuverBaseline('sm_car');
                        lastManeuver  = runSpec.maneuver;
                        dirtyFromHook = false;
                    end
                    stopT = batch_sim.Engine.resolveStopTime(runSpec, nativeStop);

                    batch_sim.Params.applyNormal('sm_car', runSpec.params, manBaseline, 1);
                    if ~isempty(runSpec.preSimHook)
                        hook = runSpec.preSimHook;
                        if (ischar(hook) || isstring(hook)) && startsWith(strtrim(char(hook)), '@')
                            hook = str2func(strtrim(char(hook)));
                        end
                        feval(hook, 'sm_car', runSpec);
                        dirtyFromHook = true;
                    end

                    cd(runWorkDir);
                    cTmr   = batch_sim.Engine.startProgressTimer(monitor, 1, runSpec, runWorkDir, stopT, cfg.runTimeoutS); %#ok<NASGU>
                    cWarn  = batch_sim.Engine.quietSimWarnings(); %#ok<NASGU>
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
                    clear simOut;
                catch ME
                    cd(origDir);
                    dirtyFromHook = true;
                    rec = batch_sim.Engine.captureRunError(runSpec, ME, toc(t0));
                end

                batch_sim.Engine.cleanupNewSdiRuns(preSdiIds);
                batch_sim.WorkerPool.safeRmdir(runWorkDir);
                records = batch_sim.Engine.recordAndPersist(records, idx, rec, cfg, monitor);
            end
            clear cRest;
        end

        function cTmr = startProgressTimer(monitor, workerId, runSpec, runWorkDir, stopT, runTimeoutS)
            if nargin < 6, runTimeoutS = 0; end
            tStart = tic;
            tmr = timer('ExecutionMode', 'fixedSpacing', 'Period', 4.0, ...
                'TimerFcn', @(~,~) batch_sim.Engine.serialTimerTick( ...
                    monitor, workerId, runSpec, runWorkDir, stopT, tStart, runTimeoutS));
            cTmr = onCleanup(@() batch_sim.Engine.stopTimer(tmr));
            start(tmr);
        end

        function serialTimerTick(monitor, workerId, runSpec, runWorkDir, stopT, tStart, runTimeoutS)
            el = toc(tStart);
            monitor.pollProgress(workerId, runSpec, runWorkDir, stopT, el, 3.5);
            if runTimeoutS > 0 && el > runTimeoutS
                batch_sim.Monitor.requestStopNow(runWorkDir);
            end
        end

        function mb = captureManeuverBaseline(mdl)
            mb = struct();
            mb.Vehicle    = evalin('base', 'Vehicle');
            mb.Maneuver   = [];
            if evalin('base', 'exist(''Maneuver'', ''var'')')
                mb.Maneuver = evalin('base', 'Maneuver');
            end
            mb.muDefaults   = batch_sim.Params.readMuDefaults(mdl);
            mb.finalLap     = '1';
            mb.timeLapFinal = '10000';
            chkBlk = [mdl '/Check'];
            if getSimulinkBlockHandle(chkBlk) ~= -1
                mb.finalLap     = get_param(chkBlk, 'Final_lap');
                mb.timeLapFinal = get_param(chkBlk, 'Time_Lap_Final');
            end
        end

        function tbl = readCsvWithStringCols(csvPath, strCols)
            opts = detectImportOptions(csvPath);
            present = intersect(opts.VariableNames, strCols);
            if ~isempty(present)
                opts = setvartype(opts, present, 'string');
            end
            tbl = readtable(csvPath, opts);
        end

        function assertNoUntunableDiagnostic(simOut)
            try
                diags = simOut.SimulationMetadata.ExecutionInfo.WarningDiagnostics;
                for i = 1:numel(diags)
                    msg = '';
                    if isprop(diags(i), 'Diagnostic') || isfield(diags(i), 'Diagnostic')
                        msg = char(diags(i).Diagnostic.message);
                    end
                    if contains(msg, 'Unable to tune', 'IgnoreCase', true)
                        error('batch_sim:ParamNotTunable', 'Rapid Accelerator rejected tuned parameter: %s', msg);
                    end
                end
            catch ME
                if strcmp(ME.identifier, 'batch_sim:ParamNotTunable')
                    rethrow(ME);
                end
            end
        end

        function killBuildProcess(p)
            try
                if ~p.HasExited
                    pid = double(p.Id);
                    system(sprintf('taskkill /F /T /PID %d >NUL 2>&1', pid));
                end
            catch
            end
            try p.Dispose(); catch, end
        end

        function snap = snapshotBaseVars()
            snap = struct();
            for vn = {'Vehicle', 'Maneuver', 'Init', 'Driver'}
                if evalin('base', sprintf('exist(''%s'', ''var'')', vn{1}))
                    snap.(vn{1}) = evalin('base', vn{1});
                end
            end
        end

        function restoreBaseVars(snap)
            if ~isstruct(snap), return; end
            fns = fieldnames(snap);
            for k = 1:numel(fns)
                try assignin('base', fns{k}, snap.(fns{k})); catch, end
            end
        end

        function ids = safeSdiRunIds()
            ids = [];
            try
                ids = Simulink.sdi.getAllRunIDs();
            catch
            end
        end

        function cleanupNewSdiRuns(preIds)
            try
                curIds = Simulink.sdi.getAllRunIDs();
                newIds = setdiff(curIds, preIds);
                for k = 1:numel(newIds)
                    try Simulink.sdi.deleteRun(newIds(k)); catch, end
                end
            catch
            end
        end

        function restoreModelEnv(origDir, wsSnap, origFgc)
            try cd(origDir); catch, end
            try
                if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
            catch
            end
            batch_sim.Engine.restoreBaseVars(wsSnap);
            if nargin >= 3 && ~isempty(origFgc)
                try Simulink.fileGenControl('setConfig', 'config', origFgc); catch, end
            end
        end

        function restoreRunEnv(origDir, origFgc)
            try cd(origDir); catch, end
            try Simulink.fileGenControl('setConfig', 'config', origFgc); catch, end
        end

        function stopTimer(tmr)
            try stop(tmr); catch, end
            try delete(tmr); catch, end
        end
    end
end

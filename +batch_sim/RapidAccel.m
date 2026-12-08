classdef RapidAccel
%BATCH_SIM.RAPIDACCEL Rapid Accelerator target cache, RTP mapping & zero-rebuild patching.
%   Manages persistent compiled Rapid Accelerator targets under
%   work/rapid_targets/<key>/ keyed by structural model state (maneuver, tire
%   class, controller mode, trajectory args, vehicle preset, MATLAB release,
%   compiler, and sm_car.slx fingerprint).
%
%   Key capabilities:
%     - Isolated 1-worker process-pool cold builds on cache miss (zero client
%       RAM bloat and avoids R2026b client model-close shutdown hangs).
%     - Dynamic parsing of <mdl>_targ_data_map.m + baseline cross-checks against
%       build_rtp.mat (zero hardcoded RTP indices; supports muScale across all 8
%       MuScalingbyPosition_*_in/*_out params and mapped Control.TrqVec tvParams).
%     - Runtime-only master cache (~138 MB/target) & fast per-slot worker sync
%       into work/par_worker_slot_<id>/rapid/<key>/ (~0.25 s, non-destructive to
%       Normal-mode worker caches).
%     - Safe automatic fallback to Normal + FastRestart for structurally
%       incompatible runs (mass tweaks, custom hooks, unmapped tvParams, or
%       missing C compiler when cfg.rapidFallbackToNormal == true).

    methods (Static)
        function tf = isRapidMode(cfg)
            tf = isstruct(cfg) && isfield(cfg, 'simulationMode') && ...
                strcmpi(strtrim(char(cfg.simulationMode)), 'rapid-accelerator');
        end

        function [ok, shortName, fullName] = checkCompiler()
            ok = false;
            shortName = 'unknown';
            fullName  = '';
            try
                cc = mex.getCompilerConfigurations('C', 'Selected');
                if isempty(cc)
                    cc = mex.getCompilerConfigurations('C', 'Installed');
                end
                if ~isempty(cc)
                    c1 = cc(1);
                    ok = true;
                    if isprop(c1, 'ShortName') && ~isempty(c1.ShortName)
                        shortName = char(c1.ShortName);
                    end
                    if isprop(c1, 'Name') && ~isempty(c1.Name)
                        fullName = char(c1.Name);
                    else
                        fullName = shortName;
                    end
                end
            catch
                ok = false;
            end
        end

        function cacheRoot = resolveCacheRoot(projectRoot, cfg)
            if isfield(cfg, 'rapidTargetCacheDir') && ~isempty(strtrim(char(cfg.rapidTargetCacheDir)))
                cacheRoot = char(cfg.rapidTargetCacheDir);
            else
                cacheRoot = fullfile(projectRoot, 'work', 'rapid_targets');
            end
        end

        function [execGroups, rapidSummary] = ensureMasterTargets( ...
                projectRoot, mdl, execGroups, baseline, cfg, effWorkers, workerEnv, tracker)
            % Inspect Rapid-eligible groups, reuse cached targets, build missing
            % targets in an isolated 1-worker process pool (for effWorkers > 1),
            % and attach verified rapidTarget metadata to each Rapid-eligible group.
            rapidSummary = struct( ...
                'enabled', false, 'uniqueTargets', 0, 'cacheHits', 0, ...
                'builtTargets', 0, 'fallbackGroups', 0, 'compiler', '');

            if ~batch_sim.RapidAccel.isRapidMode(cfg)
                return;
            end

            [hasComp, compShort, compFull] = batch_sim.RapidAccel.checkCompiler();
            rapidSummary.compiler = compFull;
            if ~hasComp
                msg = ['No C compiler configured for MATLAB mex (required for Rapid Accelerator). ' ...
                       'Run "mex -setup C" to configure MSVC/GCC/MinGW.'];
                if cfg.rapidFallbackToNormal
                    fprintf('[rapid] WARN: %s Falling back to Normal + FastRestart.\n', msg);
                    for g = 1:numel(execGroups)
                        execGroups{g}.useRapidAccel = false;
                        execGroups{g}.rapidTarget   = [];
                    end
                    rapidSummary.fallbackGroups = numel(execGroups);
                    return;
                else
                    error('sm_car_batch_sim:NoCCompiler', '%s', msg);
                end
            end

            cacheRoot = batch_sim.RapidAccel.resolveCacheRoot(projectRoot, cfg);
            if exist(cacheRoot, 'dir') ~= 7
                mkdir(cacheRoot);
            end
            batch_sim.RapidAccel.cleanupStaleStaging(cacheRoot, projectRoot);

            rapidSummary.enabled = true;
            slxFingerprint = batch_sim.RapidAccel.computeModelFingerprint(projectRoot, mdl);
            forceRebuild   = isfield(cfg, 'rebuildRapidTarget') && logical(cfg.rebuildRapidTarget);

            % Map unique structural keys -> target descriptors
            targetMap   = containers.Map('KeyType', 'char', 'ValueType', 'any');
            orderedKeys = {};
            groupKeyMap = cell(numel(execGroups), 1);

            for g = 1:numel(execGroups)
                grp = execGroups{g};
                grp.useRapidAccel = false;
                grp.rapidTarget   = [];

                if ~isfield(grp, 'allowRapidAccel') || ~grp.allowRapidAccel
                    rapidSummary.fallbackGroups = rapidSummary.fallbackGroups + 1;
                    execGroups{g} = grp;
                    continue;
                end

                sampleRun = grp.runs{1};
                [tKey, fpStruct] = batch_sim.RapidAccel.computeTargetKey( ...
                    mdl, sampleRun, baseline, cfg, compShort, slxFingerprint);
                groupKeyMap{g} = tKey;

                if ~isKey(targetMap, tKey)
                    [isHit, cachedMeta] = batch_sim.RapidAccel.inspectCachedTarget( ...
                        cacheRoot, tKey, mdl, forceRebuild);
                    if isHit
                        cachedMeta = batch_sim.RapidAccel.ensureSetupRtpMapped(cachedMeta, mdl, baseline);
                    end
                    entry = struct( ...
                        'targetKey',   tKey, ...
                        'fingerprint', fpStruct, ...
                        'sampleRun',   sampleRun, ...
                        'isCacheHit',  isHit, ...
                        'meta',        cachedMeta);
                    targetMap(tKey) = entry;
                    orderedKeys{end+1} = tKey; %#ok<AGROW>
                end
                execGroups{g} = grp;
            end

            nUnique = numel(orderedKeys);
            rapidSummary.uniqueTargets = nUnique;
            if nUnique == 0
                fprintf('[rapid] No structurally Rapid-eligible groups (all runs use mass/custom hooks -> Normal mode).\n');
                return;
            end

            missingKeys = {};
            for k = 1:nUnique
                e = targetMap(orderedKeys{k});
                if e.isCacheHit
                    rapidSummary.cacheHits = rapidSummary.cacheHits + 1;
                else
                    missingKeys{end+1} = orderedKeys{k}; %#ok<AGROW>
                end
            end

            fprintf('[rapid] Compiler: %s | Targets: %d unique (%d cached, %d to build)\n', ...
                compFull, nUnique, rapidSummary.cacheHits, numel(missingKeys));

            % Build missing targets (isolated 1-worker pool when parallel to avoid client RAM bloat!)
            if ~isempty(missingKeys)
                builtMetas = batch_sim.RapidAccel.buildMissingTargets( ...
                    projectRoot, mdl, cacheRoot, targetMap, missingKeys, ...
                    baseline, cfg, effWorkers, workerEnv, tracker);
                for k = 1:numel(missingKeys)
                    mk = missingKeys{k};
                    e = targetMap(mk);
                    if isstruct(builtMetas{k}) && isfield(builtMetas{k}, 'valid') && builtMetas{k}.valid
                        e.meta = builtMetas{k};
                        e.isCacheHit = false;
                        targetMap(mk) = e;
                        rapidSummary.builtTargets = rapidSummary.builtTargets + 1;
                    else
                        e.meta = [];
                        targetMap(mk) = e;
                    end
                end
            end

            % Attach verified target metadata to groups & validate per-run RTP parameter coverage
            newGroups = {};
            for g = 1:numel(execGroups)
                grp = execGroups{g};
                tKey = groupKeyMap{g};
                if isempty(tKey) || ~isKey(targetMap, tKey)
                    newGroups{end+1} = grp; %#ok<AGROW>
                    continue;
                end

                entry = targetMap(tKey);
                if isempty(entry.meta)
                    if cfg.rapidFallbackToNormal
                        fprintf('[rapid] WARN: Target "%s" unavailable -- falling back group G%d to Normal+FR.\n', tKey, g);
                        grp.useRapidAccel = false;
                        grp.rapidTarget   = [];
                        rapidSummary.fallbackGroups = rapidSummary.fallbackGroups + 1;
                        newGroups{end+1} = grp; %#ok<AGROW>
                        continue;
                    else
                        error('sm_car_batch_sim:RapidTargetBuildFailed', ...
                            'Failed to prepare Rapid Accelerator target "%s".', tKey);
                    end
                end

                % Partition runs in this group by RTP parameter compatibility
                compatMask = true(1, numel(grp.runs));
                incompatReasons = cell(1, numel(grp.runs));
                for rIdx = 1:numel(grp.runs)
                    [okRun, reason] = batch_sim.RapidAccel.canRunSpecUseRapid(grp.runs{rIdx}, entry.meta);
                    compatMask(rIdx) = okRun;
                    incompatReasons{rIdx} = reason;
                end

                if all(compatMask)
                    grp.useRapidAccel = true;
                    grp.rapidTarget   = entry.meta;
                    newGroups{end+1}  = grp; %#ok<AGROW>
                elseif ~cfg.rapidFallbackToNormal
                    badIdx = find(~compatMask, 1);
                    error('sm_car_batch_sim:RapidUnmappedParam', ...
                        'Run #%d (%s) cannot use Rapid Accelerator: %s', ...
                        grp.indices(badIdx), grp.runs{badIdx}.tag, incompatReasons{badIdx});
                else
                    % Split compatible runs (Rapid) from incompatible runs (Normal+FR fallback)
                    if any(compatMask)
                        gRapid = grp;
                        gRapid.indices       = grp.indices(compatMask);
                        gRapid.runs          = grp.runs(compatMask);
                        gRapid.useRapidAccel = true;
                        gRapid.rapidTarget   = entry.meta;
                        newGroups{end+1}     = gRapid; %#ok<AGROW>
                    end
                    badIdxList = find(~compatMask);
                    fprintf('[rapid] WARN: %d run(s) in group G%d require Normal+FR fallback (%s).\n', ...
                        numel(badIdxList), g, incompatReasons{badIdxList(1)});
                    gNorm = grp;
                    gNorm.indices          = grp.indices(~compatMask);
                    gNorm.runs             = grp.runs(~compatMask);
                    gNorm.allowFastRestart = numel(gNorm.indices) > 1;
                    gNorm.allowRapidAccel  = false;
                    gNorm.useRapidAccel    = false;
                    gNorm.rapidTarget      = [];
                    rapidSummary.fallbackGroups = rapidSummary.fallbackGroups + 1;
                    newGroups{end+1}       = gNorm; %#ok<AGROW>
                end
            end
            execGroups = newGroups(:);
        end

        function meta = buildTargetInCurrentProcess( ...
                projectRoot, mdl, cacheRoot, targetKey, fpStruct, sampleRunSpec, baseline, cfg, progressSink, workerLabel, stageDirOverride)
            % Builds a Rapid Accelerator master target cleanly inside the current
            % MATLAB process (called either directly in serial mode or inside an
            % isolated 1-worker parpool process).
            if nargin < 9,  progressSink = [];    end
            if nargin < 10, workerLabel  = '[RB]'; end
            if nargin < 11, stageDirOverride = ''; end

            tAll = tic;
            pidVal = batch_sim.Util.currentPid();
            % Build inside a short repo-relative staging folder (<repo>/work/.rb_<pid>),
            % falling back to %TEMP%\smr_<pid> only if the repo path is too deep for MAX_PATH.
            if ~isempty(stageDirOverride)
                stageDir = char(stageDirOverride);
            else
                stageDir = batch_sim.RapidAccel.resolveBuildStageDir(projectRoot, pidVal, 0);
            end
            targetDir = fullfile(cacheRoot, targetKey);
            lockDir   = fullfile(cacheRoot, [targetKey '.build_lock']);

            if exist(cacheRoot, 'dir') ~= 7
                mkdir(cacheRoot);
            end

            % Acquire per-target build lock so concurrent sessions never collide
            batch_sim.RapidAccel.acquireBuildLock(lockDir, pidVal);
            lockGuard = onCleanup(@() batch_sim.Util.releaseDirSafe(lockDir)); %#ok<NASGU>

            % Re-check cache after acquiring lock (another session may have just finished it)
            forceRebuild = isfield(cfg, 'rebuildRapidTarget') && logical(cfg.rebuildRapidTarget);
            [isHit, cachedMeta] = batch_sim.RapidAccel.inspectCachedTarget(cacheRoot, targetKey, mdl, forceRebuild);
            if isHit
                meta = cachedMeta;
                return;
            end

            if exist(stageDir, 'dir') == 7
                rmdir(stageDir, 's');
            end
            mkdir(stageDir);
            stageGuard = onCleanup(@() batch_sim.Util.releaseDirSafe(stageDir)); %#ok<NASGU>

            origFgc = Simulink.fileGenControl('getConfig');
            fgcGuard = onCleanup(@() batch_sim.Util.restoreFileGenControlSafe(origFgc)); %#ok<NASGU>
            Simulink.fileGenControl('set', ...
                'CacheFolder', stageDir, ...
                'CodeGenFolder', stageDir, ...
                'createDir', true);

            batch_sim.Progress.emit(progressSink, struct( ...
                'type', 'rapid_build_start', 'workerLabel', workerLabel, ...
                'targetKey', targetKey, ...
                'message', sprintf('Building Rapid Accelerator target "%s" (%s | %s | %s)...', ...
                    targetKey, fpStruct.maneuver, fpStruct.tireClass, fpStruct.controllerMode), ...
                'mem', batch_sim.BatchLog.sampleMemory()));

            % Load model and configure clean structural-only baseline state
            batch_sim.Workspace.prepareModel(mdl, cfg);
            batch_sim.Workspace.disableFastRestart(mdl);
            batch_sim.Workspace.restoreBaseline(mdl, baseline);

            buildSpec = batch_sim.RapidAccel.makeStructuralBuildSpec(sampleRunSpec);
            [cfgMode, cfgNote] = batch_sim.Maneuvers.configure(mdl, buildSpec, cfg.enableFallbackManeuvers);
            if strcmp(cfgMode, 'skipped')
                error('sm_car_batch_sim:RapidManeuverSkipped', ...
                    'Cannot build Rapid Accelerator target for skipped maneuver "%s": %s', ...
                    sampleRunSpec.maneuver, cfgNote);
            end
            defaultStopTime = char(get_param(mdl, 'StopTime'));
            useSigLog = batch_sim.Logging.isSignalLoggingEnabled(mdl);
            if useSigLog && ~isempty(cfg.logBuses)
                batch_sim.Logging.applyBusSelection(mdl, cfg.logBuses);
            end
            batch_sim.Tweaks.applyAll(mdl, buildSpec, baseline);

            % Capture numeric baseline MuScaling values from the configured model
            baseMuVals = ones(1, 8);
            muBlk = batch_sim.Tweaks.findMuScalingBlock(mdl);
            if ~isempty(muBlk)
                muNames = {'muFL_in','muFL_out','muFR_in','muFR_out','muRL_in','muRL_out','muRR_in','muRR_out'};
                for k = 1:8
                    v = str2double(get_param(muBlk, muNames{k}));
                    if ~isnan(v)
                        baseMuVals(k) = v;
                    end
                end
            end

            % Suppress high-frequency build warnings cleanly
            if cfg.suppressSimWarnings
                prevWarn = warning('off', 'all');
                warnGuard = onCleanup(@() warning(prevWarn)); %#ok<NASGU>
            end

            tBuild = tic;
            % Navigate into stageDir during codegen/build so stray sm_car.slxc / slprj
            % in projectRoot cannot trigger Simulink's CacheFolder shadowing error.
            origBuildDir = pwd;
            cd(stageDir);
            buildDirGuard = onCleanup(@() batch_sim.RapidAccel.restoreDirSafe(origBuildDir));
            Simulink.BlockDiagram.buildRapidAcceleratorTarget(mdl);
            clear buildDirGuard;
            buildWall = toc(tBuild);

            raccelDir  = fullfile(stageDir, 'slprj', 'raccel', mdl);
            rtpMatPath = fullfile(raccelDir, 'build_rtp.mat');
            if exist(rtpMatPath, 'file') ~= 2
                error('sm_car_batch_sim:RapidMissingRtp', ...
                    'Rapid Accelerator build did not produce build_rtp.mat in %s.', raccelDir);
            end
            rtpBakPath = fullfile(raccelDir, 'build_rtp_bak.mat');
            copyfile(rtpMatPath, rtpBakPath);

            % Dynamically extract & verify RTP parameter indices (muScale + tvParams)
            rtpMap = batch_sim.RapidAccel.extractRtpMap(raccelDir, mdl, baseline, baseMuVals);

            % Copy runtime-only subset (~138 MB) into clean temp target dir & atomically swap
            publishTmp = fullfile(cacheRoot, sprintf('%s.publish_%d', targetKey, round(pidVal)));
            if exist(publishTmp, 'dir') == 7
                rmdir(publishTmp, 's');
            end
            pubGuard = onCleanup(@() batch_sim.Util.releaseDirSafe(publishTmp)); %#ok<NASGU>

            runtimeBytes = batch_sim.RapidAccel.copyRuntimeSubset(stageDir, publishTmp, mdl);
            buildId = sprintf('%s_%d', char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')), round(pidVal));

            meta = struct();
            meta.valid           = true;
            meta.targetKey       = targetKey;
            meta.buildId         = buildId;
            meta.targetDir       = targetDir;
            meta.modelName       = char(mdl);
            meta.matlabRelease   = ['R' version('-release')];
            meta.arch            = computer;
            meta.builtAt         = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
            meta.buildWall_s     = round(buildWall, 2);
            meta.totalWall_s     = round(toc(tAll), 2);
            meta.runtimeSizeMB    = round(runtimeBytes / (1024^2), 2);
            meta.defaultStopTime  = defaultStopTime;
            meta.useSignalLogging = logical(useSigLog);
            meta.configMode       = cfgMode;
            meta.configNote      = cfgNote;
            meta.fingerprint     = fpStruct;
            meta.rtpMap          = rtpMap;

            batch_sim.Util.writeJsonSafe(fullfile(publishTmp, 'rapid_meta.json'), meta);

            % Atomic replacement of targetDir
            if exist(targetDir, 'dir') == 7
                rmdir(targetDir, 's');
            end
            movefile(publishTmp, targetDir);

            muStatus = 'not-mapped';
            if rtpMap.muScaling.valid
                muStatus = sprintf('mu=%d:%d', rtpMap.muScaling.valIndices(1), rtpMap.muScaling.valIndices(end));
            end
            tvCount = numel(fieldnames(rtpMap.tvParams));
            batch_sim.Progress.emit(progressSink, struct( ...
                'type', 'rapid_build_done', 'workerLabel', workerLabel, ...
                'targetKey', targetKey, 'buildWall_s', buildWall, ...
                'runtimeSizeMB', meta.runtimeSizeMB, ...
                'message', sprintf('Rapid target "%s" ready in %.1f s (%.1f MB runtime | %s | tvParams=%d)', ...
                    targetKey, buildWall, meta.runtimeSizeMB, muStatus, tvCount), ...
                'mem', batch_sim.BatchLog.sampleMemory()));
        end

        function rapidSlotDir = seedWorkerRapidSlot(baseCacheDir, mdl, rapidMeta)
            % Syncs the master Rapid Accelerator runtime subset into a short isolated
            % subfolder under the worker's exclusive cache dir (short hash avoids
            % Windows 260-char MAX_PATH and never collides with Normal-mode caches).
            tKey = char(rapidMeta.targetKey);
            tok  = regexp(tKey, '([0-9a-f]{10})$', 'tokens', 'once');
            if ~isempty(tok)
                shortSlotKey = tok{1};
            else
                shortSlotKey = batch_sim.RapidAccel.shortSha256(tKey);
            end
            rapidSlotDir = fullfile(baseCacheDir, 'r', shortSlotKey);
            stampPath    = fullfile(rapidSlotDir, 'synced_build_id.txt');
            raccelDir    = fullfile(rapidSlotDir, 'slprj', 'raccel', mdl);
            rtpBakPath   = fullfile(raccelDir, 'build_rtp_bak.mat');

            alreadySynced = false;
            if exist(stampPath, 'file') == 2 && exist(rtpBakPath, 'file') == 2 && ...
                    batch_sim.RapidAccel.hasCompiledBinary(raccelDir, mdl)
                try
                    curId = strtrim(fileread(stampPath));
                    alreadySynced = strcmp(curId, char(rapidMeta.buildId));
                catch
                    alreadySynced = false;
                end
            end

            if alreadySynced
                return;
            end

            if exist(rapidSlotDir, 'dir') == 7
                rmdir(rapidSlotDir, 's');
            end
            batch_sim.RapidAccel.copyRuntimeSubset(rapidMeta.targetDir, rapidSlotDir, mdl);

            fid = fopen(stampPath, 'w');
            if fid ~= -1
                fprintf(fid, '%s\n', char(rapidMeta.buildId));
                fclose(fid);
            end
        end

        function tweaksDesc = patchBuildRtp(rapidSlotDir, mdl, rapidMeta, runSpec)
            % Patches the worker's isolated build_rtp.mat from pristine build_rtp_bak.mat
            % for runSpec.muScale and runSpec.tvParams.
            raccelDir   = fullfile(rapidSlotDir, 'slprj', 'raccel', mdl);
            rtpBakPath  = fullfile(raccelDir, 'build_rtp_bak.mat');
            rtpLivePath = fullfile(raccelDir, 'build_rtp.mat');

            if exist(rtpBakPath, 'file') ~= 2
                error('sm_car_batch_sim:RapidMissingBackupRtp', ...
                    'Missing pristine backup RTP file: %s', rtpBakPath);
            end

            S = load(rtpBakPath, '-mat');
            rtpMap = rapidMeta.rtpMap;
            isNested = isfield(rtpMap, 'rootField') && strcmp(char(rtpMap.rootField), 'rtp.parameters');
            if isNested
                params = S.rtp.parameters;
            else
                params = S.parameters;
            end

            parts = {};

            % 1) Patch muScale across all 8 MuScalingbyPosition *_in / *_out params
            if ~isempty(runSpec.muScale)
                muVec = batch_sim.Tweaks.normalizeMuScale(runSpec.muScale);
                isMfmbody = isfield(rapidMeta, 'fingerprint') && isstruct(rapidMeta.fingerprint) && ...
                    isfield(rapidMeta.fingerprint, 'tireClass') && ...
                    strcmpi(strtrim(char(rapidMeta.fingerprint.tireClass)), 'MFMbody');
                if isfield(rtpMap, 'muScaling') && logical(rtpMap.muScaling.valid)
                    pIdx = double(rtpMap.muScaling.paramIdx);
                    vIdx = double(rtpMap.muScaling.valIndices(:)');
                    % Order matches extractRtpMap: [FL_in, FL_out, FR_in, FR_out, RL_in, RL_out, RR_in, RR_out]
                    mu8 = [muVec(1), muVec(1), muVec(2), muVec(2), muVec(3), muVec(3), muVec(4), muVec(4)];
                    params(pIdx).values(vIdx) = mu8;
                elseif ~isMfmbody
                    error('sm_car_batch_sim:RapidUnmappedParam', ...
                        'MuScalingbyPosition indices were not mapped in Rapid target "%s".', rapidMeta.targetKey);
                end

                if isMfmbody
                    parts{end+1} = sprintf('mu=%.3g (MFMbody LMUX/LMUY)', mean(muVec)); %#ok<AGROW>
                elseif all(muVec == muVec(1))
                    parts{end+1} = sprintf('mu=%.3g', muVec(1)); %#ok<AGROW>
                else
                    parts{end+1} = sprintf('mu=[%.2g,%.2g,%.2g,%.2g]', muVec); %#ok<AGROW>
                end
            end

            % 2) Patch mapped Control.TrqVec tvParams
            if isstruct(runSpec.tvParams) && ~isempty(fieldnames(runSpec.tvParams))
                tvFields = fieldnames(runSpec.tvParams);
                for k = 1:numel(tvFields)
                    fn = tvFields{k};
                    if ~isfield(rtpMap, 'tvParams') || ~isstruct(rtpMap.tvParams) || ~isfield(rtpMap.tvParams, fn)
                        error('sm_car_batch_sim:RapidUnmappedParam', ...
                            'tvParams.%s is not mapped in Rapid target "%s".', fn, rapidMeta.targetKey);
                    end
                    spec = rtpMap.tvParams.(fn);
                    newVal = double(runSpec.tvParams.(fn));
                    if isstruct(spec) && isfield(spec, 'entries')
                        entries = spec.entries;
                    else
                        entries = spec;
                    end
                    for e = 1:numel(entries)
                        ent = entries(e);
                        pIdx = double(ent.paramIdx);
                        vIdx = double(ent.valIndices(:)');
                        if numel(newVal) ~= numel(vIdx)
                            error('sm_car_batch_sim:RapidParamSizeMismatch', ...
                                'tvParams.%s size (%d) does not match compiled RTP size (%d).', ...
                                fn, numel(newVal), numel(vIdx));
                        end
                        params(pIdx).values(vIdx) = newVal(:)';
                    end
                end
                parts{end+1} = sprintf('tvParams(%s)', strjoin(tvFields, ',')); %#ok<AGROW>
            end

            if ~isempty(runSpec.stopTime)
                parts{end+1} = sprintf('stopTime=%.3gs', runSpec.stopTime); %#ok<AGROW>
            end

            % 3) Patch mapped runtime-tunable setupParams (springs, ARBs, aero, brakes, wind, vGain)
            if isfield(runSpec, 'setupParams') && isstruct(runSpec.setupParams) && ...
                    ~isempty(fieldnames(runSpec.setupParams))
                spFields = fieldnames(runSpec.setupParams);
                spMap = struct();
                if isfield(rtpMap, 'setupParams') && isstruct(rtpMap.setupParams)
                    spMap = rtpMap.setupParams;
                end
                patchedSp = {};
                for k = 1:numel(spFields)
                    fn  = spFields{k};
                    val = runSpec.setupParams.(fn);
                    if isempty(val)
                        continue;
                    end
                    if ~isfield(spMap, fn)
                        error('sm_car_batch_sim:RapidUnmappedParam', ...
                            'setupParams.%s is not mapped in Rapid target "%s".', fn, rapidMeta.targetKey);
                    end
                    spec = spMap.(fn);
                    pIdx = double(spec.paramIdx);
                    vIdx = double(spec.valIndices(:)');
                    if strcmp(fn, 'windForceN')
                        wVec = batch_sim.Tweaks.normalizeWindForce(val);
                        if numel(vIdx) ~= 3
                            error('sm_car_batch_sim:RapidParamSizeMismatch', ...
                                'setupParams.windForceN RTP size (%d) is not 3.', numel(vIdx));
                        end
                        params(pIdx).values(vIdx) = wVec;
                        if any(abs(wVec) > 0)
                            if isfield(spMap, 'windDelay')
                                params(double(spMap.windDelay.paramIdx)).values(double(spMap.windDelay.valIndices(:)')) = 0;
                            end
                            if isfield(spMap, 'windDuration')
                                params(double(spMap.windDuration.paramIdx)).values(double(spMap.windDuration.valIndices(:)')) = 10000;
                            end
                        end
                    else
                        numVal = double(val(:)');
                        if isscalar(numVal)
                            params(pIdx).values(vIdx) = repmat(numVal, 1, numel(vIdx));
                        elseif numel(numVal) == numel(vIdx)
                            params(pIdx).values(vIdx) = numVal;
                        else
                            error('sm_car_batch_sim:RapidParamSizeMismatch', ...
                                'setupParams.%s size (%d) does not match compiled RTP size (%d).', ...
                                fn, numel(numVal), numel(vIdx));
                        end
                    end
                    patchedSp{end+1} = fn; %#ok<AGROW>
                end
                if ~isempty(patchedSp)
                    parts{end+1} = sprintf('setup(%s)', strjoin(patchedSp, ','));
                end
            end

            if isNested
                S.rtp.parameters = params;
            else
                S.parameters = params;
            end
            save(rtpLivePath, '-struct', 'S', '-mat');
            tweaksDesc = strjoin(parts, '; ');
        end

        function [ok, reason] = canRunSpecUseRapid(runSpec, rapidMeta)
            ok = true;
            reason = '';
            hasMass = ~isempty(runSpec.massKg) || ~isempty(runSpec.massDeltaKg) || ~isempty(runSpec.massScale);
            if hasMass
                ok = false;
                reason = 'mass tweak requires compile-time Simscape update';
                return;
            end
            hasCustom = ~isempty(runSpec.customHook) || ~isempty(strtrim(char(runSpec.customHookExpr)));
            if hasCustom
                ok = false;
                reason = 'customHook/customHookExpr may alter compile-time parameters';
                return;
            end
            if ~isempty(runSpec.muScale)
                tireCls = '';
                if isfield(rapidMeta, 'fingerprint') && isstruct(rapidMeta.fingerprint) && ...
                        isfield(rapidMeta.fingerprint, 'tireClass')
                    tireCls = char(rapidMeta.fingerprint.tireClass);
                end
                if strcmpi(strtrim(tireCls), 'MFMbody')
                    wantKey = batch_sim.Tweaks.effectiveMfmbodyMuKey(runSpec, tireCls);
                    haveKey = '';
                    if isfield(rapidMeta.fingerprint, 'mfmbodyMuScale') && ~isempty(rapidMeta.fingerprint.mfmbodyMuScale)
                        haveKey = char(rapidMeta.fingerprint.mfmbodyMuScale);
                    end
                    if ~strcmp(wantKey, haveKey)
                        ok = false;
                        reason = sprintf('MFMbody muScale (%s) does not match compiled Rapid target (%s)', wantKey, haveKey);
                        return;
                    end
                elseif ~isfield(rapidMeta, 'rtpMap') || ~isfield(rapidMeta.rtpMap, 'muScaling') || ...
                        ~logical(rapidMeta.rtpMap.muScaling.valid)
                    ok = false;
                    reason = 'MuScalingbyPosition not present/mapped in Rapid RTP';
                    return;
                end
            end
            if isstruct(runSpec.tvParams) && ~isempty(fieldnames(runSpec.tvParams))
                tvFields = fieldnames(runSpec.tvParams);
                for k = 1:numel(tvFields)
                    fn = tvFields{k};
                    if ~isfield(rapidMeta, 'rtpMap') || ~isfield(rapidMeta.rtpMap, 'tvParams') || ...
                            ~isstruct(rapidMeta.rtpMap.tvParams) || ~isfield(rapidMeta.rtpMap.tvParams, fn)
                        ok = false;
                        reason = sprintf('tvParams.%s was inlined or unmapped in Rapid RTP', fn);
                        return;
                    end
                end
            end
            if isfield(runSpec, 'setupParams') && isstruct(runSpec.setupParams) && ...
                    ~isempty(fieldnames(runSpec.setupParams))
                spFields = fieldnames(runSpec.setupParams);
                hasSpMap = isfield(rapidMeta, 'rtpMap') && isfield(rapidMeta.rtpMap, 'setupParams') && ...
                    isstruct(rapidMeta.rtpMap.setupParams);
                for k = 1:numel(spFields)
                    fn = spFields{k};
                    if isempty(runSpec.setupParams.(fn))
                        continue;
                    end
                    if ~hasSpMap || ~isfield(rapidMeta.rtpMap.setupParams, fn)
                        ok = false;
                        reason = sprintf('setupParams.%s is not mapped in Rapid RTP', fn);
                        return;
                    end
                    if strcmp(fn, 'windForceN')
                        wVec = batch_sim.Tweaks.normalizeWindForce(runSpec.setupParams.(fn));
                        if any(abs(wVec) > 0) && (~isfield(rapidMeta.rtpMap.setupParams, 'windDelay') || ...
                                ~isfield(rapidMeta.rtpMap.setupParams, 'windDuration'))
                            ok = false;
                            reason = 'setupParams.windForceN requires windDelay/windDuration in Rapid RTP';
                            return;
                        end
                    end
                end
            end
        end

        function stageDir = resolveBuildStageDir(projectRoot, pidVal, idx)
            % Prefer a short repo-relative staging dir inside gitignored work/
            % (<repo>/work/.rb_<pid>[_<idx>]), falling back to %TEMP%\smr_* only if
            % Windows path length would threaten the 260-char MAX_PATH budget.
            if nargin < 2 || isempty(pidVal), pidVal = batch_sim.Util.currentPid(); end
            if nargin < 3 || isempty(idx),    idx = 0; end
            if idx > 0
                suffix = sprintf('%d_%d', round(pidVal), round(idx));
            else
                suffix = sprintf('%d', round(pidVal));
            end
            if nargin >= 1 && ~isempty(projectRoot)
                repoStage = fullfile(char(projectRoot), 'work', ['.rb_' suffix]);
                if ~ispc || numel(repoStage) <= 115
                    stageDir = repoStage;
                    return;
                end
            end
            stageDir = fullfile(tempdir, ['smr_' suffix]);
        end

        function newRate = saveLearnedRate(targetDir, rawSecPerSimSec)
            % Persists EMA wall-sec/sim-sec rate into rapid_meta.json so Run #1 of
            % future cached batches immediately shows Rapid ~XX% ETA.
            newRate = double(rawSecPerSimSec);
            if isempty(targetDir) || ~isfinite(newRate) || newRate <= 0
                return;
            end
            metaPath = fullfile(char(targetDir), 'rapid_meta.json');
            if exist(metaPath, 'file') ~= 2
                return;
            end
            try
                meta = batch_sim.Util.readJsonSafe(metaPath);
                if isempty(meta) || ~isstruct(meta)
                    return;
                end
                if isfield(meta, 'secPerSimSec') && isnumeric(meta.secPerSimSec) && ...
                        isscalar(meta.secPerSimSec) && isfinite(meta.secPerSimSec) && meta.secPerSimSec > 0
                    newRate = 0.5 * double(meta.secPerSimSec) + 0.5 * newRate;
                end
                prevN = 0;
                if isfield(meta, 'rateSamples') && isnumeric(meta.rateSamples) && isscalar(meta.rateSamples)
                    prevN = double(meta.rateSamples);
                end
                meta.secPerSimSec  = round(newRate, 4);
                meta.rateSamples   = prevN + 1;
                meta.rateUpdatedAt = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
                batch_sim.Util.writeJsonSafe(metaPath, meta);
            catch
            end
        end

        function nRemoved = cleanAll(projectRoot, cfg)
            % Utility to wipe all cached master Rapid Accelerator targets.
            if nargin < 2
                cfg = struct();
            end
            nRemoved = 0;
            cacheRoot = batch_sim.RapidAccel.resolveCacheRoot(projectRoot, cfg);
            if exist(cacheRoot, 'dir') ~= 7
                return;
            end
            entries = dir(cacheRoot);
            for k = 1:numel(entries)
                nm = entries(k).name;
                if ~entries(k).isdir || strcmp(nm, '.') || strcmp(nm, '..')
                    continue;
                end
                try
                    rmdir(fullfile(cacheRoot, nm), 's');
                    nRemoved = nRemoved + 1;
                catch
                end
            end
        end

        function restoreDirSafe(targetDir)
            try
                if ~isempty(targetDir) && exist(targetDir, 'dir') == 7
                    cd(targetDir);
                end
            catch
            end
        end
    end

    methods (Static, Access = private)
        function builtMetas = buildMissingTargets( ...
                projectRoot, mdl, cacheRoot, targetMap, missingKeys, ...
                baseline, cfg, effWorkers, workerEnv, tracker)
            nMiss = numel(missingKeys);
            builtMetas = cell(nMiss, 1);

            if effWorkers <= 1
                % Serial mode: client already has sm_car loaded
                for k = 1:nMiss
                    e = targetMap(missingKeys{k});
                    try
                        builtMetas{k} = batch_sim.RapidAccel.buildTargetInCurrentProcess( ...
                            projectRoot, mdl, cacheRoot, e.targetKey, e.fingerprint, ...
                            e.sampleRun, baseline, cfg, tracker, '[S1]');
                    catch ME
                        if ~cfg.rapidFallbackToNormal
                            rethrow(ME);
                        end
                        fprintf(2, '[rapid] Build failed for "%s": %s\n', e.targetKey, ME.message);
                    end
                end
                return;
            end

            % Parallel mode: isolate cold Rapid build inside a 1-worker process pool
            % (unless a pool is already active), then delete that temporary pool so
            % 100% of the ~10.9 GB build heap is returned to the OS before the
            % N-worker sweep pool launches.
            existingPool = gcp('nocreate');
            createdTempPool = false;
            if isempty(existingPool)
                tP = tic;
                fprintf('[rapid] Launching isolated 1-worker build process (protects client & sweep RAM)...\n');
                buildPool = parpool('Processes', 1);
                createdTempPool = true;
                fprintf('[rapid] Build worker ready in %.1f s.\n', toc(tP));
            else
                buildPool = existingPool;
                fprintf('[rapid] Reusing active pool for Rapid target build...\n');
            end

            if createdTempPool
                poolGuard = onCleanup(@() batch_sim.RapidAccel.deleteBuildPoolSafe(buildPool)); %#ok<NASGU>
            end

            buildQueue = parallel.pool.DataQueue;
            if ~isempty(tracker) && isa(tracker, 'batch_sim.Progress')
                afterEach(buildQueue, @(ev) tracker.handleEvent(ev));
            end

            clientPid = round(batch_sim.Util.currentPid());
            for k = 1:nMiss
                e = targetMap(missingKeys{k});
                stageDir = batch_sim.RapidAccel.resolveBuildStageDir(projectRoot, clientPid, k);
                try
                    f = parfeval(buildPool, @batch_sim.workerBuildRapidTarget, 1, ...
                        projectRoot, mdl, cacheRoot, e.targetKey, e.fingerprint, ...
                        e.sampleRun, baseline, cfg, workerEnv, buildQueue, stageDir);
                    builtMetas{k} = batch_sim.RapidAccel.waitBuildFutureWithProgress( ...
                        f, stageDir, mdl, e.targetKey, tracker);
                catch ME
                    if ~cfg.rapidFallbackToNormal
                        rethrow(ME);
                    end
                    rootMsg = batch_sim.RapidAccel.extractDeepestCause(ME);
                    fprintf(2, '[rapid] Isolated build failed for "%s": %s\n', e.targetKey, rootMsg);
                    if ~isempty(tracker) && isa(tracker, 'batch_sim.Progress')
                        tracker.handleEvent(struct( ...
                            'type', 'run_warn', 'workerLabel', '[RB]', 'index', 0, ...
                            'errorId', ME.identifier, ...
                            'message', sprintf('Rapid build failed for "%s": %s', e.targetKey, rootMsg), ...
                            'mem', batch_sim.BatchLog.sampleMemory()));
                    end
                end
            end
        end

        function meta = waitBuildFutureWithProgress(f, stageDir, mdl, targetKey, tracker)
            % Polls the isolated build worker's short staging dir from the idle
            % client to stream live codegen / MSVC OBJ / link progress to the TUI.
            raccelDir = fullfile(stageDir, 'slprj', 'raccel', char(mdl));
            tBuild = tic;
            lastEmitSec = 0;
            lastPhase = '';
            lastPct = -1;
            hasTracker = ~isempty(tracker) && isa(tracker, 'batch_sim.Progress');

            while ~strcmp(f.State, 'finished')
                pause(3.0);
                if strcmp(f.State, 'finished')
                    break;
                end
                if ~hasTracker
                    continue;
                end
                elapsed = toc(tBuild);
                [phase, msg, pct] = batch_sim.RapidAccel.inspectBuildStage(raccelDir, mdl);
                phaseChanged = ~strcmp(phase, lastPhase);
                pctJumped    = ~isnan(pct) && (lastPct < 0 || (pct - lastPct) >= 5);
                heartbeatDue = (elapsed - lastEmitSec) >= 30;
                if phaseChanged || pctJumped || heartbeatDue
                    tracker.handleEvent(struct( ...
                        'type', 'rapid_build_progress', 'workerLabel', '[RB]', ...
                        'targetKey', targetKey, 'phase', phase, 'pct', pct, ...
                        'elapsed_s', elapsed, 'message', msg));
                    lastEmitSec = elapsed;
                    lastPhase   = phase;
                    if ~isnan(pct), lastPct = pct; end
                end
            end
            meta = fetchOutputs(f);
        end

        function [phase, msg, pct] = inspectBuildStage(raccelDir, mdl)
            pct = NaN;
            if exist(raccelDir, 'dir') ~= 7
                phase = 'init';
                msg   = 'Model update & Simscape network compile...';
                return;
            end
            if batch_sim.RapidAccel.hasCompiledBinary(raccelDir, mdl) || ...
                    exist(fullfile(raccelDir, 'build_rtp.mat'), 'file') == 2
                phase = 'link';
                msg   = 'Linking binary & extracting RTP map...';
                pct   = 98;
                return;
            end
            nC   = numel(dir(fullfile(raccelDir, '*.c')));
            nObj = numel(dir(fullfile(raccelDir, '*.obj'))) + numel(dir(fullfile(raccelDir, '*.o')));
            if nObj > 0 && nC > 0
                phase = 'compile';
                pct   = min(95, round(100 * nObj / nC));
                msg   = sprintf('Compiling C -> OBJ: %d/%d', nObj, nC);
            elseif nC > 0
                phase = 'codegen';
                msg   = sprintf('Generating C code (%d .c files)...', nC);
            else
                phase = 'init';
                msg   = 'Model update & Simscape network compile...';
            end
        end

        function deleteBuildPoolSafe(pool)
            try
                if ~isempty(pool) && isvalid(pool)
                    fprintf('[rapid] Shutting down isolated build worker to free ~10 GB build RAM...\n');
                    delete(pool);
                end
            catch
            end
        end

        function [isHit, meta] = inspectCachedTarget(cacheRoot, targetKey, mdl, forceRebuild)
            isHit = false;
            meta  = [];
            if forceRebuild
                return;
            end
            targetDir = fullfile(cacheRoot, targetKey);
            metaPath  = fullfile(targetDir, 'rapid_meta.json');
            raccelDir = fullfile(targetDir, 'slprj', 'raccel', mdl);
            if exist(targetDir, 'dir') ~= 7 || exist(metaPath, 'file') ~= 2
                return;
            end
            if exist(fullfile(raccelDir, 'build_rtp_bak.mat'), 'file') ~= 2
                return;
            end
            if ~batch_sim.RapidAccel.hasCompiledBinary(raccelDir, mdl)
                return;
            end
            m = batch_sim.Util.readJsonSafe(metaPath);
            if isempty(m) || ~isfield(m, 'valid') || ~logical(m.valid)
                return;
            end
            if ~isfield(m, 'matlabRelease') || ~strcmpi(char(m.matlabRelease), ['R' version('-release')])
                return;
            end
            if ~isfield(m, 'arch') || ~strcmpi(char(m.arch), computer)
                return;
            end
            m.targetDir = targetDir;
            meta  = m;
            isHit = true;
        end

        function tf = hasCompiledBinary(raccelDir, mdl)
            candidates = { ...
                fullfile(raccelDir, [char(mdl) '.dll']), ...
                fullfile(raccelDir, [char(mdl) '.exe']), ...
                fullfile(raccelDir, [char(mdl) '.so']), ...
                fullfile(raccelDir, char(mdl))};
            tf = false;
            for k = 1:numel(candidates)
                if exist(candidates{k}, 'file') == 2
                    tf = true;
                    return;
                end
            end
        end

        function [tKey, fp] = computeTargetKey(mdl, sampleRunSpec, baseline, cfg, compShort, slxFingerprint)
            manName  = batch_sim.Maneuvers.canonicalize(sampleRunSpec.maneuver);
            mKey     = lower(strtrim(manName));
            tireCls  = batch_sim.Maneuvers.resolveTireClass(mKey, sampleRunSpec.tireClass);
            if isempty(tireCls), tireCls = 'default'; end
            ctrlMode = batch_sim.Tweaks.resolveTargetController(sampleRunSpec);
            if isempty(ctrlMode)
                if isfield(baseline, 'popup_control') && ~isempty(baseline.popup_control)
                    ctrlMode = char(baseline.popup_control);
                else
                    ctrlMode = 'Default';
                end
            end

            vehCfg = '';
            vehMass = NaN;
            try vehCfg = char(baseline.Vehicle.config); catch, end
            try vehMass = double(baseline.Vehicle.Chassis.Body.m.Value); catch, end

            fp = struct();
            fp.modelName               = char(mdl);
            fp.maneuver                = manName;
            fp.tireClass               = tireCls;
            fp.controllerMode          = ctrlMode;
            fp.targetSpeedKph          = sampleRunSpec.targetSpeedKph;
            fp.rampSteerArgs           = sampleRunSpec.rampSteerArgs;
            fp.enableFallbackManeuvers = logical(cfg.enableFallbackManeuvers);
            fp.disableSimscapeLog      = logical(cfg.disableSimscapeLog);
            fp.vehicleConfig           = vehCfg;
            fp.vehicleMass             = vehMass;
            fp.matlabRelease           = ['R' version('-release')];
            fp.arch                    = computer;
            fp.compiler                = char(compShort);
            fp.slxFingerprint          = slxFingerprint;
            fp.schemaVersion           = 1;
            mfMuKey = batch_sim.Tweaks.effectiveMfmbodyMuKey(sampleRunSpec, tireCls);
            if ~isempty(mfMuKey)
                % Only attached for non-unit MFMbody muScale so existing baseline target hashes stay intact
                fp.mfmbodyMuScale = mfMuKey;
            end

            shortHash = batch_sim.RapidAccel.shortSha256(jsonencode(fp));
            manSlug   = batch_sim.Util.slug(manName, 'x');
            tireSlug  = batch_sim.Util.slug(tireCls, 'x');
            ctrlSlug  = batch_sim.Util.slug(ctrlMode, 'x');
            tKey      = sprintf('%s_%s_%s_%s', manSlug, tireSlug, ctrlSlug, shortHash);
        end

        function fpStr = computeModelFingerprint(projectRoot, mdl)
            % Note: exist(path, 'file') returns 4 for .slx Simulink models, so use isfile().
            slxPath = fullfile(projectRoot, [char(mdl) '.slx']);
            if ~isfile(slxPath)
                slxPath = which([char(mdl) '.slx']);
            end
            if isempty(slxPath) || ~isfile(slxPath)
                fpStr = 'missing';
                return;
            end
            d = dir(slxPath);
            fpStr = sprintf('%d_%.6f', d(1).bytes, d(1).datenum);
            try
                if usejava('jvm') && d(1).bytes < 50 * 1024 * 1024
                    md = java.security.MessageDigest.getInstance('SHA-256');
                    jPath = java.io.File(slxPath).toPath();
                    bytes = java.nio.file.Files.readAllBytes(jPath);
                    digest = typecast(md.digest(bytes), 'uint8');
                    fpStr = lower(reshape(dec2hex(digest, 2).', 1, []));
                    fpStr = fpStr(1:16);
                end
            catch
            end
        end

        function buildSpec = makeStructuralBuildSpec(runSpec)
            % Keep structural attributes; clear tunable per-run tweaks so
            % build_rtp_bak.mat always captures pure baseline parameter values.
            % Exception: non-unit MFMbody muScale is compile-time (.tir LMUX/LMUY).
            buildSpec = runSpec;
            buildSpec.tag            = 'rapid_master_build';
            manKey  = lower(strtrim(batch_sim.Maneuvers.canonicalize(runSpec.maneuver)));
            tireCls = batch_sim.Maneuvers.resolveTireClass(manKey, runSpec.tireClass);
            if isempty(batch_sim.Tweaks.effectiveMfmbodyMuKey(runSpec, tireCls))
                buildSpec.muScale = [];
            end
            buildSpec.tvParams       = struct();
            buildSpec.setupParams    = struct();
            buildSpec.stopTime       = [];
            buildSpec.customHook     = [];
            buildSpec.customHookExpr = '';
        end

        function rtpMap = extractRtpMap(raccelDir, mdl, baseline, baseMuVals)
            rtpMap = struct();
            rtpMap.rootField      = 'parameters';
            rtpMap.nParsedEntries = 0;
            rtpMap.muScaling      = struct('valid', false, 'paramIdx', 0, 'valIndices', [], 'baselineVals', baseMuVals);
            rtpMap.tvParams       = struct();

            rtpBakPath = fullfile(raccelDir, 'build_rtp_bak.mat');
            S = load(rtpBakPath, '-mat');
            if isfield(S, 'parameters')
                params = S.parameters;
                rtpMap.rootField = 'parameters';
            elseif isfield(S, 'rtp') && isfield(S.rtp, 'parameters')
                params = S.rtp.parameters;
                rtpMap.rootField = 'rtp.parameters';
            else
                return;
            end

            tdmPath = fullfile(raccelDir, [char(mdl) '_targ_data_map.m']);
            entries = batch_sim.RapidAccel.parseTargDataMap(tdmPath, params);
            rtpMap.nParsedEntries = numel(entries);
            if isempty(entries)
                return;
            end

            % 1) Map all 8 MuScalingbyPosition parameters (in exact order)
            muSuffixes = { ...
                'MuScalingbyPosition_muFL_in',  ...
                'MuScalingbyPosition_muFL_out', ...
                'MuScalingbyPosition_muFR_in',  ...
                'MuScalingbyPosition_muFR_out', ...
                'MuScalingbyPosition_muRL_in',  ...
                'MuScalingbyPosition_muRL_out', ...
                'MuScalingbyPosition_muRR_in',  ...
                'MuScalingbyPosition_muRR_out'};

            muSecIdx = zeros(1, 8);
            muOffsets = zeros(1, 8);
            allFound = true;
            for k = 1:8
                suf = muSuffixes{k};
                hit = find(endsWith({entries.name}, suf) & ...
                    (strcmp({entries.name}, suf) | endsWith({entries.name}, ['.' suf]) | endsWith({entries.name}, ['_' suf])), 1);
                if isempty(hit)
                    allFound = false;
                    break;
                end
                muSecIdx(k)  = entries(hit).sectionIdx;
                muOffsets(k) = entries(hit).offset1;
            end

            if allFound && all(muSecIdx == muSecIdx(1))
                pIdx = batch_sim.RapidAccel.resolveParamSection(params, muSecIdx(1), muOffsets, baseMuVals);
                if pIdx > 0
                    rtpMap.muScaling.valid        = true;
                    rtpMap.muScaling.paramIdx     = pIdx;
                    rtpMap.muScaling.valIndices   = muOffsets;
                    rtpMap.muScaling.baselineVals = double(params(pIdx).values(muOffsets));
                end
            end

            % 2) Map numeric scalar/vector fields of baseline.Control.TrqVec
            if isfield(baseline, 'Control') && isfield(baseline.Control, 'TrqVec') && ...
                    isstruct(baseline.Control.TrqVec)
                tvBase = baseline.Control.TrqVec;
                tvFns  = fieldnames(tvBase);
                entryNames = {entries.name};
                for k = 1:numel(tvFns)
                    fn = tvFns{k};
                    val = tvBase.(fn);
                    if ~isnumeric(val) || isempty(val) || isstruct(val)
                        continue;
                    end
                    valVec = double(val(:)');
                    % Exact token suffix match: rtP.<Block>_<fn> or rtP.<fn>
                    hits = find(strcmp(entryNames, fn) | endsWith(entryNames, ['_' fn]));
                    matched = struct('paramIdx', {}, 'valIndices', {}, 'rtPName', {});
                    for h = reshape(hits, 1, [])
                        ent = entries(h);
                        idxVec = ent.offset1 : (ent.offset1 + numel(valVec) - 1);
                        if ~isnan(ent.elemLen) && ent.elemLen ~= numel(valVec)
                            continue;
                        end
                        pIdx = batch_sim.RapidAccel.resolveParamSection(params, ent.sectionIdx, idxVec, valVec);
                        if pIdx > 0
                            matched(end+1) = struct( ...
                                'paramIdx',   pIdx, ...
                                'valIndices', idxVec, ...
                                'rtPName',    ent.name); %#ok<AGROW>
                        end
                    end
                    if ~isempty(matched)
                        rtpMap.tvParams.(fn) = struct('entries', matched, 'baselineVal', valVec);
                    end
                end
            end

            % 3) Map runtime-tunable setupParams (springs, ARBs, aero, brakes, wind, vGain)
            rtpMap.setupParams = batch_sim.RapidAccel.extractSetupRtpMap(raccelDir, mdl, params, entries, baseline);
        end

        function meta = ensureSetupRtpMapped(meta, mdl, baseline)
            % Lazily populates rtpMap.setupParams on pre-existing cached Rapid targets
            % (zero rebuild!) by reading their saved build_rtp_bak.mat + targ_data_map + xml.
            if ~isstruct(meta) || ~isfield(meta, 'rtpMap') || ~isstruct(meta.rtpMap)
                return;
            end
            if isfield(meta.rtpMap, 'setupParams') && isstruct(meta.rtpMap.setupParams) && ...
                    ~isempty(fieldnames(meta.rtpMap.setupParams))
                return;
            end
            if ~isfield(meta, 'targetDir') || isempty(meta.targetDir)
                return;
            end
            raccelDir  = fullfile(meta.targetDir, 'slprj', 'raccel', char(mdl));
            rtpBakPath = fullfile(raccelDir, 'build_rtp_bak.mat');
            if exist(rtpBakPath, 'file') ~= 2
                return;
            end
            S = load(rtpBakPath, '-mat');
            if isfield(S, 'parameters')
                params = S.parameters;
            elseif isfield(S, 'rtp') && isfield(S.rtp, 'parameters')
                params = S.rtp.parameters;
            else
                return;
            end
            tdmPath = fullfile(raccelDir, [char(mdl) '_targ_data_map.m']);
            entries = batch_sim.RapidAccel.parseTargDataMap(tdmPath, params);
            spMap   = batch_sim.RapidAccel.extractSetupRtpMap(raccelDir, mdl, params, entries, baseline);
            meta.rtpMap.setupParams = spMap;
            metaPath = fullfile(meta.targetDir, 'rapid_meta.json');
            try
                batch_sim.Util.writeJsonSafe(metaPath, meta);
            catch
            end
        end

        function spMap = extractSetupRtpMap(raccelDir, mdl, params, entries, baseline)
            spMap = struct();
            entryNames = {};
            if ~isempty(entries)
                entryNames = {entries.name};
            end

            % Helper: resolve a unique rtP name from targ_data_map + baseline cross-check
            function mapNamed(fieldName, rtpSuffix, expectedVal, checkTol)
                if isempty(entryNames)
                    return;
                end
                hit = find(strcmp(entryNames, rtpSuffix) | endsWith(entryNames, ['_' rtpSuffix]) | ...
                    endsWith(entryNames, ['.' rtpSuffix]), 1);
                if isempty(hit)
                    return;
                end
                ent = entries(hit);
                nEl = numel(expectedVal);
                idxVec = ent.offset1 : (ent.offset1 + nEl - 1);
                if ~isnan(ent.elemLen) && ent.elemLen ~= nEl
                    return;
                end
                if checkTol
                    pIdx = batch_sim.RapidAccel.resolveParamSection(params, ent.sectionIdx, idxVec, expectedVal);
                else
                    pIdx = 0;
                    if ent.sectionIdx >= 1 && ent.sectionIdx <= numel(params) && ...
                            isnumeric(params(ent.sectionIdx).values) && numel(params(ent.sectionIdx).values) >= max(idxVec)
                        pIdx = ent.sectionIdx;
                    end
                end
                if pIdx > 0
                    spMap.(fieldName) = struct( ...
                        'paramIdx',    pIdx, ...
                        'valIndices',  idxVec, ...
                        'baselineVal', double(params(pIdx).values(idxVec)));
                end
            end

            % A) Unique named rtP entries (ARBs, Aero, Brakes, Wind)
            hasVeh = isstruct(baseline) && isfield(baseline, 'Vehicle') && isstruct(baseline.Vehicle);
            if hasVeh
                V = baseline.Vehicle;
                try mapNamed('arbK_F',        'DroplinkRod_k',                        double(V.Chassis.SuspA1.AntiRollBar.k.Value),  true); catch, end
                try mapNamed('arbK_R',        'DroplinkRodRear_k',                    double(V.Chassis.SuspA2.AntiRollBar.k.Value),  true); catch, end
                try mapNamed('aeroCL',        'Aero_CL',                              double(V.Chassis.Aero.CL.Value),                 true); catch, end
                try mapNamed('aeroCD',        'Aero_CD',                              double(V.Chassis.Aero.CD.Value),                 true); catch, end
                try mapNamed('airDensity',    'Aero_rho',                             double(V.Chassis.Aero.rho_air.Value),            true); catch, end
                try mapNamed('brakeMaxBar_F', 'PedalAbstractDiscDisc_brk_max_p_a1',   double(V.Brakes.Axle1.Caliper.pMax.Value),       true); catch, end
                try mapNamed('brakeMaxBar_R', 'PedalAbstractDiscDisc_brk_max_p_a2',   double(V.Brakes.Axle2.Caliper.pMax.Value),       true); catch, end
            end
            mapNamed('windForceN',   'InputfWindCar_fWind', [0 0 0], false);
            mapNamed('windDelay',    'InputfWindCar_dWind', 30000,   false);
            mapNamed('windDuration', 'InputfWindCar_tWind', 10,      false);

            % B) Block-path resolved entries from <mdl>_rtp_registry.xml (Springs L1/R1/L2/R2 + vGain)
            xmlPath = fullfile(raccelDir, [char(mdl) '_rtp_registry.xml']);
            xmlEntries = batch_sim.RapidAccel.parseRtpRegistryXml(xmlPath);
            if isempty(xmlEntries)
                return;
            end

            function mapByBlockPaths(fieldName, pathSuffixes, paramName, expectedVal, checkVal)
                pIdxs = [];
                vIdxs = [];
                for s = 1:numel(pathSuffixes)
                    suf = pathSuffixes{s};
                    foundIdx = 0;
                    for j = 1:numel(xmlEntries)
                        if strcmp(xmlEntries(j).name, paramName) && endsWith(xmlEntries(j).blockPath, suf)
                            foundIdx = j;
                            break;
                        end
                    end
                    if foundIdx == 0
                        return;
                    end
                    xe = xmlEntries(foundIdx);
                    pIdxs(end+1) = xe.paramIdx; %#ok<AGROW>
                    vIdxs = [vIdxs, xe.valIndices]; %#ok<AGROW>
                end
                if isempty(pIdxs) || any(pIdxs ~= pIdxs(1))
                    return;
                end
                pIdx = pIdxs(1);
                if pIdx < 1 || pIdx > numel(params) || ~isnumeric(params(pIdx).values) || ...
                        numel(params(pIdx).values) < max(vIdxs)
                    return;
                end
                actual = double(params(pIdx).values(vIdxs));
                if checkVal
                    expVec = repmat(double(expectedVal), 1, numel(vIdxs));
                    tol = 1e-5 * max(1, max(abs(expVec)));
                    if any(abs(actual(:)' - expVec(:)') > tol)
                        return;
                    end
                end
                spMap.(fieldName) = struct( ...
                    'paramIdx',    pIdx, ...
                    'valIndices',  vIdxs, ...
                    'baselineVal', actual);
            end

            if hasVeh
                V = baseline.Vehicle;
                try
                    mapByBlockPaths('springK_F', ...
                        {'Spring/Independent/Spring L1/Linear', 'Spring/Independent/Spring R1/Linear'}, ...
                        'spr_k', double(V.Chassis.Spring.Axle1.K.Value), true);
                catch
                end
                try
                    mapByBlockPaths('springK_R', ...
                        {'Spring/Independent/Spring L2/Linear', 'Spring/Independent/Spring R2/Linear'}, ...
                        'spr_k', double(V.Chassis.Spring.Axle2.K.Value), true);
                catch
                end
                try
                    mapByBlockPaths('springPreload_F', ...
                        {'Spring/Independent/Spring L1/Linear', 'Spring/Independent/Spring R1/Linear'}, ...
                        'spr_def0', double(V.Chassis.Spring.Axle1.xPreload.Value), true);
                catch
                end
                try
                    mapByBlockPaths('springPreload_R', ...
                        {'Spring/Independent/Spring L2/Linear', 'Spring/Independent/Spring R2/Linear'}, ...
                        'spr_def0', double(V.Chassis.Spring.Axle2.xPreload.Value), true);
                catch
                end
            end
            mapByBlockPaths('vGain', {'Driver/Closed Loop/Maneuver/Target Speed Gain'}, 'Value', NaN, false);
        end

        function xmlEntries = parseRtpRegistryXml(xmlPath)
            % Lightweight pure-MATLAB parser for Simulink <mdl>_rtp_registry.xml
            % returning exact (blockPath, name, paramIdx, valIndices) for BlockParameterId nodes.
            xmlEntries = struct('blockPath', {}, 'name', {}, 'paramIdx', {}, 'valIndices', {});
            if exist(xmlPath, 'file') ~= 2
                return;
            end
            txt = fileread(xmlPath);

            % 1) Map Parameter uuid -> (paramIdx, valIndices) from RtpLocation blocks
            locTokens = regexp(txt, ...
                '<slsa\.mm\.param\.rtp\.RtpLocation[^>]*>(.*?)</slsa\.mm\.param\.rtp\.RtpLocation>', 'tokens');
            locMap = containers.Map('KeyType', 'char', 'ValueType', 'any');
            for k = 1:numel(locTokens)
                blk = locTokens{k}{1};
                pu  = regexp(blk, '<parameter[^>]*uuid="([^"]+)"', 'tokens', 'once');
                seg = regexp(blk, '<segmentIndex>(\d+)</segmentIndex>', 'tokens', 'once');
                vis = regexp(blk, '<valueIndices>(\d+)</valueIndices>', 'tokens');
                if ~isempty(pu) && ~isempty(seg) && ~isempty(vis)
                    v0 = str2double(vis{1}{1});
                    v1 = str2double(vis{end}{1});
                    locMap(pu{1}) = struct( ...
                        'paramIdx',   str2double(seg{1}) + 1, ...
                        'valIndices', (v0 + 1) : (v1 + 1));
                end
            end

            % 2) Map BlockParameterId uuid -> Parameter uuid from Parameter blocks
            parTokens = regexp(txt, ...
                '<slsa\.mm\.param\.rtp\.Parameter[^>]*uuid="([^"]+)"[^>]*>(.*?)</slsa\.mm\.param\.rtp\.Parameter>', 'tokens');
            idToParam = containers.Map('KeyType', 'char', 'ValueType', 'char');
            for k = 1:numel(parTokens)
                pu  = parTokens{k}{1};
                blk = parTokens{k}{2};
                idu = regexp(blk, '<id[^>]*type="slsa\.mm\.param\.rtp\.BlockParameterId"[^>]*uuid="([^"]+)"', 'tokens', 'once');
                if ~isempty(idu)
                    idToParam(idu{1}) = pu;
                end
            end

            % 3) Collect BlockParameterId blocks
            bpTokens = regexp(txt, ...
                '<slsa\.mm\.param\.rtp\.BlockParameterId[^>]*uuid="([^"]+)"[^>]*>(.*?)</slsa\.mm\.param\.rtp\.BlockParameterId>', 'tokens');
            for k = 1:numel(bpTokens)
                idu = bpTokens{k}{1};
                if ~isKey(idToParam, idu)
                    continue;
                end
                pu = idToParam(idu);
                if ~isKey(locMap, pu)
                    continue;
                end
                blk = bpTokens{k}{2};
                bp  = regexp(blk, '<blockPath>(.*?)</blockPath>', 'tokens', 'once');
                nm  = regexp(blk, '<name>(.*?)</name>', 'tokens', 'once');
                if isempty(bp) || isempty(nm)
                    continue;
                end
                loc = locMap(pu);
                xmlEntries(end+1) = struct( ...
                    'blockPath',  bp{1}, ...
                    'name',       nm{1}, ...
                    'paramIdx',   loc.paramIdx, ...
                    'valIndices', loc.valIndices); %#ok<AGROW>
            end
        end

        function entries = parseTargDataMap(tdmPath, params)
            % Parses the paramMap section of <mdl>_targ_data_map.m cleanly.
            entries = struct('name', {}, 'sectionIdx', {}, 'offset1', {}, 'elemLen', {});
            if exist(tdmPath, 'file') ~= 2
                return;
            end
            txt = fileread(tdmPath);
            lines = regexp(txt, '\r\n|\n|\r', 'split');

            inParamMap = false;
            curEntries = struct('name', {}, 'offset0', {});
            pendingName = '';

            for i = 1:numel(lines)
                ln = strtrim(lines{i});
                if isempty(ln)
                    continue;
                end
                if ~inParamMap
                    if contains(ln, 'Create paramMap') || startsWith(ln, 'paramMap.nSections')
                        inParamMap = true;
                    end
                    continue;
                end
                if startsWith(ln, 'targMap.paramMap')
                    break;
                end

                % Comment line naming the parameter: ;% rtP.<ParamName>
                if startsWith(ln, ';%')
                    tok = regexp(ln, 'rtP\.([A-Za-z0-9_\.]+)', 'tokens', 'once');
                    if ~isempty(tok)
                        pendingName = tok{1};
                    end
                    continue;
                end

                % Offset line: section.data(k).dtTransOffset = <N>;
                if contains(ln, '.dtTransOffset')
                    tok = regexp(ln, '\.dtTransOffset\s*=\s*(\d+)', 'tokens', 'once');
                    if ~isempty(tok) && ~isempty(pendingName)
                        curEntries(end+1) = struct('name', pendingName, 'offset0', str2double(tok{1})); %#ok<AGROW>
                        pendingName = '';
                    end
                    continue;
                end

                % End of section: paramMap.sections(S) = section;
                if startsWith(ln, 'paramMap.sections(')
                    tok = regexp(ln, '^paramMap\.sections\((\d+)\)\s*=\s*section', 'tokens', 'once');
                    if ~isempty(tok) && ~isempty(curEntries)
                        secIdx = str2double(tok{1});
                        nCur = numel(curEntries);
                        secTotalLen = NaN;
                        if secIdx >= 1 && secIdx <= numel(params) && isnumeric(params(secIdx).values)
                            secTotalLen = numel(params(secIdx).values);
                        end
                        for c = 1:nCur
                            off0 = curEntries(c).offset0;
                            if c < nCur
                                eLen = curEntries(c+1).offset0 - off0;
                            elseif ~isnan(secTotalLen)
                                eLen = secTotalLen - off0;
                            else
                                eLen = NaN;
                            end
                            entries(end+1) = struct( ...
                                'name',       curEntries(c).name, ...
                                'sectionIdx', secIdx, ...
                                'offset1',    off0 + 1, ...
                                'elemLen',    eLen); %#ok<AGROW>
                        end
                    end
                    curEntries = struct('name', {}, 'offset0', {});
                    pendingName = '';
                end
            end
        end

        function pIdx = resolveParamSection(params, hintSecIdx, valIndices, expectedVals)
            % Verifies hintSecIdx against build_rtp.mat values; searches other
            % numeric sections if needed.
            pIdx = 0;
            maxIdx = max(valIndices);
            if hintSecIdx < 1 || hintSecIdx > numel(params)
                candOrder = 1:numel(params);
            else
                others = setdiff(1:numel(params), hintSecIdx);
                candOrder = [hintSecIdx, others];
            end

            for p = candOrder
                vals = params(p).values;
                if ~isnumeric(vals) || numel(vals) < maxIdx
                    continue;
                end
                actual = double(vals(valIndices));
                tol = 1e-6 * max(1, max(abs(expectedVals)));
                if all(abs(actual(:)' - expectedVals(:)') <= tol)
                    pIdx = p;
                    return;
                end
            end
        end

        function totalBytes = copyRuntimeSubset(srcRoot, dstRoot, mdl)
            % Copies only runtime files needed for RapidAcceleratorUpToDateCheck='off'
            % (~138 MB for sm_car: skips .c, .h, .obj, .o, .rsp, .mk, .bat, tlc/).
            totalBytes = 0;
            srcRaccel = fullfile(srcRoot, 'slprj', 'raccel', mdl);
            dstRaccel = fullfile(dstRoot, 'slprj', 'raccel', mdl);
            if exist(dstRaccel, 'dir') ~= 7
                mkdir(dstRaccel);
            end

            slxcName = [char(mdl) '.slxc'];
            srcSlxc  = fullfile(srcRoot, slxcName);
            if exist(srcSlxc, 'file') == 2
                copyfile(srcSlxc, fullfile(dstRoot, slxcName));
                d0 = dir(srcSlxc);
                totalBytes = totalBytes + d0(1).bytes;
            end

            skipExts = {'.c', '.h', '.obj', '.o', '.rsp', '.mk', '.bat', '.pdb', '.ilk'};
            items = dir(srcRaccel);
            for k = 1:numel(items)
                nm = items(k).name;
                if strcmp(nm, '.') || strcmp(nm, '..')
                    continue;
                end
                srcPath = fullfile(srcRaccel, nm);
                dstPath = fullfile(dstRaccel, nm);
                if items(k).isdir
                    if any(strcmpi(nm, {'tlc', 'html'}))
                        continue;
                    end
                    copyfile(srcPath, dstPath);
                else
                    [~, ~, ext] = fileparts(nm);
                    if any(strcmpi(ext, skipExts))
                        continue;
                    end
                    copyfile(srcPath, dstPath);
                    totalBytes = totalBytes + items(k).bytes;
                end
            end
        end

        function acquireBuildLock(lockDir, pidVal)
            thisHost = batch_sim.Util.currentHost();
            tWait = tic;
            while true
                [ok, ~] = batch_sim.Util.tryAcquireDirLock(lockDir, pidVal, thisHost);
                if ok
                    return;
                end
                if toc(tWait) > 3600
                    error('sm_car_batch_sim:RapidBuildLockTimeout', ...
                        'Timed out waiting for Rapid Accelerator build lock: %s', lockDir);
                end
                pause(2.0);
            end
        end

        function cleanupStaleStaging(cacheRoot, projectRoot)
            if nargin < 2
                projectRoot = '';
            end
            entries = dir(cacheRoot);
            for k = 1:numel(entries)
                if ~entries(k).isdir
                    continue;
                end
                nm = entries(k).name;
                tok = regexp(nm, '\.(?:building|publish)_(\d+)$', 'tokens', 'once');
                if ~isempty(tok)
                    pidNum = str2double(tok{1});
                    if ~batch_sim.WorkerCache.isPidAlive(pidNum)
                        batch_sim.Util.releaseDirSafe(fullfile(cacheRoot, nm));
                    end
                end
            end
            % Prune orphaned dead-PID staging dirs in <repo>/work/.rb_* and %TEMP%\smr_*
            batch_sim.RapidAccel.pruneDeadStagingInDir(tempdir, 'smr_*', '^smr_(\d+)(?:_\d+)?$');
            if ~isempty(projectRoot)
                workDir = fullfile(char(projectRoot), 'work');
                batch_sim.RapidAccel.pruneDeadStagingInDir(workDir, '.rb_*', '^\.rb_(\d+)(?:_\d+)?$');
            end
        end

        function pruneDeadStagingInDir(parentDir, globPat, regexPat)
            if isempty(parentDir) || exist(parentDir, 'dir') ~= 7
                return;
            end
            tmpEntries = dir(fullfile(parentDir, globPat));
            for k = 1:numel(tmpEntries)
                if ~tmpEntries(k).isdir
                    continue;
                end
                tok = regexp(tmpEntries(k).name, regexPat, 'tokens', 'once');
                if ~isempty(tok)
                    pidNum = str2double(tok{1});
                    if ~batch_sim.WorkerCache.isPidAlive(pidNum)
                        batch_sim.Util.releaseDirSafe(fullfile(parentDir, tmpEntries(k).name));
                    end
                end
            end
        end

        function msg = extractDeepestCause(ME)
            % Walks nested ME.cause chains so parfeval/Simulink wrappers surface the leaf root cause.
            cur = ME;
            depth = 0;
            while ~isempty(cur.cause) && depth < 8
                nextCause = cur.cause{1};
                if isempty(nextCause)
                    break;
                end
                cur = nextCause;
                depth = depth + 1;
            end
            msg = strtrim(regexprep(char(cur.message), '\s+', ' '));
        end

        function hex10 = shortSha256(strIn)
            try
                if usejava('jvm')
                    md = java.security.MessageDigest.getInstance('SHA-256');
                    digest = typecast(md.digest(uint8(char(strIn))), 'uint8');
                    hexFull = lower(reshape(dec2hex(digest, 2).', 1, []));
                    hex10 = hexFull(1:10);
                    return;
                end
            catch
            end
            % Pure-MATLAB FNV-1a 64-bit fallback if JVM unavailable
            b = double(uint8(char(strIn)));
            h = uint64(14695981039346656037);
            for k = 1:numel(b)
                h = bitxor(h, uint64(b(k)));
                h = uint64(mod(double(h) * 1099511628211, 2^52));
            end
            hex10 = lower(sprintf('%010x', bitand(h, uint64(hex2dec('ffffffffff')))));
        end

    end
end

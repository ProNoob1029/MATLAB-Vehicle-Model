classdef ResourceGate < handle
%BATCH_SIM.RESOURCEGATE Cross-worker RAM staggering, commit headroom & compile gate.
%   Protects 16 GB machines during parallel sm_car batches by:
%     1) Serializing parallel worker load_system('sm_car') calls via an atomic
%        PID-validated directory lock (work/.batch_locks/load_gate.lock) by default
%        (or explicit fixed delay when numeric cfg.staggerLoadSec > 0 is set), so
%        transient XML/Simscape allocations never stack at startup.
%     2) Checking Windows commitFree (or Linux MemAvailable) against
%        cfg.minFreeCommitGB before heavy load/compile steps, pausing briefly
%        (bounded timeout) if headroom is temporarily tight.
%     3) Serializing cold Normal/FastRestart model compilations across workers
%        via an atomic PID-validated directory lock (work/.batch_locks/compile_gate)
%        that automatically releases inside Simulink's StartFcn (immediately after
%        compilation ends, before time-stepping begins) and via onCleanup on error.

    properties (SetAccess = private)
        LockDir    char          = ''
        OwnerPid   (1,1) double  = 0
        OwnerHost  char          = ''
        Acquired   (1,1) logical = false
        Released   (1,1) logical = false
    end

    methods
        function delete(obj)
            obj.release();
        end

        function release(obj)
            if ~obj.Acquired || obj.Released || isempty(obj.LockDir)
                return;
            end
            obj.Released = true;
            batch_sim.ResourceGate.releaseLockByOwner(obj.LockDir, obj.OwnerPid, obj.OwnerHost);
        end
    end

    methods (Static)
        function prepareClient(projectRoot)
            % Clear any stale dead-PID gate locks (load_gate*.lock, compile_gate*.lock).
            locksRoot = batch_sim.ResourceGate.locksRootDir(projectRoot);
            if exist(locksRoot, 'dir') ~= 7
                return;
            end
            thisHost = batch_sim.Util.currentHost();
            entries = dir(fullfile(locksRoot, '*_gate*.lock'));
            for k = 1:numel(entries)
                if ~entries(k).isdir
                    continue;
                end
                lockDir = fullfile(locksRoot, entries(k).name);
                batch_sim.Util.inspectAndCleanStaleLock(lockDir, thisHost);
            end
        end

        function policy = evaluateRamPolicy(cfg, effWorkers, execGroups, memSample)
            % Dynamically calculates safe concurrent slot count K (1..effWorkers) for
            % model loads and cold Normal/FR compiles based on live machine RAM and
            % maneuver profile (CRG vs flat). Enables partial concurrency (e.g. 4 of 8
            % workers loading in parallel on a 32 GB machine) instead of binary 1 vs all.
            if nargin < 3, execGroups = {}; end
            if nargin < 4 || isempty(memSample)
                mem = batch_sim.BatchLog.sampleMemory();
            else
                mem = memSample;
            end

            hasCrg = batch_sim.ResourceGate.groupsContainCrg(execGroups);
            crgExtraGB = 0.0;
            if hasCrg
                crgExtraGB = 0.8;
            end

            % Measured sm_car footprints: ~4.5 GB/w load burst (+2 GB OS), ~6.0 GB/w compile burst (+2.5 GB OS)
            loadPerW        = 4.5 + crgExtraGB;
            compilePerW     = 6.0 + crgExtraGB;
            neededLoadGB    = round(effWorkers * loadPerW + 2.0, 1);
            neededCompileGB = round(effWorkers * compilePerW + 2.5, 1);

            freeVals = [mem.sysFreeGB, mem.commitAvailGB];
            freeVals = freeVals(~isnan(freeVals));
            if isempty(freeVals)
                headroomGB = NaN;
            else
                headroomGB = min(freeVals);
            end

            % 1) Resolve load gate mode ('off' | 'gate' (K-slot semaphore) | 'delay')
            loadDelaySec = 0;
            loadSlots    = max(1, round(effWorkers));
            if effWorkers <= 1
                loadMode  = 'off';
                loadSlots = 1;
                loadLabel = 'off';
            elseif isfield(cfg, 'staggerLoadSec') && ~isempty(cfg.staggerLoadSec)
                rawLoad = cfg.staggerLoadSec;
                if (ischar(rawLoad) || isstring(rawLoad)) && strcmpi(strtrim(char(rawLoad)), 'serial')
                    loadMode  = 'gate';
                    loadSlots = 1;
                    loadLabel = 'serial';
                elseif isnumeric(rawLoad)
                    val = max(0, double(rawLoad(1)));
                    if val == 0
                        loadMode  = 'off';
                        loadSlots = effWorkers;
                        loadLabel = 'off';
                    else
                        loadMode     = 'delay';
                        loadDelaySec = val;
                        loadSlots    = effWorkers;
                        loadLabel    = sprintf('%ds', round(val));
                    end
                else
                    loadMode  = 'gate';
                    loadSlots = 1;
                    loadLabel = 'auto:serial';
                end
            else
                % Auto K-slot concurrency from live available RAM
                if ~isnan(headroomGB)
                    loadSlots = max(1, min(effWorkers, floor((headroomGB - 2.0) / loadPerW)));
                else
                    loadSlots = 1;
                end
                if loadSlots >= effWorkers
                    loadMode  = 'off';
                    loadLabel = 'auto:off';
                elseif loadSlots == 1
                    loadMode  = 'gate';
                    loadLabel = 'auto:serial';
                else
                    loadMode  = 'gate';
                    loadLabel = sprintf('auto:%d/%dw', loadSlots, effWorkers);
                end
            end

            % 2) Resolve compile gate mode (K-slot semaphore: 1..effWorkers)
            compileSlots = max(1, round(effWorkers));
            if effWorkers <= 1
                compileGate  = false;
                compileSlots = 1;
                compileLabel = 'off';
            elseif isfield(cfg, 'staggerCompile') && ~isempty(cfg.staggerCompile) && ...
                    ~( (ischar(cfg.staggerCompile) || isstring(cfg.staggerCompile)) && ...
                       strcmpi(strtrim(char(cfg.staggerCompile)), 'auto') )
                compileGate = logical(cfg.staggerCompile);
                if compileGate
                    compileSlots = 1;
                    compileLabel = 'on';
                else
                    compileSlots = effWorkers;
                    compileLabel = 'off';
                end
            else
                % Auto K-slot concurrency from live available RAM
                if ~isnan(headroomGB)
                    compileSlots = max(1, min(effWorkers, floor((headroomGB - 2.5) / compilePerW)));
                else
                    compileSlots = 1;
                end
                if compileSlots >= effWorkers
                    compileGate  = false;
                    compileLabel = 'auto:off';
                elseif compileSlots == 1
                    compileGate  = true;
                    compileLabel = 'auto:on';
                else
                    compileGate  = true;
                    compileLabel = sprintf('auto:%d/%dw', compileSlots, effWorkers);
                end
            end

            policy = struct( ...
                'effWorkers',      effWorkers, ...
                'hasCrg',          hasCrg, ...
                'sysFreeGB',       mem.sysFreeGB, ...
                'commitAvailGB',   mem.commitAvailGB, ...
                'headroomGB',      headroomGB, ...
                'neededLoadGB',    neededLoadGB, ...
                'neededCompileGB', neededCompileGB, ...
                'loadMode',        loadMode, ...
                'loadSlots',       loadSlots, ...
                'loadDelaySec',    loadDelaySec, ...
                'loadLabel',       loadLabel, ...
                'compileGate',     compileGate, ...
                'compileSlots',    compileSlots, ...
                'compileLabel',    compileLabel);
        end

        function cfg = attachSessionRamPolicy(cfg, effWorkers, execGroups, verbose)
            if nargin < 4, verbose = true; end
            policy = batch_sim.ResourceGate.evaluateRamPolicy(cfg, effWorkers, execGroups);
            cfg.ramPolicy = policy;
            if verbose && effWorkers > 1
                profTxt = 'flat';
                if policy.hasCrg, profTxt = 'CRG'; end
                fprintf('[ram] Auto RAM budget (%dw, %s): avail=%.1f GB (free=%.1f, commit=%.1f) | loadNeed=%.1f GB -> loadGate=%s | compileNeed=%.1f GB -> compileGate=%s\n', ...
                    effWorkers, profTxt, policy.headroomGB, policy.sysFreeGB, policy.commitAvailGB, ...
                    policy.neededLoadGB, policy.loadLabel, policy.neededCompileGB, policy.compileLabel);
            end
        end

        function [mode, delaySec, maxSlots] = resolveLoadStagger(cfg, effWorkers)
            % Returns mode ('off' | 'delay' | 'gate'), delaySec, and max concurrent load slots.
            if isfield(cfg, 'ramPolicy') && isstruct(cfg.ramPolicy) && isfield(cfg.ramPolicy, 'loadMode')
                mode     = char(cfg.ramPolicy.loadMode);
                delaySec = double(cfg.ramPolicy.loadDelaySec);
                maxSlots = double(cfg.ramPolicy.loadSlots);
                return;
            end
            p = batch_sim.ResourceGate.evaluateRamPolicy(cfg, effWorkers);
            mode     = p.loadMode;
            delaySec = p.loadDelaySec;
            maxSlots = p.loadSlots;
        end

        function label = describeLoadStagger(cfg, effWorkers)
            if isfield(cfg, 'ramPolicy') && isstruct(cfg.ramPolicy) && isfield(cfg.ramPolicy, 'loadLabel')
                label = char(cfg.ramPolicy.loadLabel);
                return;
            end
            p = batch_sim.ResourceGate.evaluateRamPolicy(cfg, effWorkers);
            label = p.loadLabel;
        end

        function [tf, maxSlots] = shouldUseCompileGate(cfg)
            if isfield(cfg, 'ramPolicy') && isstruct(cfg.ramPolicy) && isfield(cfg.ramPolicy, 'compileGate')
                tf       = logical(cfg.ramPolicy.compileGate);
                maxSlots = double(cfg.ramPolicy.compileSlots);
                return;
            end
            if isfield(cfg, 'staggerCompile') && ~isempty(cfg.staggerCompile) && ...
                    (islogical(cfg.staggerCompile) || isnumeric(cfg.staggerCompile))
                tf       = logical(cfg.staggerCompile);
                maxSlots = 1;
                return;
            end
            effW = 2;
            if isfield(cfg, 'numWorkers') && ~isempty(cfg.numWorkers)
                effW = double(cfg.numWorkers);
            end
            p = batch_sim.ResourceGate.evaluateRamPolicy(cfg, effW);
            tf       = p.compileGate;
            maxSlots = p.compileSlots;
        end

        function label = describeCompileGate(cfg, effWorkers)
            if isfield(cfg, 'ramPolicy') && isstruct(cfg.ramPolicy) && isfield(cfg.ramPolicy, 'compileLabel')
                label = char(cfg.ramPolicy.compileLabel);
                return;
            end
            p = batch_sim.ResourceGate.evaluateRamPolicy(cfg, effWorkers);
            label = p.compileLabel;
        end

        function lease = acquireLoadGate(projectRoot, slotRank, effWorkers, cfg, workerLabel, progressSink)
            % Limits concurrent load_system('sm_car') workers via a K-slot counting
            % semaphore (load_gate[_1..K].lock), applies fixed delay if numeric > 0,
            % or runs unlocked when live RAM fits all effWorkers simultaneously.
            lease = batch_sim.ResourceGate();
            [mode, staggerSec, maxSlots] = batch_sim.ResourceGate.resolveLoadStagger(cfg, effWorkers);
            if strcmp(mode, 'off')
                return;
            end

            rankIdx = max(1, round(double(slotRank)));
            if strcmp(mode, 'delay')
                delaySec = (rankIdx - 1) * staggerSec;
                if delaySec > 0
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'ram_wait', 'workerLabel', workerLabel, ...
                        'message', sprintf('Staggering model load by %.0f s (slot #%d) to smooth RAM...', delaySec, rankIdx), ...
                        'mem', batch_sim.BatchLog.sampleMemory()));
                    pause(delaySec);
                end
                batch_sim.ResourceGate.waitForMemoryHeadroom(cfg, 'model load', workerLabel, progressSink, 90);
                return;
            end

            % K-slot counting semaphore: brief rank tie-breaker so [W1..WK] grab slots first
            if rankIdx > maxSlots
                pause(min(2.0, 0.25 * (rankIdx - maxSlots)));
            end
            lease = batch_sim.ResourceGate.acquireNamedGate( ...
                projectRoot, 'load_gate', maxSlots, 'model load gate', 'model load', ...
                600, 90, workerLabel, progressSink, cfg);
        end

        function lease = acquireCompileGate(projectRoot, workerLabel, progressSink, cfg)
            % Acquire a K-slot compile semaphore before cold Normal/FR sim().
            lease = batch_sim.ResourceGate();
            [useGate, maxSlots] = batch_sim.ResourceGate.shouldUseCompileGate(cfg);
            if ~useGate
                return;
            end
            lease = batch_sim.ResourceGate.acquireNamedGate( ...
                projectRoot, 'compile_gate', maxSlots, 'compile gate', 'compile', ...
                1200, 60, workerLabel, progressSink, cfg);
        end

        function hookCleanup = attachStartFcnGateRelease(mdl, lease)
            % Append an idempotent StartFcn one-liner that releases the compile gate
            % immediately after Simulink finishes compilation (right before t=0).
            % Note: returns original StartFcn info so caller can restore it once
            % FastRestart is turned off.
            hookCleanup = struct('attached', false, 'origStartFcn', '', 'mdl', char(mdl));
            if isempty(lease) || ~lease.Acquired || isempty(lease.LockDir)
                return;
            end
            try
                origFcn = get_param(mdl, 'StartFcn');
                escapedLock = strrep(lease.LockDir, '''', '''''');
                escapedHost = strrep(lease.OwnerHost, '''', '''''');
                relSnippet = sprintf( ...
                    'try, batch_sim.ResourceGate.releaseLockByOwner(''%s'', %d, ''%s''); catch, end', ...
                    escapedLock, round(lease.OwnerPid), escapedHost);

                % Strip any previous stale batch_sim release hook if present
                cleanOrig = regexprep(origFcn, '\n?%BATCH_SIM_COMPILE_GATE_START.*?%BATCH_SIM_COMPILE_GATE_END', '');
                taggedHook = sprintf('%%BATCH_SIM_COMPILE_GATE_START\n%s\n%%BATCH_SIM_COMPILE_GATE_END', relSnippet);
                if isempty(strtrim(cleanOrig))
                    newFcn = taggedHook;
                else
                    newFcn = sprintf('%s\n%s', cleanOrig, taggedHook);
                end
                set_param(mdl, 'StartFcn', newFcn);
                hookCleanup.attached     = true;
                hookCleanup.origStartFcn = cleanOrig;
            catch
                hookCleanup.attached = false;
            end
        end

        function restoreStartFcn(hookInfo)
            % Restore StartFcn once FastRestart is off (model editable).
            if isempty(hookInfo) || ~isstruct(hookInfo) || ~isfield(hookInfo, 'attached') || ~hookInfo.attached
                return;
            end
            try
                if bdIsLoaded(hookInfo.mdl) && ~strcmpi(get_param(hookInfo.mdl, 'FastRestart'), 'on')
                    set_param(hookInfo.mdl, 'StartFcn', hookInfo.origStartFcn);
                end
            catch
            end
        end

        function releaseLockByOwner(lockDir, pidVal, hostStr)
            % Idempotent, microsecond-fast lock release safe to invoke from StartFcn.
            batch_sim.Util.releaseLockByOwner(lockDir, pidVal, hostStr);
        end

        function waitForMemoryHeadroom(cfg, phaseLabel, workerLabel, progressSink, maxWaitSec)
            minGB = 0;
            if isfield(cfg, 'minFreeCommitGB') && ~isempty(cfg.minFreeCommitGB) && isnumeric(cfg.minFreeCommitGB)
                minGB = double(cfg.minFreeCommitGB(1));
            end
            if minGB <= 0
                return;
            end
            if nargin < 5 || isempty(maxWaitSec)
                maxWaitSec = 60;
            end

            tWait = tic;
            logged = false;
            while true
                mem = batch_sim.BatchLog.sampleMemory();
                availGB = mem.commitAvailGB;
                metricName = 'commitFree';
                if isnan(availGB)
                    availGB = mem.sysFreeGB;
                    metricName = 'sysFree';
                end
                if isnan(availGB) || availGB >= minGB
                    if logged
                        batch_sim.Progress.emit(progressSink, struct( ...
                            'type', 'ram_wait', 'workerLabel', workerLabel, ...
                            'message', sprintf('RAM headroom recovered (%s=%.2f GB) after %.1f s -- proceeding with %s', ...
                                metricName, availGB, toc(tWait), phaseLabel), ...
                            'mem', mem));
                    end
                    return;
                end

                if ~logged
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'ram_wait', 'workerLabel', workerLabel, ...
                        'message', sprintf('Low RAM headroom (%s=%.2f GB < %.2f GB) before %s -- pausing up to %.0f s...', ...
                            metricName, availGB, minGB, phaseLabel, maxWaitSec), ...
                        'mem', mem));
                    logged = true;
                end

                if toc(tWait) >= maxWaitSec
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'ram_wait', 'workerLabel', workerLabel, ...
                        'message', sprintf('RAM wait limit (%.0f s) reached (%s=%.2f GB) -- continuing %s', ...
                            maxWaitSec, metricName, availGB, phaseLabel), ...
                        'mem', mem));
                    return;
                end
                pause(2.0);
            end
        end
    end

    methods (Static, Access = private)
        function lease = acquireNamedGate( ...
                projectRoot, lockPrefix, maxSlots, gateLabel, headroomPhase, maxWaitSec, headroomWaitSec, workerLabel, progressSink, cfg)
            % K-slot counting semaphore built from atomic PID-validated lock dirs.
            % maxSlots == 1 uses <lockPrefix>.lock; maxSlots > 1 uses <lockPrefix>_1..K.lock.
            lease = batch_sim.ResourceGate();
            maxSlots = max(1, round(double(maxSlots)));
            locksRoot = batch_sim.ResourceGate.locksRootDir(projectRoot);
            if exist(locksRoot, 'dir') ~= 7
                [~, ~, ~] = mkdir(locksRoot);
            end
            slotDirs = cell(1, maxSlots);
            if maxSlots == 1
                slotDirs{1} = fullfile(locksRoot, [lockPrefix '.lock']);
            else
                for s = 1:maxSlots
                    slotDirs{s} = fullfile(locksRoot, sprintf('%s_%d.lock', lockPrefix, s));
                end
            end
            myPid    = batch_sim.Util.currentPid();
            thisHost = batch_sim.Util.currentHost();

            tWait = tic;
            loggedWait = false;
            while true
                for s = 1:maxSlots
                    [ok, ~] = batch_sim.Util.tryAcquireDirLock(slotDirs{s}, myPid, thisHost, struct('workerLabel', char(workerLabel)));
                    if ok
                        lease.LockDir   = slotDirs{s};
                        lease.OwnerPid  = myPid;
                        lease.OwnerHost = thisHost;
                        lease.Acquired  = true;
                        if loggedWait
                            slotNote = '';
                            if maxSlots > 1, slotNote = sprintf(' (slot %d/%d)', s, maxSlots); end
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'ram_wait', 'workerLabel', workerLabel, ...
                                'message', sprintf('Acquired %s%s after %.1f s -- starting %s', gateLabel, slotNote, toc(tWait), headroomPhase), ...
                                'mem', batch_sim.BatchLog.sampleMemory()));
                        end
                        batch_sim.ResourceGate.waitForMemoryHeadroom(cfg, headroomPhase, workerLabel, progressSink, headroomWaitSec);
                        return;
                    end
                end

                if ~loggedWait
                    holders = {};
                    for s = 1:maxSlots
                        owner = batch_sim.Util.readJsonSafe(fullfile(slotDirs{s}, 'owner.json'));
                        if ~isempty(owner) && isfield(owner, 'workerLabel') && ~isempty(owner.workerLabel)
                            holders{end+1} = char(owner.workerLabel); %#ok<AGROW>
                        end
                    end
                    if isempty(holders)
                        holderTxt = 'another worker';
                    else
                        holderTxt = strjoin(holders, ', ');
                    end
                    if maxSlots == 1
                        waitMsg = sprintf('Waiting for %s (held by %s) to avoid RAM spike...', gateLabel, holderTxt);
                    else
                        waitMsg = sprintf('Waiting for %s (%d/%d slots busy: %s) to avoid RAM spike...', gateLabel, maxSlots, maxSlots, holderTxt);
                    end
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'ram_wait', 'workerLabel', workerLabel, ...
                        'message', waitMsg, 'mem', batch_sim.BatchLog.sampleMemory()));
                    loggedWait = true;
                end

                if toc(tWait) >= maxWaitSec
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_warn', 'workerLabel', workerLabel, 'index', 0, ...
                        'message', sprintf('%s wait exceeded %.0f s -- proceeding without lock', gateLabel, maxWaitSec), ...
                        'mem', batch_sim.BatchLog.sampleMemory()));
                    return;
                end
                pause(1.0);
            end
        end

        function tf = groupsContainCrg(execGroups)
            tf = false;
            if isempty(execGroups)
                return;
            end
            for g = 1:numel(execGroups)
                grp = execGroups{g};
                if ~isstruct(grp) || ~isfield(grp, 'runs')
                    continue;
                end
                for r = 1:numel(grp.runs)
                    rs = grp.runs{r};
                    if isfield(rs, 'maneuver') && contains(lower(char(rs.maneuver)), 'crg')
                        tf = true;
                        return;
                    end
                    if isfield(rs, 'tireClass') && strcmpi(strtrim(char(rs.tireClass)), 'MFMbody')
                        tf = true;
                        return;
                    end
                end
            end
        end

        function p = locksRootDir(projectRoot)
            p = fullfile(projectRoot, 'work', '.batch_locks');
        end
    end
end

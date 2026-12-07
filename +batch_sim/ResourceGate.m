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
            % Clear any stale dead-PID gate locks left behind by crashed runs.
            locksRoot = batch_sim.ResourceGate.locksRootDir(projectRoot);
            if exist(locksRoot, 'dir') ~= 7
                return;
            end
            thisHost = batch_sim.Util.currentHost();
            gateDirs = {'compile_gate.lock', 'load_gate.lock'};
            for k = 1:numel(gateDirs)
                lockDir = fullfile(locksRoot, gateDirs{k});
                batch_sim.Util.inspectAndCleanStaleLock(lockDir, thisHost);
            end
        end

        function [mode, delaySec] = resolveLoadStagger(cfg, effWorkers)
            % Returns mode: 'off' (1w or staggerLoadSec==0), 'delay' (numeric > 0),
            % or 'serial' (default for parallel runs: load_gate.lock predecessor lock).
            delaySec = 0;
            if effWorkers <= 1
                mode = 'off';
                return;
            end
            if isfield(cfg, 'staggerLoadSec') && ~isempty(cfg.staggerLoadSec) && isnumeric(cfg.staggerLoadSec)
                val = max(0, double(cfg.staggerLoadSec(1)));
                if val == 0
                    mode = 'off';
                else
                    mode = 'delay';
                    delaySec = val;
                end
                return;
            end
            mode = 'serial';
        end

        function label = describeLoadStagger(cfg, effWorkers)
            [mode, delaySec] = batch_sim.ResourceGate.resolveLoadStagger(cfg, effWorkers);
            switch mode
                case 'serial', label = 'serial';
                case 'delay',  label = sprintf('%ds', round(delaySec));
                otherwise,     label = 'off';
            end
        end

        function lease = acquireLoadGate(projectRoot, slotRank, effWorkers, cfg, workerLabel, progressSink)
            % Serializes parallel worker load_system('sm_car') via load_gate.lock
            % (default) or applies an explicit numeric staggerLoadSec delay, followed
            % by a live commitFree headroom check. Caller releases lease via onCleanup.
            lease = batch_sim.ResourceGate();
            [mode, staggerSec] = batch_sim.ResourceGate.resolveLoadStagger(cfg, effWorkers);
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

            % Default 'serial' mode: brief rank tie-breaker so [W1] loads first,
            % then acquire atomic PID-validated load_gate.lock until load finishes.
            if rankIdx > 1
                pause(min(2.0, 0.25 * (rankIdx - 1)));
            end
            lease = batch_sim.ResourceGate.acquireNamedGate( ...
                projectRoot, 'load_gate.lock', 'model load gate', 'model load', ...
                600, 90, workerLabel, progressSink, cfg);
        end

        function lease = acquireCompileGate(projectRoot, workerLabel, progressSink, cfg)
            % Acquire mutual-exclusion compile lock before cold Normal/FR sim().
            lease = batch_sim.ResourceGate();
            if isfield(cfg, 'staggerCompile') && ~logical(cfg.staggerCompile)
                return;
            end
            lease = batch_sim.ResourceGate.acquireNamedGate( ...
                projectRoot, 'compile_gate.lock', 'compile gate', 'compile', ...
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
                projectRoot, lockName, gateLabel, headroomPhase, maxWaitSec, headroomWaitSec, workerLabel, progressSink, cfg)
            lease = batch_sim.ResourceGate();
            locksRoot = batch_sim.ResourceGate.locksRootDir(projectRoot);
            if exist(locksRoot, 'dir') ~= 7
                [~, ~, ~] = mkdir(locksRoot);
            end
            lockDir  = fullfile(locksRoot, lockName);
            myPid    = batch_sim.Util.currentPid();
            thisHost = batch_sim.Util.currentHost();

            tWait = tic;
            loggedWait = false;
            while true
                [ok, ~] = batch_sim.Util.tryAcquireDirLock(lockDir, myPid, thisHost, struct('workerLabel', char(workerLabel)));
                if ok
                    lease.LockDir   = lockDir;
                    lease.OwnerPid  = myPid;
                    lease.OwnerHost = thisHost;
                    lease.Acquired  = true;
                    if loggedWait
                        batch_sim.Progress.emit(progressSink, struct( ...
                            'type', 'ram_wait', 'workerLabel', workerLabel, ...
                            'message', sprintf('Acquired %s after %.1f s -- starting %s', gateLabel, toc(tWait), headroomPhase), ...
                            'mem', batch_sim.BatchLog.sampleMemory()));
                    end
                    batch_sim.ResourceGate.waitForMemoryHeadroom(cfg, headroomPhase, workerLabel, progressSink, headroomWaitSec);
                    return;
                end

                if ~loggedWait
                    holderLbl = 'another worker';
                    owner = batch_sim.Util.readJsonSafe(fullfile(lockDir, 'owner.json'));
                    if ~isempty(owner) && isfield(owner, 'workerLabel') && ~isempty(owner.workerLabel)
                        holderLbl = char(owner.workerLabel);
                    end
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'ram_wait', 'workerLabel', workerLabel, ...
                        'message', sprintf('Waiting for %s (held by %s) to avoid RAM spike...', gateLabel, holderLbl), ...
                        'mem', batch_sim.BatchLog.sampleMemory()));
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

        function p = locksRootDir(projectRoot)
            p = fullfile(projectRoot, 'work', '.batch_locks');
        end
    end
end

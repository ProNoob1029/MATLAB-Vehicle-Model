classdef ResourceGate < handle
%BATCH_SIM.RESOURCEGATE Cross-worker RAM staggering, commit headroom & compile gate.
%   Protects 16 GB machines during parallel sm_car batches by:
%     1) Staggering parallel worker load_system('sm_car') bursts (auto or explicit
%        cfg.staggerLoadSec) so simultaneous XML/Simscape allocations don't spike
%        physical RAM / Windows commit charge at t = 0.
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
            thisHost = batch_sim.ResourceGate.currentHost();
            gateDirs = {'compile_gate.lock', 'load_gate.lock'};
            for k = 1:numel(gateDirs)
                lockDir = fullfile(locksRoot, gateDirs{k});
                batch_sim.ResourceGate.inspectAndCleanStaleLock(lockDir, thisHost);
            end
        end

        function sec = resolveLoadStaggerSec(cfg, effWorkers)
            if isfield(cfg, 'staggerLoadSec') && ~isempty(cfg.staggerLoadSec) && isnumeric(cfg.staggerLoadSec)
                sec = max(0, double(cfg.staggerLoadSec(1)));
                return;
            end
            % Auto stagger tuned for 16 GB desktop/laptop profiles
            if effWorkers <= 1
                sec = 0;
            elseif effWorkers == 2
                sec = 5;
            else
                sec = 8;
            end
        end

        function waitForLoadSlot(slotRank, effWorkers, cfg, workerLabel, progressSink)
            % Apply staggered delay + commit headroom check before load_system(mdl).
            if effWorkers <= 1
                return;
            end
            staggerSec = batch_sim.ResourceGate.resolveLoadStaggerSec(cfg, effWorkers);
            rankIdx = max(1, round(double(slotRank)));
            delaySec = (rankIdx - 1) * staggerSec;

            if delaySec > 0
                batch_sim.Progress.emit(progressSink, struct( ...
                    'type', 'ram_wait', 'workerLabel', workerLabel, ...
                    'message', sprintf('Staggering model load by %.0f s (slot #%d) to smooth RAM...', delaySec, rankIdx), ...
                    'mem', batch_sim.BatchLog.sampleMemory()));
                pause(delaySec);
            end

            batch_sim.ResourceGate.waitForMemoryHeadroom(cfg, 'model load', workerLabel, progressSink, 90);
        end

        function lease = acquireCompileGate(projectRoot, workerLabel, progressSink, cfg)
            % Acquire mutual-exclusion compile lock before cold Normal/FR sim().
            lease = batch_sim.ResourceGate();
            if isfield(cfg, 'staggerCompile') && ~logical(cfg.staggerCompile)
                return;
            end

            locksRoot = batch_sim.ResourceGate.locksRootDir(projectRoot);
            if exist(locksRoot, 'dir') ~= 7
                [~, ~, ~] = mkdir(locksRoot);
            end
            lockDir  = fullfile(locksRoot, 'compile_gate.lock');
            myPid    = batch_sim.ResourceGate.currentPid();
            thisHost = batch_sim.ResourceGate.currentHost();

            maxWaitSec = 1200; % Generous 20-min bound; stale PIDs are reclaimed immediately
            tWait = tic;
            loggedWait = false;

            while true
                [ok, ~] = batch_sim.ResourceGate.tryAcquireLock(lockDir, myPid, thisHost, workerLabel);
                if ok
                    lease.LockDir   = lockDir;
                    lease.OwnerPid  = myPid;
                    lease.OwnerHost = thisHost;
                    lease.Acquired  = true;
                    if loggedWait
                        batch_sim.Progress.emit(progressSink, struct( ...
                            'type', 'ram_wait', 'workerLabel', workerLabel, ...
                            'message', sprintf('Acquired compile gate after %.1f s -- starting compile', toc(tWait)), ...
                            'mem', batch_sim.BatchLog.sampleMemory()));
                    end
                    % Brief RAM headroom check before starting compile allocation spike
                    batch_sim.ResourceGate.waitForMemoryHeadroom(cfg, 'compile', workerLabel, progressSink, 60);
                    return;
                end

                if ~loggedWait
                    holderLbl = 'another worker';
                    owner = batch_sim.ResourceGate.readJsonSafe(fullfile(lockDir, 'owner.json'));
                    if ~isempty(owner) && isfield(owner, 'workerLabel') && ~isempty(owner.workerLabel)
                        holderLbl = char(owner.workerLabel);
                    end
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'ram_wait', 'workerLabel', workerLabel, ...
                        'message', sprintf('Waiting for compile gate (held by %s) to avoid RAM spike...', holderLbl), ...
                        'mem', batch_sim.BatchLog.sampleMemory()));
                    loggedWait = true;
                end

                if toc(tWait) >= maxWaitSec
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_warn', 'workerLabel', workerLabel, 'index', 0, ...
                        'message', sprintf('Compile gate wait exceeded %.0f s -- proceeding without lock', maxWaitSec), ...
                        'mem', batch_sim.BatchLog.sampleMemory()));
                    return;
                end
                pause(1.0);
            end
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
            try
                if isempty(lockDir) || exist(lockDir, 'dir') ~= 7
                    return;
                end
                owner = batch_sim.ResourceGate.readJsonSafe(fullfile(lockDir, 'owner.json'));
                if isempty(owner) || (isfield(owner, 'pid') && owner.pid == double(pidVal) && ...
                        isfield(owner, 'host') && strcmpi(char(owner.host), char(hostStr)))
                    rmdir(lockDir, 's');
                end
            catch
            end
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
        function p = locksRootDir(projectRoot)
            p = fullfile(projectRoot, 'work', '.batch_locks');
        end

        function [acquired, reclaimed] = tryAcquireLock(lockDir, pidVal, thisHost, workerLabel)
            acquired  = false;
            reclaimed = false;

            for attempt = 1:2
                [ok, ~, msgId] = mkdir(lockDir);
                if ok && isempty(msgId)
                    owner = struct( ...
                        'pid',         double(pidVal), ...
                        'host',        char(thisHost), ...
                        'workerLabel', char(workerLabel), ...
                        'acquiredAt',  char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')));
                    batch_sim.ResourceGate.writeJsonSafe(fullfile(lockDir, 'owner.json'), owner);
                    acquired = true;
                    return;
                end

                owner = batch_sim.ResourceGate.readJsonSafe(fullfile(lockDir, 'owner.json'));
                if ~isempty(owner) && isfield(owner, 'pid') && isfield(owner, 'host')
                    if owner.pid == double(pidVal) && strcmpi(char(owner.host), thisHost)
                        acquired = true;
                        return;
                    end
                end

                if attempt == 1
                    [isLocked, wasReclaimed] = batch_sim.ResourceGate.inspectAndCleanStaleLock(lockDir, thisHost);
                    if ~isLocked && wasReclaimed
                        reclaimed = true;
                        continue;
                    end
                end
                return;
            end
        end

        function [isLocked, reclaimed] = inspectAndCleanStaleLock(lockDir, thisHost)
            isLocked  = false;
            reclaimed = false;
            if exist(lockDir, 'dir') ~= 7
                return;
            end
            owner = batch_sim.ResourceGate.readJsonSafe(fullfile(lockDir, 'owner.json'));
            if isempty(owner)
                d = dir(lockDir);
                if ~isempty(d)
                    ageSec = (now - d(1).datenum) * 86400; %#ok<TNOW1>
                    if ageSec > 10
                        try
                            rmdir(lockDir, 's');
                            reclaimed = true;
                            return;
                        catch
                        end
                    end
                end
                isLocked = true;
                return;
            end

            ownerHost = '';
            if isfield(owner, 'host'), ownerHost = char(owner.host); end
            ownerPid = NaN;
            if isfield(owner, 'pid') && isnumeric(owner.pid), ownerPid = double(owner.pid); end

            if ~isempty(ownerHost) && ~strcmpi(ownerHost, thisHost)
                isLocked = true;
                return;
            end

            if batch_sim.WorkerCache.isPidAlive(ownerPid)
                isLocked = true;
            else
                try
                    rmdir(lockDir, 's');
                    reclaimed = true;
                catch
                    isLocked = (exist(lockDir, 'dir') == 7);
                end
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

        function h = currentHost()
            h = 'unknown';
            try
                if ispc
                    v = getenv('COMPUTERNAME');
                    if ~isempty(v), h = v; end
                else
                    [~, v] = system('hostname');
                    v = strtrim(v);
                    if ~isempty(v), h = v; end
                end
            catch
            end
        end

        function s = readJsonSafe(filePath)
            s = [];
            try
                if exist(filePath, 'file') == 2
                    s = jsondecode(fileread(filePath));
                end
            catch
                s = [];
            end
        end

        function writeJsonSafe(filePath, data)
            try
                txt = jsonencode(data, 'PrettyPrint', true);
                fid = fopen(filePath, 'w');
                if fid ~= -1
                    fwrite(fid, txt, 'char');
                    fclose(fid);
                end
            catch
            end
        end
    end
end

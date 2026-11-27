classdef WorkerCache < handle
%BATCH_SIM.WORKERCACHE Persistent, lock-protected Simulink worker cache slots.
%   Replaces orphaned PID-stamped folders (work/par_worker_<PID>) with reusable
%   slot directories (work/par_worker_slot_1..N) protected by atomic directory
%   locks (.slot_lock) with live-PID staleness detection, MATLAB release/arch
%   invalidation, optional warm-slot seeding, and legacy PID folder pruning.
%
%   Lifecycle:
%     1. Client calls batch_sim.WorkerCache.prepareClient(...) before parfeval:
%        prunes dead legacy par_worker_<PID> folders, reclaims dead-PID locks,
%        honors cfg.cleanWorkerCache, invalidates cross-release caches, and
%        optionally seeds cold target slots from an unlocked warm donor slot.
%     2. Each worker calls lease = batch_sim.WorkerCache.acquire(...) once and
%        keeps `lease` in a persistent variable so its destructor releases the
%        slot lock automatically when the worker exits.
%     3. Before deleting a parpool, Parallel calls releaseAllOnPool(pool) to
%        cleanly drop locks even if worker processes are terminated abruptly.

    properties (SetAccess = private)
        SlotId              (1,1) double  = 0
        CacheDir            char          = ''
        LockDir             char          = ''
        OwnerPid            (1,1) double  = 0
        OwnerHost           char          = ''
        IsPersistent        (1,1) logical = false
        WasWarm             (1,1) logical = false
        WasSeeded           (1,1) logical = false
        WasStaleReclaimed   (1,1) logical = false
        WasResetForMismatch (1,1) logical = false
        Released            (1,1) logical = false
    end

    methods
        function delete(obj)
            obj.release();
        end

        function release(obj)
            if ~obj.IsPersistent || obj.Released || isempty(obj.LockDir)
                return;
            end
            obj.Released = true;
            try
                if exist(obj.LockDir, 'dir') ~= 7
                    return;
                end
                owner = batch_sim.WorkerCache.readJsonSafe(fullfile(obj.LockDir, 'owner.json'));
                % Only delete if unowned or still owned by this exact worker process
                if isempty(owner) || (isfield(owner, 'pid') && owner.pid == obj.OwnerPid && ...
                        isfield(owner, 'host') && strcmpi(char(owner.host), obj.OwnerHost))
                    rmdir(obj.LockDir, 's');
                end
            catch
            end
        end

        function desc = describe(obj)
            if ~obj.IsPersistent
                desc = sprintf('PID %d, isolated PID cache', obj.OwnerPid);
                return;
            end
            if obj.WasSeeded
                tag = 'seeded cache';
            elseif obj.WasResetForMismatch
                tag = 'cold cache, reset for release/OS change';
            elseif obj.WasWarm
                tag = 'warm cache';
            else
                tag = 'cold cache';
            end
            if obj.WasStaleReclaimed
                tag = [tag ', reclaimed stale lock'];
            end
            desc = sprintf('PID %d, slot #%d [%s]', obj.OwnerPid, obj.SlotId, tag);
        end

        function tag = stateTag(obj)
            if ~obj.IsPersistent
                tag = 'pid';
            elseif obj.WasSeeded
                tag = 'seeded';
            elseif obj.WasResetForMismatch
                tag = 'reset';
            elseif obj.WasWarm
                tag = 'warm';
            else
                tag = 'cold';
            end
        end
    end

    methods (Static)
        function report = prepareClient(projectRoot, mdl, effWorkers, cfg)
            % Client-side maintenance & warm-slot seeding prior to parfeval dispatch.
            report = struct( ...
                'prunedLegacy',    0, ...
                'reclaimedStale',  0, ...
                'cleanedSlots',    0, ...
                'skippedLocked',   0, ...
                'resetMismatched', 0, ...
                'seededSlots',     0, ...
                'warmSlots',       0, ...
                'coldSlots',       0);

            workDir = fullfile(projectRoot, 'work');
            if ~exist(workDir, 'dir')
                mkdir(workDir);
            end

            usePersist = ~isfield(cfg, 'persistentWorkerCache') || logical(cfg.persistentWorkerCache);
            if ~usePersist
                return;
            end

            doClean = isfield(cfg, 'cleanWorkerCache') && logical(cfg.cleanWorkerCache);
            doSeed  = ~isfield(cfg, 'seedWorkerCache')  || logical(cfg.seedWorkerCache);
            thisHost = batch_sim.WorkerCache.currentHost();
            curRel   = ['R' version('-release')];
            curArch  = computer;

            % 1) Prune orphaned legacy work/par_worker_<PID> folders whose PID is dead
            report.prunedLegacy = batch_sim.WorkerCache.pruneDeadLegacyFolders(workDir);

            % 2) Scan existing slot directories: reclaim dead locks, honor cleanWorkerCache
            slotEntries = dir(fullfile(workDir, 'par_worker_slot_*'));
            for k = 1:numel(slotEntries)
                if ~slotEntries(k).isdir
                    continue;
                end
                slotDir = fullfile(workDir, slotEntries(k).name);
                lockDir = fullfile(slotDir, '.slot_lock');
                [isLocked, reclaimed] = batch_sim.WorkerCache.inspectAndCleanStaleLock(lockDir, thisHost);
                if reclaimed
                    report.reclaimedStale = report.reclaimedStale + 1;
                end
                if doClean
                    if isLocked
                        report.skippedLocked = report.skippedLocked + 1;
                    else
                        try
                            rmdir(slotDir, 's');
                            report.cleanedSlots = report.cleanedSlots + 1;
                        catch
                        end
                    end
                elseif ~isLocked
                    if batch_sim.WorkerCache.isMetadataMismatched(slotDir, curRel, curArch)
                        batch_sim.WorkerCache.clearSlotArtifacts(slotDir);
                        report.resetMismatched = report.resetMismatched + 1;
                    end
                end
            end

            % 3) Find a verified unlocked warm donor slot (for seeding cold target slots)
            donorDir = '';
            donorSlotNum = 0;
            if doSeed && ~doClean
                slotEntries = dir(fullfile(workDir, 'par_worker_slot_*'));
                for k = 1:numel(slotEntries)
                    if ~slotEntries(k).isdir
                        continue;
                    end
                    tok = regexp(slotEntries(k).name, '^par_worker_slot_(\d+)$', 'tokens', 'once');
                    if isempty(tok)
                        continue;
                    end
                    candDir = fullfile(workDir, slotEntries(k).name);
                    if exist(fullfile(candDir, '.slot_lock'), 'dir') == 7
                        continue; % Never copy from an actively locked slot
                    end
                    if batch_sim.WorkerCache.isSlotWarm(candDir, mdl) && ...
                            batch_sim.WorkerCache.isMetadataCompatible(candDir, curRel, curArch, mdl)
                        donorDir = candDir;
                        donorSlotNum = str2double(tok{1});
                        break;
                    end
                end
            end

            % 4) Count warm/cold slots for 1..effWorkers and seed cold ones if donor exists
            for s = 1:effWorkers
                slotDir = fullfile(workDir, sprintf('par_worker_slot_%d', s));
                if exist(fullfile(slotDir, '.slot_lock'), 'dir') == 7
                    if batch_sim.WorkerCache.isSlotWarm(slotDir, mdl)
                        report.warmSlots = report.warmSlots + 1;
                    else
                        report.coldSlots = report.coldSlots + 1;
                    end
                    continue;
                end
                if batch_sim.WorkerCache.isSlotWarm(slotDir, mdl)
                    report.warmSlots = report.warmSlots + 1;
                elseif doSeed && ~doClean && ~isempty(donorDir) && ~strcmpi(slotDir, donorDir)
                    if batch_sim.WorkerCache.seedSlotFromDonor(donorDir, donorSlotNum, slotDir, mdl, curRel, curArch)
                        report.seededSlots = report.seededSlots + 1;
                    else
                        report.coldSlots = report.coldSlots + 1;
                    end
                else
                    report.coldSlots = report.coldSlots + 1;
                end
            end

            % Print concise single-line cache status on the client
            parts = {};
            parts{end+1} = sprintf('slots=%d (warm=%d, seeded=%d, cold=%d)', ...
                effWorkers, report.warmSlots, report.seededSlots, report.coldSlots); %#ok<AGROW>
            if report.cleanedSlots > 0
                parts{end+1} = sprintf('cleaned=%d', report.cleanedSlots); %#ok<AGROW>
            end
            if report.skippedLocked > 0
                parts{end+1} = sprintf('active-locked=%d', report.skippedLocked); %#ok<AGROW>
            end
            if report.resetMismatched > 0
                parts{end+1} = sprintf('release-reset=%d', report.resetMismatched); %#ok<AGROW>
            end
            if report.reclaimedStale > 0
                parts{end+1} = sprintf('stale-locks-reclaimed=%d', report.reclaimedStale); %#ok<AGROW>
            end
            if report.prunedLegacy > 0
                parts{end+1} = sprintf('legacy-pid-pruned=%d', report.prunedLegacy); %#ok<AGROW>
            end
            fprintf('[cache] Persistent worker cache ready: %s\n', strjoin(parts, ' | '));
            if doClean && report.skippedLocked > 0
                fprintf('[cache] Note: %d slot(s) currently locked by active worker(s); delete(gcp) to wipe active slots.\n', ...
                    report.skippedLocked);
            end
        end

        function lease = acquire(projectRoot, mdl, cfg, pidVal)
            % Acquire a collision-free cache slot on a parallel worker process.
            lease = batch_sim.WorkerCache();
            lease.OwnerPid  = double(pidVal);
            lease.OwnerHost = batch_sim.WorkerCache.currentHost();

            workDir = fullfile(projectRoot, 'work');
            if ~exist(workDir, 'dir')
                try mkdir(workDir); catch, end
            end

            usePersist = ~isfield(cfg, 'persistentWorkerCache') || logical(cfg.persistentWorkerCache);
            if ~usePersist
                lease.IsPersistent = false;
                lease.SlotId       = 0;
                lease.CacheDir     = fullfile(workDir, sprintf('par_worker_%d', round(pidVal)));
                if ~exist(lease.CacheDir, 'dir')
                    mkdir(lease.CacheDir);
                end
                return;
            end

            curRel  = ['R' version('-release')];
            curArch = computer;
            maxSlots = 64;

            for slotId = 1:maxSlots
                slotDir = fullfile(workDir, sprintf('par_worker_slot_%d', slotId));
                if ~exist(slotDir, 'dir')
                    [~, ~, ~] = mkdir(slotDir);
                end
                lockDir = fullfile(slotDir, '.slot_lock');
                [acquired, reclaimed] = batch_sim.WorkerCache.tryAcquireLock(lockDir, pidVal, lease.OwnerHost);
                if ~acquired
                    continue;
                end

                lease.IsPersistent      = true;
                lease.SlotId            = slotId;
                lease.CacheDir          = slotDir;
                lease.LockDir           = lockDir;
                lease.WasStaleReclaimed = reclaimed;

                % Validate release/arch compatibility and inspect warm/seeded state
                meta = batch_sim.WorkerCache.readJsonSafe(fullfile(slotDir, 'slot_meta.json'));
                if batch_sim.WorkerCache.isMetadataMismatched(slotDir, curRel, curArch)
                    batch_sim.WorkerCache.clearSlotArtifacts(slotDir);
                    lease.WasResetForMismatch = true;
                    lease.WasWarm             = false;
                    lease.WasSeeded           = false;
                    meta = [];
                else
                    lease.WasWarm   = batch_sim.WorkerCache.isSlotWarm(slotDir, mdl);
                    lease.WasSeeded = ~isempty(meta) && isfield(meta, 'seeded') && logical(meta.seeded) && lease.WasWarm;
                end

                % Persist updated slot metadata
                useCount = 1;
                if ~isempty(meta) && isfield(meta, 'useCount') && isnumeric(meta.useCount)
                    useCount = double(meta.useCount) + 1;
                end
                newMeta = struct( ...
                    'slotId',        slotId, ...
                    'matlabRelease', curRel, ...
                    'arch',          curArch, ...
                    'modelName',     char(mdl), ...
                    'lastPid',       double(pidVal), ...
                    'lastHost',      lease.OwnerHost, ...
                    'lastUsed',      char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
                    'useCount',      useCount, ...
                    'seeded',        false);
                batch_sim.WorkerCache.writeJsonSafe(fullfile(slotDir, 'slot_meta.json'), newMeta);
                return;
            end

            % Safety fallback if all 64 slots are simultaneously occupied
            lease.IsPersistent = false;
            lease.SlotId       = 0;
            lease.CacheDir     = fullfile(workDir, sprintf('par_worker_%d', round(pidVal)));
            if ~exist(lease.CacheDir, 'dir')
                mkdir(lease.CacheDir);
            end
        end

        function releaseAllOnPool(pool)
            % Best-effort release of persistent worker slot locks before pool deletion.
            try
                if isempty(pool) || ~isvalid(pool)
                    return;
                end
                f = parfevalOnAll(pool, @batch_sim.workerRunGroup, 0, '__release_cache__');
                wait(f, 'finished', 10);
            catch
            end
        end

        function nRemoved = cleanAll(projectRoot)
            % Remove all unlocked par_worker_slot_* and dead legacy par_worker_<PID> folders.
            nRemoved = 0;
            workDir = fullfile(projectRoot, 'work');
            if ~exist(workDir, 'dir')
                return;
            end
            thisHost = batch_sim.WorkerCache.currentHost();

            nRemoved = nRemoved + batch_sim.WorkerCache.pruneDeadLegacyFolders(workDir);

            entries = dir(fullfile(workDir, 'par_worker_slot_*'));
            for k = 1:numel(entries)
                if ~entries(k).isdir
                    continue;
                end
                slotDir = fullfile(workDir, entries(k).name);
                lockDir = fullfile(slotDir, '.slot_lock');
                [isLocked, ~] = batch_sim.WorkerCache.inspectAndCleanStaleLock(lockDir, thisHost);
                if ~isLocked
                    try
                        rmdir(slotDir, 's');
                        nRemoved = nRemoved + 1;
                    catch
                    end
                end
            end
        end

        function tf = isPidAlive(pid)
            % Fast (<1 ms) cross-platform live-PID check (Windows .NET + Linux /proc).
            tf = false;
            if ~isnumeric(pid) || ~isscalar(pid) || isnan(pid) || pid <= 0
                return;
            end
            pidInt = round(double(pid));
            if ispc
                try
                    if NET.isNETSupported
                        p = System.Diagnostics.Process.GetProcessById(int32(pidInt));
                        tf = ~logical(p.HasExited);
                        return;
                    end
                catch ME
                    if contains(ME.message, 'not running', 'IgnoreCase', true) || ...
                            contains(ME.message, 'ArgumentException', 'IgnoreCase', true)
                        tf = false;
                        return;
                    end
                end
                % Fallback via tasklist if .NET check was inconclusive
                try
                    [st, out] = system(sprintf('tasklist /FI "PID eq %d" /FO CSV /NH', pidInt));
                    if st == 0
                        tf = contains(out, sprintf('"%d"', pidInt));
                        return;
                    end
                catch
                end
                tf = true; % Conservative: do not steal lock if OS check failed
            elseif isunix && ~ismac
                tf = (exist(sprintf('/proc/%d', pidInt), 'dir') == 7);
            else
                [st, ~] = system(sprintf('kill -0 %d 2>/dev/null', pidInt));
                tf = (st == 0);
            end
        end

        function tf = isSlotWarm(slotDir, mdl)
            tf = false;
            if exist(slotDir, 'dir') ~= 7
                return;
            end
            hasSlxc  = exist(fullfile(slotDir, [char(mdl) '.slxc']), 'file') == 2;
            hasSfprj = exist(fullfile(slotDir, 'slprj', '_sfprj'), 'dir') == 7;
            hasJit   = exist(fullfile(slotDir, 'slprj', '_jitprj'), 'dir') == 7;
            tf = hasSlxc || hasSfprj || hasJit;
        end
    end

    methods (Static, Access = private)
        function [acquired, reclaimed] = tryAcquireLock(lockDir, pidVal, thisHost)
            acquired  = false;
            reclaimed = false;

            for attempt = 1:2
                [ok, ~, msgId] = mkdir(lockDir);
                if ok && isempty(msgId)
                    % Atomic mkdir succeeded: we hold the lock
                    owner = struct( ...
                        'pid',           double(pidVal), ...
                        'host',          char(thisHost), ...
                        'matlabRelease', ['R' version('-release')], ...
                        'arch',          computer, ...
                        'acquiredAt',    char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')));
                    batch_sim.WorkerCache.writeJsonSafe(fullfile(lockDir, 'owner.json'), owner);
                    acquired = true;
                    return;
                end

                % Lock already exists: check if it is ours or stale
                owner = batch_sim.WorkerCache.readJsonSafe(fullfile(lockDir, 'owner.json'));
                if ~isempty(owner) && isfield(owner, 'pid') && isfield(owner, 'host')
                    if owner.pid == double(pidVal) && strcmpi(char(owner.host), thisHost)
                        acquired = true;
                        return;
                    end
                end

                if attempt == 1
                    [isLocked, wasReclaimed] = batch_sim.WorkerCache.inspectAndCleanStaleLock(lockDir, thisHost);
                    if ~isLocked && wasReclaimed
                        reclaimed = true;
                        continue; % Retry atomic mkdir once after clearing stale lock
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

            ownerPath = fullfile(lockDir, 'owner.json');
            owner = batch_sim.WorkerCache.readJsonSafe(ownerPath);
            if isempty(owner)
                % Another worker may be milliseconds away from writing owner.json;
                % only treat an empty lock dir as stale if older than 10 seconds.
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
            if isfield(owner, 'host')
                ownerHost = char(owner.host);
            end
            ownerPid = NaN;
            if isfield(owner, 'pid') && isnumeric(owner.pid)
                ownerPid = double(owner.pid);
            end

            % On a different host (e.g., shared network drive), treat as locked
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

        function nPruned = pruneDeadLegacyFolders(workDir)
            nPruned = 0;
            entries = dir(fullfile(workDir, 'par_worker_*'));
            for k = 1:numel(entries)
                if ~entries(k).isdir
                    continue;
                end
                % Match strictly par_worker_<PID> (never par_worker_slot_*)
                tok = regexp(entries(k).name, '^par_worker_(\d+)$', 'tokens', 'once');
                if isempty(tok)
                    continue;
                end
                pidNum = str2double(tok{1});
                if ~batch_sim.WorkerCache.isPidAlive(pidNum)
                    try
                        rmdir(fullfile(workDir, entries(k).name), 's');
                        nPruned = nPruned + 1;
                    catch
                    end
                end
            end
        end

        function tf = isMetadataMismatched(slotDir, curRel, curArch)
            meta = batch_sim.WorkerCache.readJsonSafe(fullfile(slotDir, 'slot_meta.json'));
            if isempty(meta)
                tf = false;
                return;
            end
            relMatch  = isfield(meta, 'matlabRelease') && strcmpi(char(meta.matlabRelease), curRel);
            archMatch = isfield(meta, 'arch') && strcmpi(char(meta.arch), curArch);
            tf = ~(relMatch && archMatch);
        end

        function tf = isMetadataCompatible(slotDir, curRel, curArch, mdl)
            meta = batch_sim.WorkerCache.readJsonSafe(fullfile(slotDir, 'slot_meta.json'));
            if isempty(meta)
                tf = false;
                return;
            end
            relMatch  = isfield(meta, 'matlabRelease') && strcmpi(char(meta.matlabRelease), curRel);
            archMatch = isfield(meta, 'arch') && strcmpi(char(meta.arch), curArch);
            mdlMatch  = ~isfield(meta, 'modelName') || strcmp(char(meta.modelName), char(mdl));
            tf = relMatch && archMatch && mdlMatch;
        end

        function clearSlotArtifacts(slotDir)
            try
                slprjDir = fullfile(slotDir, 'slprj');
                if exist(slprjDir, 'dir') == 7
                    rmdir(slprjDir, 's');
                end
                slxcFiles = dir(fullfile(slotDir, '*.slxc'));
                for k = 1:numel(slxcFiles)
                    delete(fullfile(slotDir, slxcFiles(k).name));
                end
                metaPath = fullfile(slotDir, 'slot_meta.json');
                if exist(metaPath, 'file') == 2
                    delete(metaPath);
                end
            catch
            end
        end

        function ok = seedSlotFromDonor(donorDir, donorSlotNum, targetDir, mdl, curRel, curArch)
            ok = false;
            try
                if ~exist(targetDir, 'dir')
                    mkdir(targetDir);
                end
                copiedAny = false;
                slxcName = [char(mdl) '.slxc'];
                if exist(fullfile(donorDir, slxcName), 'file') == 2
                    copyfile(fullfile(donorDir, slxcName), fullfile(targetDir, slxcName));
                    copiedAny = true;
                end
                if exist(fullfile(donorDir, 'slprj'), 'dir') == 7
                    copyfile(fullfile(donorDir, 'slprj'), fullfile(targetDir, 'slprj'));
                    copiedAny = true;
                end
                if copiedAny
                    meta = struct( ...
                        'matlabRelease', curRel, ...
                        'arch',          curArch, ...
                        'modelName',     char(mdl), ...
                        'seeded',        true, ...
                        'seededFrom',    donorSlotNum, ...
                        'seededAt',      char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
                        'useCount',      0);
                    batch_sim.WorkerCache.writeJsonSafe(fullfile(targetDir, 'slot_meta.json'), meta);
                    ok = true;
                end
            catch
                ok = false;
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

classdef Util
%BATCH_SIM.UTIL Shared process, JSON, filesystem, and atomic lock-dir helpers.
%   Eliminates duplicated PID/host/JSON/lock boilerplate across WorkerCache,
%   ResourceGate, RapidAccel, and Execution.

    methods (Static)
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
                tmpPath = sprintf('%s.tmp_%d_%d', char(filePath), ...
                    round(batch_sim.Util.currentPid()), randi(99999));
                fid = fopen(tmpPath, 'w');
                if fid == -1
                    return;
                end
                fwrite(fid, txt, 'char');
                fclose(fid);
                movefile(tmpPath, filePath, 'f');
            catch
                try
                    if exist('tmpPath', 'var') && isfile(tmpPath), delete(tmpPath); end
                catch
                end
            end
        end

        function s = slug(str, fallback)
            if nargin < 2 || isempty(fallback)
                fallback = 'x';
            end
            s = regexprep(char(str), '[^a-zA-Z0-9]+', '_');
            s = regexprep(s, '^_+|_+$', '');
            if isempty(s)
                s = char(fallback);
            end
        end

        function releaseDirSafe(dirPath)
            try
                if ~isempty(dirPath) && exist(dirPath, 'dir') == 7
                    rmdir(dirPath, 's');
                end
            catch
            end
        end

        function restoreFileGenControlSafe(origFgc)
            try
                Simulink.fileGenControl('set', ...
                    'CacheFolder', origFgc.CacheFolder, ...
                    'CodeGenFolder', origFgc.CodeGenFolder);
            catch
            end
        end

        function [acquired, reclaimed] = tryAcquireDirLock(lockDir, pidVal, thisHost, extraFields)
            % Atomically acquires lockDir via mkdir + owner.json, reclaiming stale
            % dead-PID locks on the same host automatically.
            if nargin < 4 || ~isstruct(extraFields)
                extraFields = struct();
            end
            acquired  = false;
            reclaimed = false;

            for attempt = 1:2
                [ok, ~, msgId] = mkdir(lockDir);
                if ok && isempty(msgId)
                    owner = extraFields;
                    owner.pid        = double(pidVal);
                    owner.host       = char(thisHost);
                    owner.acquiredAt = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
                    batch_sim.Util.writeJsonSafe(fullfile(lockDir, 'owner.json'), owner);
                    acquired = true;
                    return;
                end

                owner = batch_sim.Util.readJsonSafe(fullfile(lockDir, 'owner.json'));
                if ~isempty(owner) && isfield(owner, 'pid') && isfield(owner, 'host')
                    if owner.pid == double(pidVal) && strcmpi(char(owner.host), thisHost)
                        acquired = true;
                        return;
                    end
                end

                if attempt == 1
                    [isLocked, wasReclaimed] = batch_sim.Util.inspectAndCleanStaleLock(lockDir, thisHost);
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

            owner = batch_sim.Util.readJsonSafe(fullfile(lockDir, 'owner.json'));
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

        function releaseLockByOwner(lockDir, pidVal, hostStr)
            try
                if isempty(lockDir) || exist(lockDir, 'dir') ~= 7
                    return;
                end
                owner = batch_sim.Util.readJsonSafe(fullfile(lockDir, 'owner.json'));
                if isempty(owner) || (isfield(owner, 'pid') && owner.pid == double(pidVal) && ...
                        isfield(owner, 'host') && strcmpi(char(owner.host), char(hostStr)))
                    rmdir(lockDir, 's');
                end
            catch
            end
        end
    end
end

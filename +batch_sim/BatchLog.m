classdef BatchLog < handle
%BATCH_SIM.BATCHLOG Crash-resilient overnight logging, JSONL events, error dumps & incremental manifest.
%   Writes directly into cfg.outputDir and flushes/closes on every event so
%   hard crashes (OOM, MATLAB abort, power loss) preserve every log line,
%   RAM sample, error stack trace, and completed run status up to the failure.
%
%   Artifacts created inside <outputDir>:
%     - batch.log                   Plain-text timestamped chronological log
%     - batch_events.jsonl          Machine-readable newline-delimited JSON events
%     - batch_config_snapshot.json  Resolved batch configuration snapshot
%     - batch_manifest.csv          Incrementally checkpointed after every run
%     - errors/run_<idx>_<tag>.txt  Full extended stack trace & runSpec on failures

    properties (SetAccess = private)
        Enabled         (1,1) logical = true
        OutputDir       char = ''
        LogPath         char = ''
        JsonlPath       char = ''
        ConfigSnapPath  char = ''
        ManifestPath    char = ''
        ErrorsDir       char = ''
        StartTic        uint64
        RunResults      struct
    end

    methods
        function obj = BatchLog(cfg, normRuns, execGroups, effWorkers)
            obj.Enabled   = ~isfield(cfg, 'enableBatchLog') || logical(cfg.enableBatchLog);
            obj.OutputDir = cfg.outputDir;
            obj.StartTic  = tic;

            if ~obj.Enabled
                return;
            end
            if ~exist(obj.OutputDir, 'dir')
                mkdir(obj.OutputDir);
            end

            obj.LogPath        = fullfile(obj.OutputDir, 'batch.log');
            obj.JsonlPath      = fullfile(obj.OutputDir, 'batch_events.jsonl');
            obj.ConfigSnapPath = fullfile(obj.OutputDir, 'batch_config_snapshot.json');
            obj.ManifestPath   = fullfile(obj.OutputDir, 'batch_manifest.csv');
            obj.ErrorsDir      = fullfile(obj.OutputDir, 'errors');

            % Initialize live manifest state with all queued runs as PENDING
            nRuns = numel(normRuns);
            obj.RunResults = repmat(batch_sim.Config.emptyResult(), nRuns, 1);
            for k = 1:nRuns
                obj.RunResults(k).index    = k;
                obj.RunResults(k).maneuver = normRuns{k}.maneuver;
                obj.RunResults(k).tag      = normRuns{k}.tag;
                obj.RunResults(k).status   = 'PENDING';
            end

            obj.writeConfigSnapshot(cfg);
            obj.writeSessionHeader(cfg, normRuns, execGroups, effWorkers);
            obj.checkpointManifest();
        end

        function recordEvent(obj, ev)
            if ~obj.Enabled || ~isstruct(ev) || ~isfield(ev, 'type')
                return;
            end

            tsIso   = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
            tsShort = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
            elapsed = toc(obj.StartTic);
            wLbl    = '[S1]';
            if isfield(ev, 'workerLabel') && ~isempty(ev.workerLabel)
                wLbl = char(ev.workerLabel);
            end

            memStr = '';
            if isfield(ev, 'mem') && isstruct(ev.mem)
                memStr = batch_sim.BatchLog.formatMemTag(ev.mem);
            end

            switch ev.type
                case {'worker_boot', 'worker_ready', 'group_done', 'run_info', 'ram_wait', 'rapid_build_start', 'rapid_build_done'}
                    obj.appendLogLine(sprintf('[%s] %-4s %-17s %s%s', ...
                        tsShort, wLbl, upper(ev.type), char(ev.message), memStr));

                case 'rapid_build_progress'
                    pctTxt = '';
                    if isfield(ev, 'pct') && ~isnan(ev.pct)
                        pctTxt = sprintf(' (%d%%)', round(ev.pct));
                    end
                    obj.appendLogLine(sprintf('[%s] %-4s BUILD_PROG        %s%s | elapsed=%.0fs', ...
                        tsShort, wLbl, char(ev.message), pctTxt, ev.elapsed_s));

                case 'run_progress'
                    if isfield(ev, 'pct') && ~isnan(ev.pct)
                        obj.appendLogLine(sprintf('[%s] %-4s RUN_PROG     #%02d %d%% (t=%.2f/%.2fs) | elapsed=%.0fs', ...
                            tsShort, wLbl, ev.index, round(ev.pct), ev.simTime, ev.stopTime, ev.elapsed_s));
                    else
                        phaseTxt = 'running';
                        if isfield(ev, 'phase') && ~isempty(ev.phase), phaseTxt = char(ev.phase); end
                        obj.appendLogLine(sprintf('[%s] %-4s RUN_PROG     #%02d %s | elapsed=%.0fs', ...
                            tsShort, wLbl, ev.index, phaseTxt, ev.elapsed_s));
                    end

                case 'run_start'
                    if isfield(ev, 'index') && ev.index >= 1 && ev.index <= numel(obj.RunResults)
                        obj.RunResults(ev.index).status = 'RUNNING';
                        if isfield(ev, 'tweaks')
                            obj.RunResults(ev.index).tweaksDesc = char(ev.tweaks);
                        end
                        obj.checkpointManifest();
                    end
                    modeStr = '';
                    if isfield(ev, 'simMode') && ~isempty(ev.simMode)
                        modeStr = [' [' char(ev.simMode) ']'];
                    end
                    twStr = '';
                    if isfield(ev, 'tweaks') && ~isempty(ev.tweaks)
                        twStr = [' | ' char(ev.tweaks)];
                    end
                    obj.appendLogLine(sprintf('[%s] %-4s START        #%02d %s (%s)%s%s%s', ...
                        tsShort, wLbl, ev.index, ev.maneuver, ev.tag, modeStr, twStr, memStr));

                case 'run_warn'
                    obj.appendLogLine(sprintf('[%s] %-4s WARN         #%02d %s%s', ...
                        tsShort, wLbl, ev.index, char(ev.message), memStr));

                case 'run_done'
                    if isfield(ev, 'index') && ev.index >= 1 && ev.index <= numel(obj.RunResults)
                        r = obj.RunResults(ev.index);
                        r.status       = 'OK';
                        r.simEndTime_s = ev.simEndTime_s;
                        r.wallTime_s   = ev.wallTime_s;
                        r.numElements  = ev.numElements;
                        r.fileSizeMB   = ev.fileSizeMB;
                        if isfield(ev, 'fastRestartUsed'), r.fastRestartUsed = ev.fastRestartUsed; end
                        if isfield(ev, 'simMode'),         r.simMode         = char(ev.simMode); end
                        if isfield(ev, 'configMode'),      r.configMode      = char(ev.configMode); end
                        if isfield(ev, 'tweaksDesc'),      r.tweaksDesc      = char(ev.tweaksDesc); end
                        if isfield(ev, 'matFile'),         r.matFile         = char(ev.matFile); end
                        if isfield(ev, 'message'),         r.message         = char(ev.message); end
                        obj.RunResults(ev.index) = r;
                        obj.checkpointManifest();
                    end
                    modeStr = '';
                    if isfield(ev, 'simMode') && strcmpi(char(ev.simMode), 'rapid-accelerator')
                        modeStr = ' [RA]';
                    elseif isfield(ev, 'fastRestartUsed') && ev.fastRestartUsed
                        modeStr = ' [FR]';
                    end
                    srcStr = '';
                    if isfield(ev, 'outSource') && ~isempty(ev.outSource)
                        srcStr = [' src=' char(ev.outSource)];
                    end
                    obj.appendLogLine(sprintf('[%s] %-4s OK           #%02d %s (%s)%s | t_end=%.2fs | wall=%.1fs | %.2f MB%s%s', ...
                        tsShort, wLbl, ev.index, ev.maneuver, ev.tag, modeStr, ...
                        ev.simEndTime_s, ev.wallTime_s, ev.fileSizeMB, srcStr, memStr));

                case 'run_skip'
                    if isfield(ev, 'index') && ev.index >= 1 && ev.index <= numel(obj.RunResults)
                        obj.RunResults(ev.index).status  = 'SKIPPED';
                        obj.RunResults(ev.index).message = char(ev.message);
                        obj.checkpointManifest();
                    end
                    obj.appendLogLine(sprintf('[%s] %-4s SKIP         #%02d %s (%s) | %s', ...
                        tsShort, wLbl, ev.index, ev.maneuver, ev.tag, char(ev.message)));

                case 'run_fail'
                    errFile = '';
                    if isfield(ev, 'errorReport') && ~isempty(ev.errorReport)
                        errFile = obj.writeErrorDump(ev, tsShort);
                    end
                    if isfield(ev, 'index') && ev.index >= 1 && ev.index <= numel(obj.RunResults)
                        obj.RunResults(ev.index).status     = 'FAILED';
                        obj.RunResults(ev.index).wallTime_s = ev.wallTime_s;
                        obj.RunResults(ev.index).message    = char(ev.message);
                        obj.checkpointManifest();
                    end
                    errRef = '';
                    if ~isempty(errFile)
                        [~, efName, efExt] = fileparts(errFile);
                        errRef = [' | dump=errors/' efName efExt];
                    end
                    obj.appendLogLine(sprintf('[%s] %-4s FAIL         #%02d %s (%s) | wall=%.1fs | %s%s%s', ...
                        tsShort, wLbl, ev.index, ev.maneuver, ev.tag, ev.wallTime_s, ...
                        char(ev.message), errRef, memStr));

                case 'worker_crash'
                    errFile = obj.writeErrorDump(ev, tsShort);
                    obj.appendLogLine(sprintf('[%s] %-4s WORKER_CRASH %s | dump=%s%s', ...
                        tsShort, wLbl, char(ev.message), errFile, memStr));
            end

            % Append compact structured JSONL line (omitting multi-line errorReport / non-JSON hooks)
            obj.appendJsonlEvent(ev, tsIso, elapsed, wLbl);
        end

        function recordBatchComplete(obj, results, totalWall, manifestPath, zipPath)
            if ~obj.Enabled
                return;
            end
            obj.RunResults = results;
            nOk   = sum(strcmp({results.status}, 'OK'));
            nSkip = sum(strcmp({results.status}, 'SKIPPED'));
            nFail = sum(strcmp({results.status}, 'FAILED'));
            totMB = sum([results.fileSizeMB], 'omitnan');
            mem   = batch_sim.BatchLog.sampleMemory();

            obj.appendLogLine(repmat('-', 1, 78));
            obj.appendLogLine(sprintf('[%s] COMPLETE | wall=%.1fs (%.1fs/run) | OK=%d SKIP=%d FAIL=%d | %.2f MB%s', ...
                char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')), ...
                totalWall, totalWall / max(1, numel(results)), nOk, nSkip, nFail, totMB, ...
                batch_sim.BatchLog.formatMemTag(mem)));
            obj.appendLogLine(sprintf('  Manifest : %s', manifestPath));
            if ~isempty(zipPath)
                obj.appendLogLine(sprintf('  Archive  : %s', zipPath));
            end
            obj.appendLogLine(repmat('=', 1, 78));

            endEv = struct( ...
                'type', 'session_end', ...
                'totalWall_s', totalWall, ...
                'ok', nOk, 'skipped', nSkip, 'failed', nFail, ...
                'totalSizeMB', totMB, 'mem', mem);
            obj.appendJsonlEvent(endEv, char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), totalWall, '[CL]');
        end
    end

    methods (Access = private)
        function writeSessionHeader(obj, cfg, normRuns, execGroups, effWorkers)
            sys = batch_sim.BatchLog.collectSystemInfo();
            mem = batch_sim.BatchLog.sampleMemory();
            usePersist = ~isfield(cfg, 'persistentWorkerCache') || logical(cfg.persistentWorkerCache);
            cacheMode  = 'pid';
            if usePersist
                if isfield(cfg, 'cleanWorkerCache') && logical(cfg.cleanWorkerCache)
                    cacheMode = 'slots(clean)';
                else
                    cacheMode = 'slots';
                end
            end
            simModeStr = 'normal';
            if isfield(cfg, 'simulationMode') && ~isempty(cfg.simulationMode)
                simModeStr = char(cfg.simulationMode);
            end
            stgLoadSec = batch_sim.ResourceGate.resolveLoadStaggerSec(cfg, effWorkers);
            stgCompile = ~isfield(cfg, 'staggerCompile') || logical(cfg.staggerCompile);
            minCommitGB = 0;
            if isfield(cfg, 'minFreeCommitGB') && ~isempty(cfg.minFreeCommitGB)
                minCommitGB = double(cfg.minFreeCommitGB(1));
            end
            lines = { ...
                repmat('=', 1, 78); ...
                sprintf('SSVT_FSAE sm_car Batch Log | Started: %s', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'))); ...
                repmat('-', 1, 78); ...
                sprintf('Host     : %s | OS: %s | MATLAB: %s | PID: %d', sys.host, sys.os, sys.matlabRelease, sys.pid); ...
                sprintf('Git      : %s', sys.gitInfo); ...
                sprintf('Memory   : %s', regexprep(strtrim(batch_sim.BatchLog.formatMemTag(mem)), '^\|\s*', '')); ...
                sprintf('Settings : runs=%d | groups=%d | workers=%d | mode=%s | fastRestart=%d | lowMem=%d | cache=%s | mat=%s | zip=%d', ...
                    numel(normRuns), numel(execGroups), effWorkers, simModeStr, ...
                    logical(cfg.useFastRestart), logical(cfg.lowMemoryMode), cacheMode, cfg.matVersion, logical(cfg.createZip)); ...
                sprintf('RAMGuard : staggerLoad=%ds | staggerCompile=%d | minFreeCommitGB=%.1f', ...
                    round(stgLoadSec), stgCompile, minCommitGB); ...
                sprintf('OutputDir: %s', cfg.outputDir); ...
                repmat('-', 1, 78) ...
            };
            for k = 1:numel(lines)
                obj.appendLogLine(lines{k});
            end

            startEv = struct( ...
                'type', 'session_start', ...
                'host', sys.host, 'matlabRelease', sys.matlabRelease, 'git', sys.gitInfo, ...
                'totalRuns', numel(normRuns), 'totalGroups', numel(execGroups), ...
                'numWorkers', effWorkers, 'simulationMode', simModeStr, ...
                'useFastRestart', logical(cfg.useFastRestart), ...
                'staggerLoadSec', stgLoadSec, 'staggerCompile', stgCompile, ...
                'minFreeCommitGB', minCommitGB, ...
                'lowMemoryMode', logical(cfg.lowMemoryMode), ...
                'persistentWorkerCache', usePersist, 'mem', mem);
            obj.appendJsonlEvent(startEv, char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), 0, '[CL]');
        end

        function writeConfigSnapshot(obj, cfg)
            try
                snap = batch_sim.BatchLog.sanitizeForJson(cfg);
                jsonTxt = jsonencode(snap, 'PrettyPrint', true);
                fid = fopen(obj.ConfigSnapPath, 'w');
                if fid ~= -1
                    fwrite(fid, jsonTxt, 'char');
                    fclose(fid);
                end
            catch
            end
        end

        function checkpointManifest(obj)
            % Atomic write so batch_manifest.csv is always valid even if killed mid-run
            try
                tbl = struct2table(obj.RunResults, 'AsArray', true);
                tmpPath = [obj.ManifestPath '.tmp.csv'];
                writetable(tbl, tmpPath);
                movefile(tmpPath, obj.ManifestPath, 'f');
            catch
            end
        end

        function errPath = writeErrorDump(obj, ev, tsShort)
            errPath = '';
            try
                if ~exist(obj.ErrorsDir, 'dir')
                    mkdir(obj.ErrorsDir);
                end
                idx = 0;
                if isfield(ev, 'index') && ~isempty(ev.index)
                    idx = ev.index;
                end
                tagStr = 'worker';
                if isfield(ev, 'tag') && ~isempty(ev.tag)
                    tagStr = regexprep(char(ev.tag), '[^a-zA-Z0-9]+', '_');
                end
                errPath = fullfile(obj.ErrorsDir, sprintf('run_%02d_%s_error.txt', idx, tagStr));
                fid = fopen(errPath, 'w');
                if fid == -1
                    errPath = '';
                    return;
                end
                cGuard = onCleanup(@() fclose(fid)); %#ok<NASGU>
                fprintf(fid, '==============================================================================\n');
                fprintf(fid, 'sm_car Batch Failure Diagnostic Report\n');
                fprintf(fid, 'Timestamp : %s\n', tsShort);
                if isfield(ev, 'workerLabel'), fprintf(fid, 'Worker    : %s', char(ev.workerLabel)); end
                if isfield(ev, 'workerPid'),   fprintf(fid, ' (PID %d)', ev.workerPid); end
                fprintf(fid, '\n');
                if isfield(ev, 'maneuver'),    fprintf(fid, 'Run       : #%02d | %s (%s)\n', idx, char(ev.maneuver), char(ev.tag)); end
                if isfield(ev, 'mem') && isstruct(ev.mem)
                    fprintf(fid, 'Memory    : %s\n', regexprep(strtrim(batch_sim.BatchLog.formatMemTag(ev.mem)), '^\|\s*', ''));
                end
                if isfield(ev, 'errorId') && ~isempty(ev.errorId)
                    fprintf(fid, 'Error ID  : %s\n', char(ev.errorId));
                end
                fprintf(fid, '==============================================================================\n\n');
                if isfield(ev, 'errorReport') && ~isempty(ev.errorReport)
                    fprintf(fid, '--- EXTENDED MATLAB/SIMULINK ERROR REPORT ---\n%s\n\n', char(ev.errorReport));
                elseif isfield(ev, 'message')
                    fprintf(fid, '--- ERROR MESSAGE ---\n%s\n\n', char(ev.message));
                end
                if isfield(ev, 'runSpec') && isstruct(ev.runSpec)
                    fprintf(fid, '--- RUN SPEC SNAPSHOT ---\n%s\n', ...
                        jsonencode(batch_sim.BatchLog.sanitizeForJson(ev.runSpec), 'PrettyPrint', true));
                end
            catch
                errPath = '';
            end
        end

        function appendLogLine(obj, lineTxt)
            try
                fid = fopen(obj.LogPath, 'a');
                if fid ~= -1
                    fprintf(fid, '%s\n', lineTxt);
                    fclose(fid);
                end
            catch
            end
        end

        function appendJsonlEvent(obj, ev, tsIso, elapsed, wLbl)
            try
                rec = struct('ts', tsIso, 'elapsed_s', round(elapsed, 2), 'worker', wLbl);
                skipFields = {'errorReport', 'runSpec', 'workerLabel'};
                fns = fieldnames(ev);
                for k = 1:numel(fns)
                    fn = fns{k};
                    if any(strcmp(skipFields, fn))
                        continue;
                    end
                    rec.(fn) = batch_sim.BatchLog.sanitizeForJson(ev.(fn));
                end
                line = jsonencode(rec);
                fid = fopen(obj.JsonlPath, 'a');
                if fid ~= -1
                    fprintf(fid, '%s\n', line);
                    fclose(fid);
                end
            catch
            end
        end
    end

    methods (Static)
        function mem = sampleMemory()
            % Fast (<1 ms) process & system RAM snapshot (Windows + Linux)
            mem = struct('procUsedGB', NaN, 'sysFreeGB', NaN, 'sysTotalGB', NaN, 'commitAvailGB', NaN);
            try
                if ispc
                    [u, s] = memory;
                    mem.procUsedGB    = round(u.MemUsedMATLAB / (1024^3), 2);
                    mem.sysFreeGB     = round(s.PhysicalMemory.Available / (1024^3), 2);
                    mem.sysTotalGB    = round(s.PhysicalMemory.Total / (1024^3), 2);
                    mem.commitAvailGB = round(s.SystemMemory.Available / (1024^3), 2);
                elseif isunix && exist('/proc/meminfo', 'file') == 2
                    txt = fileread('/proc/meminfo');
                    mTot = regexp(txt, 'MemTotal:\s+(\d+)', 'tokens', 'once');
                    mAv  = regexp(txt, 'MemAvailable:\s+(\d+)', 'tokens', 'once');
                    if ~isempty(mTot), mem.sysTotalGB = round(str2double(mTot{1}) / (1024^2), 2); end
                    if ~isempty(mAv),  mem.sysFreeGB  = round(str2double(mAv{1})  / (1024^2), 2); end
                    if exist('/proc/self/status', 'file') == 2
                        st = fileread('/proc/self/status');
                        mRss = regexp(st, 'VmRSS:\s+(\d+)', 'tokens', 'once');
                        if ~isempty(mRss), mem.procUsedGB = round(str2double(mRss{1}) / (1024^2), 2); end
                    end
                end
            catch
            end
        end

        function tag = formatMemTag(mem)
            tag = '';
            if ~isstruct(mem)
                return;
            end
            parts = {};
            if isfield(mem, 'procUsedGB') && ~isnan(mem.procUsedGB)
                parts{end+1} = sprintf('proc=%.2fGB', mem.procUsedGB); %#ok<AGROW>
            end
            if isfield(mem, 'sysFreeGB') && ~isnan(mem.sysFreeGB)
                parts{end+1} = sprintf('free=%.2fGB', mem.sysFreeGB); %#ok<AGROW>
            end
            if isfield(mem, 'commitAvailGB') && ~isnan(mem.commitAvailGB)
                parts{end+1} = sprintf('commitFree=%.2fGB', mem.commitAvailGB); %#ok<AGROW>
            end
            if ~isempty(parts)
                tag = [' | ' strjoin(parts, ' ')];
            end
        end

        function sys = collectSystemInfo()
            sys = struct('host', 'unknown', 'os', computer, ...
                'matlabRelease', ['R' version('-release')], 'pid', 0, 'gitInfo', 'unavailable');
            try
                if ispc
                    sys.host = getenv('COMPUTERNAME');
                else
                    [~, h] = system('hostname');
                    sys.host = strtrim(h);
                end
            catch
            end
            try
                sys.pid = feature('getpid'); %#ok<FEATGPID>
            catch
            end
            try
                [st, out] = system('git rev-parse --abbrev-ref HEAD && git rev-parse --short HEAD');
                if st == 0
                    toks = strsplit(strtrim(out));
                    if numel(toks) >= 2
                        sys.gitInfo = sprintf('%s @ %s', toks{1}, toks{2});
                    end
                end
            catch
            end
        end

        function txt = formatException(ME)
            % Full extended report plus explicit cause identifier list for troubleshooting
            try
                txt = getReport(ME, 'extended', 'hyperlinks', 'off');
            catch
                txt = ME.message;
            end
            try
                if ~isempty(ME.cause)
                    cLines = {'', '--- CAUSE IDENTIFIERS ---'};
                    for k = 1:numel(ME.cause)
                        c = ME.cause{k};
                        cLines{end+1} = sprintf('  [%d] %s: %s', k, c.identifier, c.message); %#ok<AGROW>
                    end
                    txt = [txt newline strjoin(cLines, newline)];
                end
            catch
            end
        end

        function out = sanitizeForJson(val)
            if isa(val, 'function_handle')
                out = ['@' func2str(val)];
            elseif isstruct(val)
                if numel(val) == 1
                    out = struct();
                    fns = fieldnames(val);
                    for k = 1:numel(fns)
                        out.(fns{k}) = batch_sim.BatchLog.sanitizeForJson(val.(fns{k}));
                    end
                else
                    out = cell(size(val));
                    for k = 1:numel(val)
                        out{k} = batch_sim.BatchLog.sanitizeForJson(val(k));
                    end
                end
            elseif iscell(val)
                out = cellfun(@batch_sim.BatchLog.sanitizeForJson, val, 'UniformOutput', false);
            else
                out = val;
            end
        end
    end
end

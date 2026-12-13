classdef Monitor < handle
%BATCH_SIM.MONITOR Live progress.json polling, stop flags, batch.log,
%   incremental manifest.csv, and per-run error capture.

    properties
        outputDir    char
        logPath      char
        manifestPath char
        metricsPath  char
        errorsDir    char
    end

    properties (Access = private)
        logFid        double = -1
        lastPrintTime containers.Map
        lastSimTime   containers.Map
        simStartWall  containers.Map
        simStartT     containers.Map
    end

    methods
        function obj = Monitor(cfg)
            obj.outputDir    = cfg.outputDir;
            obj.logPath      = fullfile(cfg.outputDir, 'batch.log');
            obj.manifestPath = fullfile(cfg.outputDir, 'manifest.csv');
            obj.metricsPath  = fullfile(cfg.outputDir, 'metrics.csv');
            obj.errorsDir    = fullfile(cfg.outputDir, 'errors');
            obj.lastPrintTime = containers.Map('KeyType', 'char', 'ValueType', 'double');
            obj.lastSimTime   = containers.Map('KeyType', 'char', 'ValueType', 'double');
            obj.simStartWall  = containers.Map('KeyType', 'char', 'ValueType', 'double');
            obj.simStartT     = containers.Map('KeyType', 'char', 'ValueType', 'double');

            if ~isfolder(obj.outputDir), mkdir(obj.outputDir); end
            if ~isfolder(obj.errorsDir), mkdir(obj.errorsDir); end

            batch_sim.Config.save(cfg, fullfile(obj.outputDir, 'config_snapshot.json'));

            obj.logFid = fopen(obj.logPath, 'a');
            obj.log('=== sm_car Batch v2 started | runs=%d | mode=%s | workers=%d | outputMode=%s ===', ...
                numel(cfg.runs), cfg.mode, cfg.workers, cfg.outputMode);
            obj.log('Output directory: %s', obj.outputDir);
        end

        function delete(obj)
            obj.close();
        end

        function close(obj)
            if obj.logFid ~= -1
                try fclose(obj.logFid); catch, end
                obj.logFid = -1;
            end
        end

        function log(obj, fmt, varargin)
            %LOG Print message to console and append timestamped line to batch.log.
            msg = sprintf(fmt, varargin{:});
            ts  = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
            fprintf('[%s] %s\n', ts, msg);
            if obj.logFid ~= -1
                fprintf(obj.logFid, '[%s] %s\n', ts, msg);
            end
        end

        function prog = pollProgress(obj, workerId, runSpec, runWorkDir, targetStopTime, wallElapsedS, minIntervalS)
            %POLLPROGRESS Read progress.json and print rate-limited live worker status line.
            if nargin < 7, minIntervalS = 4.0; end
            prog = batch_sim.Monitor.readProgress(runWorkDir);
            if isempty(prog)
                return;
            end
            key = sprintf('W%d_R%d', workerId, runSpec.index);
            if ~isKey(obj.simStartWall, key) || (obj.simStartT(key) <= 1e-4 && prog.t > 1e-4)
                obj.simStartWall(key) = wallElapsedS;
                obj.simStartT(key)    = prog.t;
            end
            nowS = wallElapsedS;
            prevWall = -inf;
            prevSim  = -inf;
            if isKey(obj.lastPrintTime, key)
                prevWall = obj.lastPrintTime(key);
                prevSim  = obj.lastSimTime(key);
            end
            if (nowS - prevWall) < minIntervalS || abs(prog.t - prevSim) < 1e-3
                return;
            end
            obj.lastPrintTime(key) = nowS;
            obj.lastSimTime(key)   = prog.t;

            if isfinite(targetStopTime) && targetStopTime > 0
                stopStr = sprintf('%.0fs', targetStopTime);
                dtSim  = prog.t - obj.simStartT(key);
                dtWall = wallElapsedS - obj.simStartWall(key);
                if dtSim > 0.25 && dtWall > 0.25
                    etaS = max(0, dtWall * (targetStopTime - prog.t) / dtSim);
                    etaStr = batch_sim.Monitor.fmtDuration(etaS);
                else
                    etaStr = '--:--';
                end
            else
                stopStr = '?';
                etaStr  = '--:--';
            end

            if prog.dist >= 9999
                distStr = '--';
            else
                distStr = sprintf('%.0fm', prog.dist);
            end
            lapVal = prog.nLap;
            if lapVal >= 9999, lapVal = 0; end

            obj.log('[W%d] #%02d %s | t=%.1f/%s | %s | Lap %.0f | ETA %s', ...
                workerId, runSpec.index, runSpec.tag, prog.t, stopStr, distStr, lapVal, etaStr);
        end

        function errPath = recordError(obj, runSpec, errText)
            %RECORDERROR Save full error details/stack trace under errors/.
            fname = sprintf('run_%03d_%s.txt', runSpec.index, ...
                batch_sim.Config.slug(runSpec.tag, 'run'));
            errPath = fullfile(obj.errorsDir, fname);
            fid = fopen(errPath, 'w');
            if fid ~= -1
                c = onCleanup(@() fclose(fid));
                fprintf(fid, '%s\n', errText);
            end
        end

        function updateManifest(obj, records)
            %UPDATEMANIFEST Write incremental manifest.csv atomically.
            if isempty(records), return; end
            n = numel(records);
            runIndex   = zeros(n, 1);
            tag        = strings(n, 1);
            maneuver   = strings(n, 1);
            status     = strings(n, 1);
            wallTimeS  = nan(n, 1);
            endTimeS   = nan(n, 1);
            stopReason = strings(n, 1);
            matFile    = strings(n, 1);
            matMB      = zeros(n, 1);
            errorMsg   = strings(n, 1);

            for i = 1:n
                r = records(i);
                runIndex(i)  = r.runIndex;
                tag(i)       = string(r.tag);
                maneuver(i)  = string(r.maneuver);
                status(i)    = string(r.status);
                wallTimeS(i) = r.wallTimeS;
                matFile(i)   = string(r.matFile);
                matMB(i)     = round(double(r.matBytes) / (1024^2), 3);
                errorMsg(i)  = string(r.errorMsg);
                if isstruct(r.metrics)
                    if isfield(r.metrics, 'endTime'),    endTimeS(i)   = double(r.metrics.endTime); end
                    if isfield(r.metrics, 'stopReason'), stopReason(i) = string(r.metrics.stopReason); end
                end
            end

            tbl = table(runIndex, tag, maneuver, status, wallTimeS, endTimeS, ...
                stopReason, matMB, matFile, errorMsg);
            tmp = fullfile(obj.outputDir, '.manifest.tmp.csv');
            writetable(tbl, tmp);
            movefile(tmp, obj.manifestPath, 'f');
        end

        function updateMetrics(obj, records, runs)
            %UPDATEMETRICS Write incremental metrics.csv atomically.
            if isempty(records), return; end
            tmp = fullfile(obj.outputDir, '.metrics.tmp.csv');
            batch_sim.Outputs.writeMetricsCsv(tmp, records, runs);
            movefile(tmp, obj.metricsPath, 'f');
        end
    end

    methods (Static)
        function p = requestStopNow(outputDir)
            %REQUESTSTOPNOW Drop stop_now.flag to gracefully halt active runs immediately.
            p = batch_sim.Monitor.writeFlag(outputDir, 'stop_now.flag');
        end

        function p = requestStopLap(outputDir)
            %REQUESTSTOPLAP Drop stop_lap.flag to finish current lap then stop cleanly.
            p = batch_sim.Monitor.writeFlag(outputDir, 'stop_lap.flag');
        end

        function tf = hasStopNow(dirPath, checkParent)
            if nargin < 2, checkParent = true; end
            tf = isfile(fullfile(dirPath, 'stop_now.flag')) || ...
                 (checkParent && isfile(fullfile(fileparts(dirPath), 'stop_now.flag')));
        end

        function tf = hasStopLap(dirPath, checkParent)
            if nargin < 2, checkParent = true; end
            tf = isfile(fullfile(dirPath, 'stop_lap.flag')) || ...
                 (checkParent && isfile(fullfile(fileparts(dirPath), 'stop_lap.flag')));
        end

        function prog = readProgress(runWorkDir)
            %READPROGRESS Safely parse <runWorkDir>/progress.json written by BatchControlFcn.
            prog = [];
            pFile = fullfile(runWorkDir, 'progress.json');
            if ~isfile(pFile), return; end
            try
                txt = strtrim(fileread(pFile));
                if isempty(txt) || txt(end) ~= '}', return; end
                s = jsondecode(txt);
                if isstruct(s) && isfield(s, 't') && isfield(s, 'dist') && isfield(s, 'nLap')
                    prog = struct('t', double(s.t), 'dist', double(s.dist), 'nLap', double(s.nLap));
                end
            catch
            end
        end

        function str = fmtDuration(sec)
            sec = max(0, round(double(sec)));
            m = floor(sec / 60);
            s = mod(sec, 60);
            if m >= 60
                h = floor(m / 60);
                m = mod(m, 60);
                str = sprintf('%d:%02d:%02d', h, m, s);
            else
                str = sprintf('%02d:%02d', m, s);
            end
        end
    end

    methods (Static, Access = private)
        function p = writeFlag(outputDir, flagName)
            if ~isfolder(outputDir), mkdir(outputDir); end
            p = fullfile(outputDir, flagName);
            fid = fopen(p, 'w');
            if fid ~= -1
                c = onCleanup(@() fclose(fid));
                fprintf(fid, '%s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
            end
        end
    end
end

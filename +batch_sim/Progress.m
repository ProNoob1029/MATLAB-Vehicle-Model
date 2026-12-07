classdef Progress < handle
%BATCH_SIM.PROGRESS Live terminal TUI progress tracker (serial + DataQueue parallel).
%   Lives on the client process. Workers only receive a lightweight
%   parallel.pool.DataQueue handle and emit small event structs via
%   batch_sim.Progress.emit(sink, ev).

    properties (SetAccess = private)
        TotalRuns      (1,1) double = 0
        TotalGroups    (1,1) double = 0
        NumWorkers     (1,1) double = 1
        CompletedRuns  (1,1) double = 0
        OkRuns         (1,1) double = 0
        FailedRuns     (1,1) double = 0
        SkippedRuns    (1,1) double = 0
        TotalSizeMB    (1,1) double = 0
        StartTic       uint64
        UseColor       (1,1) logical = false
        LogSink         = []
        ManeuverRates   = []
        RapidTargetDirs = []
    end

    methods
        function obj = Progress(totalRuns, totalGroups, numWorkers, batchLog)
            obj.TotalRuns       = max(1, double(totalRuns));
            obj.TotalGroups     = max(1, double(totalGroups));
            obj.NumWorkers      = max(1, double(numWorkers));
            obj.StartTic        = tic;
            obj.UseColor        = batch_sim.Progress.detectColorSupport();
            obj.ManeuverRates   = containers.Map('KeyType', 'char', 'ValueType', 'double');
            obj.RapidTargetDirs = containers.Map('KeyType', 'char', 'ValueType', 'char');
            if nargin >= 4 && ~isempty(batchLog)
                obj.LogSink = batchLog;
            end
        end

        function seedRapidRates(obj, execGroups)
            % Pre-seeds Rapid Accelerator ETA rates persisted in rapid_meta.json
            % and maps targetKey -> targetDir for live rate persistence on run_done.
            for g = 1:numel(execGroups)
                grp = execGroups{g};
                if ~isfield(grp, 'useRapidAccel') || ~logical(grp.useRapidAccel) || ...
                        ~isfield(grp, 'rapidTarget') || ~isstruct(grp.rapidTarget)
                    continue;
                end
                rt = grp.rapidTarget;
                tKey = '';
                if isfield(rt, 'targetKey') && ~isempty(rt.targetKey)
                    tKey = char(rt.targetKey);
                end
                if ~isempty(tKey) && isfield(rt, 'targetDir') && ~isempty(rt.targetDir)
                    obj.RapidTargetDirs(tKey) = char(rt.targetDir);
                end
                if isfield(rt, 'secPerSimSec') && isnumeric(rt.secPerSimSec) && ...
                        isscalar(rt.secPerSimSec) && isfinite(rt.secPerSimSec) && rt.secPerSimSec > 0
                    rate = double(rt.secPerSimSec);
                    if ~isempty(tKey)
                        obj.ManeuverRates([tKey '|rapid']) = rate;
                    end
                    if isfield(rt, 'fingerprint') && isstruct(rt.fingerprint) && ...
                            isfield(rt.fingerprint, 'maneuver') && ~isempty(rt.fingerprint.maneuver)
                        obj.ManeuverRates([lower(strtrim(char(rt.fingerprint.maneuver))) '|rapid']) = rate;
                    end
                    for k = 1:numel(grp.runs)
                        rawM = lower(strtrim(char(grp.runs{k}.maneuver)));
                        if ~isempty(rawM)
                            obj.ManeuverRates([rawM '|rapid']) = rate;
                        end
                    end
                end
            end
        end

        function resetTimer(obj)
            obj.StartTic = tic;
        end

        function printBanner(obj, cfg, execGroups)
            obj.TotalGroups = numel(execGroups);
            rule = repmat('=', 1, 76);
            fprintf('\n%s\n', obj.c('dim', rule));
            fprintf(' %s  %s\n', ...
                obj.c('bold_cyan', 'SSVT_FSAE sm_car Batch Runner'), ...
                obj.c('dim', sprintf('| %s', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')))));
            fprintf('%s\n', obj.c('dim', repmat('-', 1, 76)));

            simModeStr = 'normal';
            if isfield(cfg, 'simulationMode') && ~isempty(cfg.simulationMode)
                simModeStr = char(cfg.simulationMode);
            end
            frTxt  = batch_sim.Progress.onOff(cfg.useFastRestart);
            lmTxt  = batch_sim.Progress.onOff(cfg.lowMemoryMode);
            zipTxt = batch_sim.Progress.onOff(cfg.createZip);
            stgLoadTxt = batch_sim.ResourceGate.describeLoadStagger(cfg, obj.NumWorkers);
            stgCmpTxt  = batch_sim.ResourceGate.describeCompileGate(cfg, obj.NumWorkers);
            cacheTxt = 'pid';
            if ~isfield(cfg, 'persistentWorkerCache') || logical(cfg.persistentWorkerCache)
                if isfield(cfg, 'cleanWorkerCache') && logical(cfg.cleanWorkerCache)
                    cacheTxt = 'slots(clean)';
                else
                    cacheTxt = 'slots';
                end
            end
            hasSteal = any(cellfun(@(g) isfield(g, 'workStealing') && logical(g.workStealing), execGroups));
            if hasSteal
                grpUnitTxt = sprintf('%d task(s) [work-stealing]', obj.TotalGroups);
            else
                grpUnitTxt = sprintf('%d group(s)', obj.TotalGroups);
            end
            fprintf('  Runs     : %s across %s | Workers: %s | Mode: %s | FR: %s\n', ...
                obj.c('bold', sprintf('%d', obj.TotalRuns)), grpUnitTxt, ...
                obj.c('bold_cyan', sprintf('%d', obj.NumWorkers)), ...
                obj.c('bold', simModeStr), frTxt);
            fprintf('  Settings : lowMem=%s | cache=%s | loadStagger=%s | compileGate=%s | mat=%s | zip=%s\n', ...
                lmTxt, cacheTxt, stgLoadTxt, stgCmpTxt, cfg.matVersion, zipTxt);
            fprintf('  Output   : %s\n', cfg.outputDir);

            % Compact queue preview (cap at 20 lines to avoid flooding huge sweeps)
            fprintf('%s\n', obj.c('dim', repmat('-', 1, 76)));
            fprintf('  %s\n', obj.c('bold', 'Run Queue Preview:'));
            shown = 0;
            for g = 1:numel(execGroups)
                grp = execGroups{g};
                grpModeFlag = '';
                if isfield(grp, 'useRapidAccel') && logical(grp.useRapidAccel)
                    if isfield(grp, 'workStealing') && logical(grp.workStealing)
                        grpModeFlag = ' [RA steal]';
                    else
                        grpModeFlag = ' [RA group]';
                    end
                elseif cfg.useFastRestart && grp.allowFastRestart && numel(grp.indices) > 1
                    grpModeFlag = ' [FR group]';
                end
                for k = 1:numel(grp.indices)
                    shown = shown + 1;
                    if shown <= 20
                        r = grp.runs{k};
                        tweakHint = batch_sim.Progress.summarizeRunTweaks(r);
                        if ~isempty(tweakHint)
                            tweakHint = [' | ' tweakHint];
                        end
                        grpTag = sprintf('G%d', g);
                        if k == 1 && ~isempty(grpModeFlag)
                            grpTag = [grpTag grpModeFlag]; %#ok<AGROW>
                        end
                        fprintf('    #%02d  %-26s  %-16s  %s%s\n', ...
                            grp.indices(k), r.maneuver, r.tag, obj.c('dim', grpTag), tweakHint);
                    end
                end
            end
            if shown > 20
                fprintf('    %s\n', obj.c('dim', sprintf('... and %d more run(s)', shown - 20)));
            end
            fprintf('%s\n\n', obj.c('dim', rule));
        end

        function handleEvent(obj, ev)
            if ~isstruct(ev) || ~isfield(ev, 'type')
                return;
            end
            % Persist to crash-safe batch.log / JSONL / incremental manifest first
            if ~isempty(obj.LogSink) && isa(obj.LogSink, 'batch_sim.BatchLog')
                obj.LogSink.recordEvent(ev);
            end
            ts = obj.c('dim', ['[' char(datetime('now', 'Format', 'HH:mm:ss')) ']']);
            wTag = obj.formatWorkerTag(ev);

            switch ev.type
                case 'worker_boot'
                    fprintf('%s %s %s\n', ts, wTag, obj.c('dim', ev.message));

                case 'ram_wait'
                    fprintf('%s %s %s %s\n', ts, wTag, obj.c('yellow', '[RAM]'), ev.message);

                case 'rapid_build_start'
                    fprintf('%s %s %s %s\n', ts, wTag, obj.c('bold_cyan', 'BUILD'), ev.message);

                case 'rapid_build_progress'
                    elStr = batch_sim.Progress.fmtDuration(ev.elapsed_s);
                    if isfield(ev, 'pct') && ~isnan(ev.pct)
                        barStr = batch_sim.Progress.miniBar(ev.pct, 20);
                        fprintf('%s %s %s [%s] %3d%% | %s | elapsed %s\n', ...
                            ts, wTag, obj.c('cyan', 'BUILD'), obj.c('cyan', barStr), ...
                            round(ev.pct), ev.message, elStr);
                    else
                        fprintf('%s %s %s %s | elapsed %s\n', ...
                            ts, wTag, obj.c('cyan', 'BUILD'), ev.message, elStr);
                    end

                case 'rapid_build_done'
                    fprintf('%s %s %s %s\n', ts, wTag, obj.c('bold_green', 'READY'), ev.message);

                case 'worker_ready'
                    fprintf('%s %s %s\n', ts, wTag, obj.c('cyan', ev.message));

                case 'run_start'
                    modeStr = '';
                    if isfield(ev, 'simMode') && ~isempty(ev.simMode)
                        modeStr = [' [' ev.simMode ']'];
                    end
                    tweakStr = '';
                    if isfield(ev, 'tweaks') && ~isempty(ev.tweaks)
                        tweakStr = [' | ' ev.tweaks];
                    end
                    fprintf('%s %s %s [%02d/%02d] %s (%s)%s%s\n', ...
                        ts, wTag, obj.c('bold_cyan', 'START'), ...
                        ev.index, obj.TotalRuns, ev.maneuver, ev.tag, modeStr, tweakStr);

                case 'run_info'
                    fprintf('%s %s       %s\n', ts, wTag, obj.c('dim', ev.message));

                case 'run_progress'
                    obj.printRunProgress(ts, wTag, ev);

                case 'run_warn'
                    fprintf('%s %s %s  [%02d/%02d] %s\n', ...
                        ts, wTag, obj.c('yellow', 'WARN'), ev.index, obj.TotalRuns, ev.message);

                case 'run_done'
                    obj.CompletedRuns = obj.CompletedRuns + 1;
                    obj.OkRuns        = obj.OkRuns + 1;
                    if isfield(ev, 'fileSizeMB') && ~isnan(ev.fileSizeMB)
                        obj.TotalSizeMB = obj.TotalSizeMB + ev.fileSizeMB;
                    end
                    % Cache measured wall-sec per sim-sec so subsequent Rapid runs show ETA
                    % and persist learned Rapid rates back into rapid_meta.json.
                    if isfield(ev, 'maneuver') && isfield(ev, 'simEndTime_s') && isfield(ev, 'wallTime_s') && ...
                            ~isnan(ev.simEndTime_s) && ev.simEndTime_s > 0.5 && ev.wallTime_s > 0
                        isRapidDone = isfield(ev, 'simMode') && strcmpi(char(ev.simMode), 'rapid-accelerator');
                        rawM   = lower(strtrim(char(ev.maneuver)));
                        canonM = lower(strtrim(batch_sim.Maneuvers.canonicalize(ev.maneuver)));
                        suffix = '|normal';
                        if isRapidDone
                            suffix = '|rapid';
                        end
                        rate = ev.wallTime_s / ev.simEndTime_s;
                        mKey = [rawM suffix];
                        if isKey(obj.ManeuverRates, mKey)
                            emaRate = 0.5 * obj.ManeuverRates(mKey) + 0.5 * rate;
                        else
                            emaRate = rate;
                        end
                        obj.ManeuverRates(mKey) = emaRate;
                        obj.ManeuverRates([canonM suffix]) = emaRate;
                        if isRapidDone && isfield(ev, 'rapidTargetKey') && ~isempty(ev.rapidTargetKey)
                            tKey = char(ev.rapidTargetKey);
                            if isKey(obj.RapidTargetDirs, tKey)
                                savedRate = batch_sim.RapidAccel.saveLearnedRate(obj.RapidTargetDirs(tKey), rate);
                                if isfinite(savedRate) && savedRate > 0
                                    emaRate = savedRate;
                                    obj.ManeuverRates(mKey) = emaRate;
                                    obj.ManeuverRates([canonM suffix]) = emaRate;
                                end
                            end
                            obj.ManeuverRates([tKey '|rapid']) = emaRate;
                        end
                    end
                    modeBadge = '';
                    if isfield(ev, 'simMode') && strcmpi(char(ev.simMode), 'rapid-accelerator')
                        modeBadge = [' ' obj.c('bold_cyan', '[RA]')];
                    elseif isfield(ev, 'fastRestartUsed') && ev.fastRestartUsed
                        modeBadge = [' ' obj.c('yellow', '[FR]')];
                    end
                    fprintf('%s %s %s [%02d/%02d] %s (%s)%s | t_end=%.2fs | wall=%s | %.2f MB\n', ...
                        ts, wTag, obj.c('bold_green', 'OK   '), ...
                        ev.index, obj.TotalRuns, ev.maneuver, ev.tag, modeBadge, ...
                        ev.simEndTime_s, batch_sim.Progress.fmtDuration(ev.wallTime_s), ev.fileSizeMB);
                    obj.printProgressBar();

                case 'run_skip'
                    obj.CompletedRuns = obj.CompletedRuns + 1;
                    obj.SkippedRuns   = obj.SkippedRuns + 1;
                    fprintf('%s %s %s [%02d/%02d] %s (%s) | %s\n', ...
                        ts, wTag, obj.c('yellow', 'SKIP '), ...
                        ev.index, obj.TotalRuns, ev.maneuver, ev.tag, ev.message);
                    obj.printProgressBar();

                case 'run_fail'
                    obj.CompletedRuns = obj.CompletedRuns + 1;
                    obj.FailedRuns    = obj.FailedRuns + 1;
                    fprintf(2, '%s %s %s [%02d/%02d] %s (%s) | wall=%s | %s\n', ...
                        ts, wTag, obj.c('bold_red', 'FAIL '), ...
                        ev.index, obj.TotalRuns, ev.maneuver, ev.tag, ...
                        batch_sim.Progress.fmtDuration(ev.wallTime_s), ev.message);
                    obj.printProgressBar();

                case 'group_done'
                    fprintf('%s %s %s\n', ts, wTag, obj.c('dim', ev.message));

                case 'worker_crash'
                    fprintf(2, '%s %s %s %s\n', ts, wTag, obj.c('bold_red', 'CRASH'), ev.message);
            end
        end

        function printSummary(obj, results, totalWall, manifestPath, zipPath)
            nOk      = sum(strcmp({results.status}, 'OK'));
            nSkipped = sum(strcmp({results.status}, 'SKIPPED'));
            nFailed  = sum(strcmp({results.status}, 'FAILED'));
            totMB    = sum([results.fileSizeMB], 'omitnan');
            rule     = repmat('=', 1, 76);

            fprintf('\n%s\n', obj.c('dim', rule));
            fprintf(' %s\n', obj.c('bold_cyan', 'Batch Run Summary'));
            fprintf('%s\n', obj.c('dim', repmat('-', 1, 76)));
            fprintf('  %-4s %-24s %-16s %-7s %-4s %8s %8s %7s\n', ...
                '#', 'Maneuver', 'Tag', 'Status', 'Mode', 't_end', 'Wall', 'Size');
            fprintf('  %s\n', obj.c('dim', repmat('-', 1, 72)));
            for k = 1:numel(results)
                r = results(k);
                stTxt = sprintf('%-7s', r.status);
                if strcmp(r.status, 'OK')
                    stTxt = obj.c('bold_green', stTxt);
                elseif strcmp(r.status, 'FAILED')
                    stTxt = obj.c('bold_red', stTxt);
                else
                    stTxt = obj.c('yellow', stTxt);
                end
                modeStr = 'Norm';
                if isfield(r, 'simMode') && strcmpi(char(r.simMode), 'rapid-accelerator')
                    modeStr = 'RA';
                elseif r.fastRestartUsed
                    modeStr = 'FR';
                elseif strcmp(r.status, 'SKIPPED')
                    modeStr = '-';
                end
                tStr = '-';
                if ~isnan(r.simEndTime_s)
                    tStr = sprintf('%.2fs', r.simEndTime_s);
                end
                wStr = '-';
                if ~isnan(r.wallTime_s)
                    wStr = batch_sim.Progress.fmtDuration(r.wallTime_s);
                end
                szStr = '-';
                if ~isnan(r.fileSizeMB)
                    szStr = sprintf('%.2fMB', r.fileSizeMB);
                end
                manTrunc = batch_sim.Progress.truncate(r.maneuver, 24);
                tagTrunc = batch_sim.Progress.truncate(r.tag, 16);
                fprintf('  %02d   %-24s %-16s %s %-4s %8s %8s %7s\n', ...
                    r.index, manTrunc, tagTrunc, stTxt, modeStr, tStr, wStr, szStr);
            end
            fprintf('%s\n', obj.c('dim', repmat('-', 1, 76)));

            effSecPerRun = totalWall / max(1, numel(results));
            fprintf('  Complete : %s total (%.1f s/run eff.) | %s | %s | %s | %.2f MB\n', ...
                obj.c('bold', batch_sim.Progress.fmtDuration(totalWall)), effSecPerRun, ...
                obj.c('bold_green', sprintf('OK:%d', nOk)), ...
                obj.c('yellow', sprintf('SKIP:%d', nSkipped)), ...
                obj.c('bold_red', sprintf('FAIL:%d', nFailed)), totMB);
            fprintf('  Manifest : %s\n', manifestPath);
            if ~isempty(obj.LogSink) && isa(obj.LogSink, 'batch_sim.BatchLog') && obj.LogSink.Enabled
                fprintf('  Log      : %s\n', obj.LogSink.LogPath);
            end
            if ~isempty(zipPath)
                fprintf('  Archive  : %s\n', zipPath);
            end
            fprintf('%s\n', obj.c('dim', rule));
        end
    end

    methods (Access = private)
        function printRunProgress(obj, ts, wTag, ev)
            elStr = batch_sim.Progress.fmtDuration(ev.elapsed_s);
            hasStop = isfield(ev, 'stopTime') && ~isnan(ev.stopTime) && ev.stopTime > 0;
            isRapid = isfield(ev, 'isRapid') && logical(ev.isRapid);

            if isfield(ev, 'pct') && ~isnan(ev.pct)
                pctVal = min(99, max(0, round(ev.pct)));
                barStr = batch_sim.Progress.miniBar(pctVal, 20);
                etaTxt = '';
                if isfield(ev, 'simTime') && ~isnan(ev.simTime) && ev.simTime > 0.05 && hasStop
                    baseEl = ev.elapsed_s;
                    if isfield(ev, 'simElapsed_s') && ~isnan(ev.simElapsed_s) && ev.simElapsed_s > 1
                        baseEl = ev.simElapsed_s;
                    end
                    remSec = max(0, baseEl * (ev.stopTime - ev.simTime) / ev.simTime);
                    etaTxt = [' | ETA ~' batch_sim.Progress.fmtDuration(remSec)];
                end
                tTxt = '';
                if isfield(ev, 'simTime') && ~isnan(ev.simTime) && hasStop
                    tTxt = sprintf(' | t=%.2f/%.2fs', ev.simTime, ev.stopTime);
                end
                fprintf('%s %s %s [%02d/%02d] [%s] %3d%%%s | elapsed %s%s\n', ...
                    ts, wTag, obj.c('dim', 'PROG '), ev.index, obj.TotalRuns, ...
                    obj.c('cyan', barStr), pctVal, tTxt, elStr, etaTxt);
                return;
            end

            % For Rapid Accelerator runs, use prior measured wall/sim-sec rate when available
            if isRapid && hasStop
                rateVal = NaN;
                if isfield(ev, 'rapidTargetKey') && ~isempty(ev.rapidTargetKey)
                    tRateKey = [char(ev.rapidTargetKey) '|rapid'];
                    if isKey(obj.ManeuverRates, tRateKey)
                        rateVal = obj.ManeuverRates(tRateKey);
                    end
                end
                if isnan(rateVal) && isfield(ev, 'maneuver') && ~isempty(ev.maneuver)
                    rawKey = [lower(strtrim(char(ev.maneuver))) '|rapid'];
                    canonKey = [lower(strtrim(batch_sim.Maneuvers.canonicalize(ev.maneuver))) '|rapid'];
                    if isKey(obj.ManeuverRates, rawKey)
                        rateVal = obj.ManeuverRates(rawKey);
                    elseif isKey(obj.ManeuverRates, canonKey)
                        rateVal = obj.ManeuverRates(canonKey);
                    end
                end
                if ~isnan(rateVal) && rateVal > 0
                    estTot = rateVal * ev.stopTime;
                    if estTot > 0
                        estPct = min(99, max(1, round(100 * ev.elapsed_s / estTot)));
                        remSec = max(0, estTot - ev.elapsed_s);
                        barStr = batch_sim.Progress.miniBar(estPct, 20);
                        fprintf('%s %s %s [%02d/%02d] [%s] ~%2d%% | Rapid est (t=%gs) | elapsed %s | ETA ~%s\n', ...
                            ts, wTag, obj.c('dim', 'PROG '), ev.index, obj.TotalRuns, ...
                            obj.c('cyan', barStr), estPct, ev.stopTime, elStr, ...
                            batch_sim.Progress.fmtDuration(remSec));
                        return;
                    end
                end
            end

            phaseTxt = 'Running...';
            if isfield(ev, 'phase') && ~isempty(ev.phase)
                phaseTxt = char(ev.phase);
            end
            fprintf('%s %s %s [%02d/%02d] %s | elapsed %s\n', ...
                ts, wTag, obj.c('dim', 'PROG '), ev.index, obj.TotalRuns, ...
                obj.c('dim', phaseTxt), elStr);
        end

        function printProgressBar(obj)
            done = obj.CompletedRuns;
            tot  = obj.TotalRuns;
            pct  = min(100, round(100 * done / tot));
            barW = 24;
            nFill = round(barW * done / tot);
            barStr = [repmat('#', 1, nFill), repmat('.', 1, max(0, barW - nFill))];

            elapsed = toc(obj.StartTic);
            if done > 0 && done < tot
                remSec = (elapsed / done) * (tot - done);
                etaStr = ['ETA ~' batch_sim.Progress.fmtDuration(remSec)];
            elseif done >= tot
                etaStr = 'ETA 00:00';
            else
                etaStr = 'ETA --:--';
            end

            fprintf('  %s [%s] %2d/%-2d (%3d%%) | %s %s %s | Elapsed %s | %s\n', ...
                obj.c('dim', 'Progress'), obj.c('cyan', barStr), done, tot, pct, ...
                obj.c('green', sprintf('OK:%d', obj.OkRuns)), ...
                obj.c('yellow', sprintf('SKIP:%d', obj.SkippedRuns)), ...
                obj.c('red', sprintf('FAIL:%d', obj.FailedRuns)), ...
                batch_sim.Progress.fmtDuration(elapsed), etaStr);
        end

        function wTag = formatWorkerTag(obj, ev)
            if isfield(ev, 'workerLabel') && ~isempty(ev.workerLabel)
                lbl = ev.workerLabel;
            else
                lbl = '[S1]';
            end
            wTag = obj.c('cyan', sprintf('%-4s', lbl));
        end

        function out = c(obj, style, txt)
            if ~obj.UseColor || isempty(txt)
                out = txt;
                return;
            end
            esc = char(27);
            switch style
                case 'dim',        code = '90';
                case 'bold',       code = '1';
                case 'cyan',       code = '36';
                case 'bold_cyan',  code = '1;36';
                case 'green',      code = '32';
                case 'bold_green', code = '1;32';
                case 'yellow',     code = '33';
                case 'red',        code = '31';
                case 'bold_red',   code = '1;31';
                otherwise,         out = txt; return;
            end
            out = sprintf('%s[%sm%s%s[0m', esc, code, txt, esc);
        end
    end

    methods (Static)
        function emit(sink, ev)
            if isempty(sink)
                % Minimal standalone fallback if runGroup is invoked directly
                if isfield(ev, 'message') && ~isempty(ev.message)
                    fprintf('%s\n', ev.message);
                end
                return;
            end
            if isa(sink, 'parallel.pool.DataQueue')
                send(sink, ev);
            elseif isa(sink, 'batch_sim.Progress')
                sink.handleEvent(ev);
            end
        end

        function tf = detectColorSupport()
            % Never emit ANSI escape codes in MATLAB Desktop Command Window
            if usejava('desktop')
                tf = false;
                return;
            end
            if ~isempty(getenv('NO_COLOR')) || strcmp(getenv('BATCH_TUI_COLOR'), '0')
                tf = false;
                return;
            end
            if strcmp(getenv('BATCH_TUI_COLOR'), '1')
                tf = true;
                return;
            end
            % On Linux/macOS non-desktop terminals, default on when TERM is set
            tf = ~ispc && ~isempty(getenv('TERM')) && ~strcmpi(getenv('TERM'), 'dumb');
        end

        function s = fmtDuration(sec)
            if isnan(sec) || sec < 0
                s = '--:--';
                return;
            end
            if sec < 60
                s = sprintf('%.1fs', sec);
            elseif sec < 3600
                m = floor(sec / 60);
                r = floor(mod(sec, 60));
                s = sprintf('%02dm%02ds', m, r);
            else
                h = floor(sec / 3600);
                m = floor(mod(sec, 3600) / 60);
                r = floor(mod(sec, 60));
                s = sprintf('%dh%02dm%02ds', h, m, r);
            end
        end

        function barStr = miniBar(pct, width)
            if nargin < 2, width = 20; end
            p = min(100, max(0, double(pct)));
            nFill = round(width * p / 100);
            barStr = [repmat('#', 1, nFill), repmat('.', 1, max(0, width - nFill))];
        end

        function s = onOff(flag)
            if logical(flag)
                s = 'on';
            else
                s = 'off';
            end
        end

        function s = truncate(str, maxLen)
            s = char(str);
            if numel(s) > maxLen
                s = [s(1:maxLen-3) '...'];
            end
        end

        function hint = summarizeRunTweaks(r)
            parts = {};
            if ~isempty(r.muScale)
                if isscalar(r.muScale)
                    parts{end+1} = sprintf('mu=%.2g', r.muScale); %#ok<AGROW>
                else
                    parts{end+1} = 'split-mu'; %#ok<AGROW>
                end
            end
            if ~isempty(r.massKg)
                parts{end+1} = sprintf('m=%.0fkg', r.massKg); %#ok<AGROW>
            elseif ~isempty(r.massDeltaKg)
                parts{end+1} = sprintf('dm=%+.0fkg', r.massDeltaKg); %#ok<AGROW>
            elseif ~isempty(r.massScale)
                parts{end+1} = sprintf('m*%.2g', r.massScale); %#ok<AGROW>
            end
            ctrl = batch_sim.Tweaks.resolveTargetController(r);
            if ~isempty(ctrl)
                parts{end+1} = ctrl; %#ok<AGROW>
            end
            if ~isempty(r.stopTime)
                parts{end+1} = sprintf('t=%.3gs', r.stopTime); %#ok<AGROW>
            end
            hint = strjoin(parts, ', ');
        end
    end
end

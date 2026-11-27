classdef Execution
%BATCH_SIM.EXECUTION Worker sizing, Fast Restart grouping, and per-group simulation loop.

    methods (Static)
        function effWorkers = resolveWorkers(reqWorkers, nRuns)
            effWorkers = min(max(1, reqWorkers), nRuns);
            if effWorkers <= 1
                return;
            end
            hasPCT = ~isempty(ver('parallel')) && license('test', 'Distrib_Computing_Toolbox');
            if ~hasPCT
                warning('sm_car_batch_sim:NoParallelToolbox', ...
                    'Parallel Computing Toolbox unavailable; falling back to serial execution (numWorkers = 1).');
                effWorkers = 1;
                return;
            end
            if effWorkers > 2
                fprintf(['[batch] Note: %d workers requested. Each sm_car worker uses ~4-5 GB RAM; ' ...
                         'on 16 GB machines, numWorkers = 2 is recommended to avoid paging.\n'], effWorkers);
            end
        end

        function groups = buildGroups(normRuns, useFastRestart, effWorkers)
            nRuns = numel(normRuns);
            if ~useFastRestart
                groups = cell(nRuns, 1);
                for i = 1:nRuns
                    groups{i} = struct('indices', i, 'runs', {normRuns(i)}, 'allowFastRestart', false);
                end
                return;
            end

            % Group runs sharing identical structural model state (maneuver, tire class,
            % controller mode, mass, trajectory parameters, and no custom hooks).
            keys = cell(nRuns, 1);
            tunableOnly = false(nRuns, 1);
            for i = 1:nRuns
                [keys{i}, tunableOnly(i)] = batch_sim.Execution.computeFastRestartKey(normRuns{i}, i);
            end

            groupMap = containers.Map('KeyType', 'char', 'ValueType', 'double');
            groups = {};
            for i = 1:nRuns
                k = keys{i};
                if tunableOnly(i) && isKey(groupMap, k)
                    gIdx = groupMap(k);
                    groups{gIdx}.indices(end+1) = i; %#ok<AGROW>
                    groups{gIdx}.runs{end+1}    = normRuns{i}; %#ok<AGROW>
                    groups{gIdx}.allowFastRestart = true;
                else
                    gIdx = numel(groups) + 1;
                    if tunableOnly(i)
                        groupMap(k) = gIdx;
                    end
                    groups{gIdx} = struct('indices', i, 'runs', {normRuns(i)}, 'allowFastRestart', false); %#ok<AGROW>
                end
            end

            % If running in parallel and there are fewer groups than workers (e.g., 4
            % friction sweeps on a single maneuver with 2 workers), split the largest
            % group so all workers stay busy while still retaining Fast Restart chunks.
            while effWorkers > 1 && numel(groups) < effWorkers
                sizes = cellfun(@(g) numel(g.indices), groups);
                [maxSz, maxIdx] = max(sizes);
                if maxSz <= 1
                    break;
                end
                g = groups{maxIdx};
                mid = ceil(maxSz / 2);
                g1 = struct('indices', g.indices(1:mid),     'runs', {g.runs(1:mid)},     'allowFastRestart', mid > 1);
                g2 = struct('indices', g.indices(mid+1:end), 'runs', {g.runs(mid+1:end)}, 'allowFastRestart', (maxSz - mid) > 1);
                groups{maxIdx} = g1;
                groups{end+1}  = g2; %#ok<AGROW>
            end
        end

        function grpResults = runGroup(mdl, grp, baseline, cfg, totalRuns, workerPrefix, progressSink)
            if nargin < 7
                progressSink = [];
            end
            workerLabel = strtrim(char(workerPrefix));
            if isempty(workerLabel)
                workerLabel = '[S1]';
            end

            nGrp = numel(grp.indices);
            grpResults = repmat(batch_sim.Config.emptyResult(), nGrp, 1);

            useFR = cfg.useFastRestart && grp.allowFastRestart && (nGrp > 1);
            frActive = false;
            groupDefaultStopTime = '';
            groupConfigMode = '';
            groupConfigNote = '';

            frCleanup = onCleanup(@() batch_sim.Workspace.disableFastRestart(mdl)); %#ok<NASGU>

            for k = 1:nGrp
                iRun    = grp.indices(k);
                runSpec = grp.runs{k};

                res = batch_sim.Config.emptyResult();
                res.index    = iRun;
                res.maneuver = runSpec.maneuver;
                res.tag      = runSpec.tag;

                runTic = tic;
                sdiIdsBefore = batch_sim.IO.safeSdiRunIds();

                try
                    if ~frActive
                        % Full structural reset & maneuver setup
                        batch_sim.Workspace.disableFastRestart(mdl);
                        batch_sim.Workspace.restoreBaseline(mdl, baseline);

                        [configMode, configNote] = batch_sim.Maneuvers.configure( ...
                            mdl, runSpec, cfg.enableFallbackManeuvers);
                        groupConfigMode = configMode;
                        groupConfigNote = configNote;
                        res.configMode  = configMode;

                        if strcmp(configMode, 'skipped')
                            res.status     = 'SKIPPED';
                            res.wallTime_s = toc(runTic);
                            res.message    = configNote;
                            grpResults(k)  = res;
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_skip', 'workerLabel', workerLabel, ...
                                'index', iRun, 'maneuver', runSpec.maneuver, ...
                                'tag', runSpec.tag, 'message', configNote));
                            continue;
                        end

                        groupDefaultStopTime = get_param(mdl, 'StopTime');
                        tweaksDesc = batch_sim.Tweaks.applyAll(mdl, runSpec, baseline);
                        res.tweaksDesc = tweaksDesc;

                        stopTimeStr = batch_sim.Execution.resolveStopTimeStr(runSpec, groupDefaultStopTime);
                        if useFR
                            set_param(mdl, 'FastRestart', 'on');
                            frActive = true;
                            simModeLabel = sprintf('FR compile, t=%ss', stopTimeStr);
                        else
                            simModeLabel = sprintf('Normal, t=%ss', stopTimeStr);
                        end

                        batch_sim.Progress.emit(progressSink, struct( ...
                            'type', 'run_start', 'workerLabel', workerLabel, ...
                            'index', iRun, 'maneuver', runSpec.maneuver, ...
                            'tag', runSpec.tag, 'tweaks', tweaksDesc, 'simMode', simModeLabel, ...
                            'mem', batch_sim.BatchLog.sampleMemory()));
                        if ~isempty(configNote) && ~strcmp(configMode, 'native')
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_info', 'workerLabel', workerLabel, ...
                                'message', sprintf('[config:%s] %s', configMode, configNote)));
                        end

                        out = batch_sim.Execution.runSim(mdl, cfg.suppressSimWarnings, stopTimeStr);
                        if ~isempty(out.ErrorMessage)
                            error('sm_car_batch_sim:SimFailed', '%s', out.ErrorMessage);
                        end
                        res.fastRestartUsed = false; % First run performs the compile
                    else
                        % Fast Restart warm path: reset only tunable parameters & re-apply
                        res.configMode = groupConfigMode;
                        try
                            tweaksDesc = batch_sim.Tweaks.applyTunableFastRestart(mdl, runSpec, baseline);
                            res.tweaksDesc = tweaksDesc;

                            stopTimeStr = batch_sim.Execution.resolveStopTimeStr(runSpec, groupDefaultStopTime);
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_start', 'workerLabel', workerLabel, ...
                                'index', iRun, 'maneuver', runSpec.maneuver, ...
                                'tag', runSpec.tag, 'tweaks', tweaksDesc, ...
                                'simMode', sprintf('FR warm, t=%ss', stopTimeStr), ...
                                'mem', batch_sim.BatchLog.sampleMemory()));

                            out = batch_sim.Execution.runSim(mdl, cfg.suppressSimWarnings, stopTimeStr);
                            if ~isempty(out.ErrorMessage)
                                error('sm_car_batch_sim:FastRestartSimFailed', '%s', out.ErrorMessage);
                            end
                            res.fastRestartUsed = true;
                        catch ME_fr
                            % Safe automatic fallback to full non-Fast-Restart simulation
                            batch_sim.Progress.emit(progressSink, struct( ...
                                'type', 'run_warn', 'workerLabel', workerLabel, ...
                                'index', iRun, 'errorId', ME_fr.identifier, ...
                                'message', sprintf('FastRestart fallback (%s) — retrying full recompile', ME_fr.message), ...
                                'mem', batch_sim.BatchLog.sampleMemory()));
                            batch_sim.Workspace.disableFastRestart(mdl);
                            frActive = false;
                            batch_sim.Workspace.restoreBaseline(mdl, baseline);
                            [configMode, configNote] = batch_sim.Maneuvers.configure( ...
                                mdl, runSpec, cfg.enableFallbackManeuvers);
                            groupConfigMode = configMode;
                            groupConfigNote = configNote;
                            res.configMode  = configMode;
                            groupDefaultStopTime = get_param(mdl, 'StopTime');
                            tweaksDesc = batch_sim.Tweaks.applyAll(mdl, runSpec, baseline);
                            res.tweaksDesc = tweaksDesc;
                            stopTimeStr = batch_sim.Execution.resolveStopTimeStr(runSpec, groupDefaultStopTime);
                            out = batch_sim.Execution.runSim(mdl, cfg.suppressSimWarnings, stopTimeStr);
                            if ~isempty(out.ErrorMessage)
                                error('sm_car_batch_sim:SimFailed', '%s', out.ErrorMessage);
                            end
                            res.fastRestartUsed = false;
                        end
                    end

                    % Extract SDI / sm_car_plot_data-compatible Dataset:
                    % prefer typed root outport `out.yout` (OutBus), falling back to
                    % legacy signal-logged `out.logsout_sm_car` if enabled.
                    [rawData, outSource] = batch_sim.Logging.extractDataset(out);

                    simEndTime = batch_sim.Logging.extractEndTime(out, rawData);
                    data = batch_sim.Logging.filterDataset( ...
                        rawData, cfg.logBuses, cfg.logElements, cfg.logSignalPaths, outSource);
                    if data.numElements == 0
                        error('sm_car_batch_sim:EmptyFilteredOutput', ...
                            'Signal filter matched 0 signals in %s.', outSource);
                    end
                    clear rawData;

                    % Save `.mat` containing `data` (matching SDI MAT export)
                    baseName = batch_sim.IO.buildFilename(iRun, runSpec);
                    matPath  = fullfile(cfg.outputDir, [baseName '.mat']);
                    batch_sim.IO.saveDatasetMat(matPath, data, cfg.matVersion);

                    fInfo = dir(matPath);
                    fileSizeMB = fInfo.bytes / (1024^2);

                    res.status       = 'OK';
                    res.simEndTime_s = simEndTime;
                    res.wallTime_s   = toc(runTic);
                    res.numElements  = data.numElements;
                    res.matFile      = matPath;
                    res.fileSizeMB   = fileSizeMB;
                    res.message      = groupConfigNote;

                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_done', 'workerLabel', workerLabel, ...
                        'index', iRun, 'maneuver', runSpec.maneuver, 'tag', runSpec.tag, ...
                        'configMode', res.configMode, 'tweaksDesc', res.tweaksDesc, ...
                        'fastRestartUsed', res.fastRestartUsed, 'outSource', outSource, ...
                        'simEndTime_s', simEndTime, 'wallTime_s', res.wallTime_s, ...
                        'numElements', data.numElements, 'matFile', matPath, ...
                        'fileSizeMB', fileSizeMB, 'message', groupConfigNote, ...
                        'mem', batch_sim.BatchLog.sampleMemory()));

                    clear out data;

                catch ME
                    batch_sim.Workspace.disableFastRestart(mdl);
                    frActive = false;
                    res.status     = 'FAILED';
                    res.wallTime_s = toc(runTic);
                    res.message    = ME.message;
                    errReport = batch_sim.BatchLog.formatException(ME);
                    batch_sim.Progress.emit(progressSink, struct( ...
                        'type', 'run_fail', 'workerLabel', workerLabel, ...
                        'workerPid', batch_sim.Execution.currentPid(), ...
                        'index', iRun, 'maneuver', runSpec.maneuver, 'tag', runSpec.tag, ...
                        'wallTime_s', res.wallTime_s, 'message', ME.message, ...
                        'errorId', ME.identifier, 'errorReport', errReport, ...
                        'runSpec', runSpec, 'mem', batch_sim.BatchLog.sampleMemory()));
                    if ~cfg.continueOnError
                        batch_sim.IO.cleanupNewSdiRuns(sdiIdsBefore, cfg.clearSdiAfterRun);
                        rethrow(ME);
                    end
                end

                grpResults(k) = res;
                batch_sim.IO.cleanupNewSdiRuns(sdiIdsBefore, cfg.clearSdiAfterRun);
            end

            batch_sim.Workspace.disableFastRestart(mdl);
        end

        function out = runSim(mdl, suppressWarnings, stopTimeStr)
            if suppressWarnings
                prevWarn = warning('off', 'all');
                warnGuard = onCleanup(@() warning(prevWarn)); %#ok<NASGU>
            end
            if nargin >= 3 && ~isempty(stopTimeStr)
                out = sim(mdl, ...
                    'ReturnWorkspaceOutputs', 'on', ...
                    'CaptureErrors', 'on', ...
                    'StopTime', char(stopTimeStr));
            else
                out = sim(mdl, ...
                    'ReturnWorkspaceOutputs', 'on', ...
                    'CaptureErrors', 'on');
            end
        end
    end

    methods (Static, Access = private)
        function [key, isTunableSafe] = computeFastRestartKey(runSpec, idx)
            % Any mass tweak or custom hook may alter compile-time Simscape parameters,
            % so isolate those runs into their own non-Fast-Restart group.
            hasMass = ~isempty(runSpec.massKg) || ~isempty(runSpec.massDeltaKg) || ~isempty(runSpec.massScale);
            hasCustom = ~isempty(runSpec.customHook) || ~isempty(strtrim(char(runSpec.customHookExpr)));
            if hasMass || hasCustom
                key = sprintf('__single_%d__', idx);
                isTunableSafe = false;
                return;
            end

            manName  = lower(strtrim(batch_sim.Maneuvers.canonicalize(runSpec.maneuver)));
            tireCls  = lower(strtrim(batch_sim.Maneuvers.resolveTireClass(manName, runSpec.tireClass)));
            ctrlMode = lower(strtrim(batch_sim.Tweaks.resolveTargetController(runSpec)));
            spdStr   = num2str(runSpec.targetSpeedKph);
            rsStr    = batch_sim.Execution.serializeRampArgs(runSpec.rampSteerArgs);

            key = sprintf('%s|%s|%s|%s|%s', manName, tireCls, ctrlMode, spdStr, rsStr);
            isTunableSafe = true;
        end

        function s = serializeRampArgs(args)
            if isempty(args)
                s = '';
            elseif iscell(args)
                parts = cell(1, numel(args));
                for k = 1:numel(args)
                    if isempty(args{k}) || (isnumeric(args{k}) && isnan(args{k}))
                        parts{k} = 'NaN';
                    else
                        parts{k} = num2str(args{k});
                    end
                end
                s = strjoin(parts, ',');
            else
                s = mat2str(args);
            end
        end

        function stopTimeStr = resolveStopTimeStr(runSpec, defaultStopTimeStr)
            if ~isempty(runSpec.stopTime)
                stopTimeStr = num2str(runSpec.stopTime, '%.6g');
            else
                stopTimeStr = char(defaultStopTimeStr);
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
    end
end

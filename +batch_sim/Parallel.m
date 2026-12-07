classdef Parallel
%BATCH_SIM.PARALLEL Process-based parpool lifecycle, DataQueue streaming & parfeval dispatch.

    methods (Static)
        function results = executeGroups(projectRoot, mdl, execGroups, baseline, cfg, totalRuns, effWorkers, results, tracker, workerEnv)
            if nargin < 9
                tracker = [];
            end
            if nargin < 10 || isempty(workerEnv)
                % Capture base-workspace databases & project path ONCE on the client so
                % workers never race on openProject(), Excel imports, or ssc_build().
                workerEnv = batch_sim.Parallel.captureWorkerEnv(projectRoot);
            end

            % Prepare persistent worker cache slots & clear stale cross-worker gate locks
            batch_sim.WorkerCache.prepareClient(projectRoot, mdl, effWorkers, cfg);
            batch_sim.ResourceGate.prepareClient(projectRoot);

            % Start or reuse a Process-based parpool
            pool = gcp('nocreate');
            if isempty(pool)
                tPool = tic;
                fprintf('[parpool] Starting process pool with %d worker(s)...\n', effWorkers);
                pool = parpool('Processes', effWorkers);
                fprintf('[parpool] %d worker(s) ready in %.1f s.\n', pool.NumWorkers, toc(tPool));
            else
                fprintf('[parpool] Reusing active pool (%d worker(s)).\n', pool.NumWorkers);
            end

            if cfg.shutDownPoolAfterBatch
                poolGuard = onCleanup(@() batch_sim.Parallel.deletePoolSafe(pool)); %#ok<NASGU>
            end

            % Wire live parallel progress streaming via parallel.pool.DataQueue
            progressQueue = parallel.pool.DataQueue;
            if ~isempty(tracker) && isa(tracker, 'batch_sim.Progress')
                tracker.resetTimer();
                afterEach(progressQueue, @(ev) tracker.handleEvent(ev));
            end

            nGroups = numel(execGroups);
            futures(1, nGroups) = parallel.FevalFuture;
            for g = 1:nGroups
                futures(g) = parfeval(pool, @batch_sim.workerRunGroup, 1, ...
                    projectRoot, mdl, execGroups{g}, baseline, cfg, totalRuns, workerEnv, progressQueue, effWorkers);
            end
            cancelGuard = onCleanup(@() batch_sim.Parallel.cancelPendingFutures(futures)); %#ok<NASGU>

            fprintf('[parpool] Dispatched %d group(s) across %d worker(s) (live progress active)...\n\n', ...
                nGroups, pool.NumWorkers);

            for completed = 1:nGroups
                try
                    [~, grpRes] = fetchNext(futures);
                    for k = 1:numel(grpRes)
                        r = grpRes(k);
                        results(r.index) = r;
                    end
                catch ME
                    errReport = batch_sim.BatchLog.formatException(ME);
                    crashEv = struct( ...
                        'type', 'worker_crash', 'workerLabel', '[PAR]', ...
                        'index', 0, 'tag', 'worker_future', ...
                        'message', sprintf('Group future failed: %s', ME.message), ...
                        'errorId', ME.identifier, 'errorReport', errReport, ...
                        'mem', batch_sim.BatchLog.sampleMemory());
                    if ~isempty(tracker) && isa(tracker, 'batch_sim.Progress')
                        tracker.handleEvent(crashEv);
                    else
                        fprintf(2, '[parpool] Group future failed: %s\n', ME.message);
                    end
                    if ~cfg.continueOnError
                        rethrow(ME);
                    end
                end
            end

            % Mark any unpopulated runs (from an unhandled worker crash) as FAILED
            for iRun = 1:totalRuns
                if isempty(results(iRun).status)
                    results(iRun).index   = iRun;
                    results(iRun).status  = 'FAILED';
                    results(iRun).message = 'Parallel worker terminated before returning result.';
                end
            end
        end
        function workerEnv = captureWorkerEnv(projectRoot)
            workerEnv = struct();
            % Collect only paths inside projectRoot so workers mirror project path cleanly
            allPaths = strsplit(path, pathsep);
            projMask = startsWith(allPaths, projectRoot, 'IgnoreCase', ispc);
            workerEnv.projectPaths = allPaths(projMask);

            wsVars = {'Vehicle', 'Control', 'Scene', 'Init', 'IDatabase', 'MDatabase', 'DDatabase', 'Visual', 'CDatabase'};
            workerEnv.vars = struct();
            for k = 1:numel(wsVars)
                vn = wsVars{k};
                if evalin('base', sprintf('exist(''%s'', ''var'')', vn))
                    workerEnv.vars.(vn) = evalin('base', vn);
                end
            end
        end
    end

    methods (Static, Access = private)
        function deletePoolSafe(pool)
            try
                if ~isempty(pool) && isvalid(pool)
                    batch_sim.WorkerCache.releaseAllOnPool(pool);
                    fprintf('[parpool] Shutting down pool to release worker RAM...\n');
                    delete(pool);
                end
            catch
            end
        end

        function cancelPendingFutures(futures)
            try
                for k = 1:numel(futures)
                    if isvalid(futures(k)) && ~strcmp(futures(k).State, 'finished')
                        cancel(futures(k));
                    end
                end
            catch
            end
        end
    end
end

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

            % Bounded sliding-window work-stealing dispatch: keeps at most
            % pool.NumWorkers futures in flight at once (O(W) client memory even
            % for 500-run overnight sweeps) and immediately feeds the next queued
            % task to whichever worker finishes first.
            nGroups     = numel(execGroups);
            maxInFlight = min(nGroups, pool.NumWorkers);
            futBox      = containers.Map('KeyType', 'char', 'ValueType', 'any');
            futBox('active') = parallel.FevalFuture.empty(1, 0);
            nextIdx     = 1;
            cancelGuard = onCleanup(@() batch_sim.Parallel.cancelFuturesBox(futBox)); %#ok<NASGU>

            activeFutures = parallel.FevalFuture.empty(1, 0);
            while numel(activeFutures) < maxInFlight && nextIdx <= nGroups
                activeFutures(end+1) = parfeval(pool, @batch_sim.workerRunGroup, 1, ...
                    projectRoot, mdl, execGroups{nextIdx}, baseline, cfg, totalRuns, workerEnv, progressQueue, effWorkers); %#ok<AGROW>
                nextIdx = nextIdx + 1;
            end
            futBox('active') = activeFutures;

            hasSteal = any(cellfun(@(g) isfield(g, 'workStealing') && logical(g.workStealing), execGroups));
            if hasSteal
                fprintf('[parpool] Dynamic work-stealing active: %d task(s) across %d worker(s) (max %d in-flight)...\n\n', ...
                    nGroups, pool.NumWorkers, maxInFlight);
            else
                fprintf('[parpool] Dispatched %d group(s) across %d worker(s) (live progress active)...\n\n', ...
                    nGroups, pool.NumWorkers);
            end

            for completed = 1:nGroups
                doneIdx = [];
                try
                    [doneIdx, grpRes] = fetchNext(activeFutures);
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

                % Remove the finished/failed future from activeFutures (preferring
                % an errored future on catch so a sibling finished result is never dropped)
                if ~isempty(doneIdx) && doneIdx >= 1 && doneIdx <= numel(activeFutures)
                    activeFutures(doneIdx) = [];
                else
                    errMask = arrayfun(@(f) ~isvalid(f) || (strcmp(f.State, 'finished') && ~isempty(f.Error)), activeFutures);
                    if any(errMask)
                        activeFutures(find(errMask, 1)) = [];
                    else
                        finMask = arrayfun(@(f) strcmp(f.State, 'finished'), activeFutures);
                        if any(finMask)
                            activeFutures(find(finMask, 1)) = [];
                        elseif ~isempty(activeFutures)
                            activeFutures(1) = [];
                        end
                    end
                end

                % Immediately feed next queued task to the newly idle worker
                if nextIdx <= nGroups
                    activeFutures(end+1) = parfeval(pool, @batch_sim.workerRunGroup, 1, ...
                        projectRoot, mdl, execGroups{nextIdx}, baseline, cfg, totalRuns, workerEnv, progressQueue, effWorkers); %#ok<AGROW>
                    nextIdx = nextIdx + 1;
                end
                futBox('active') = activeFutures;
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

        function cancelFuturesBox(futBox)
            try
                if ~isempty(futBox) && isvalid(futBox) && isKey(futBox, 'active')
                    batch_sim.Parallel.cancelPendingFutures(futBox('active'));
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

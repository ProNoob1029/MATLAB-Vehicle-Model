classdef Parallel
%BATCH_SIM.PARALLEL Process-based parpool lifecycle, worker env snapshot & parfeval dispatch.

    methods (Static)
        function results = executeGroups(projectRoot, mdl, execGroups, baseline, cfg, totalRuns, effWorkers, results)
            % Capture base-workspace databases & project path ONCE on the client so
            % workers never race on openProject(), Excel imports, or ssc_build().
            workerEnv = batch_sim.Parallel.captureWorkerEnv(projectRoot);

            % Start or reuse a Process-based parpool
            pool = gcp('nocreate');
            if isempty(pool)
                fprintf('[parpool] Starting process pool with %d worker(s)...\n', effWorkers);
                pool = parpool('Processes', effWorkers);
            else
                fprintf('[parpool] Reusing active pool (%d worker(s)).\n', pool.NumWorkers);
            end

            if cfg.shutDownPoolAfterBatch
                poolGuard = onCleanup(@() batch_sim.Parallel.deletePoolSafe(pool)); %#ok<NASGU>
            end

            nGroups = numel(execGroups);
            futures(1, nGroups) = parallel.FevalFuture;
            for g = 1:nGroups
                futures(g) = parfeval(pool, @batch_sim.workerRunGroup, 1, ...
                    projectRoot, mdl, execGroups{g}, baseline, cfg, totalRuns, workerEnv);
            end
            cancelGuard = onCleanup(@() batch_sim.Parallel.cancelPendingFutures(futures)); %#ok<NASGU>

            fprintf('[parpool] Queued %d group(s) dynamically across %d worker(s)...\n', ...
                nGroups, pool.NumWorkers);

            for completed = 1:nGroups
                try
                    [~, grpRes] = fetchNext(futures);
                    for k = 1:numel(grpRes)
                        r = grpRes(k);
                        results(r.index) = r;
                        frTag = '';
                        if r.fastRestartUsed
                            frTag = ' [FR]';
                        end
                        fprintf('[parpool %d/%d] #%02d %s (%s) -> %s%s (wall=%.1f s)\n', ...
                            completed, nGroups, r.index, r.maneuver, r.tag, r.status, frTag, r.wallTime_s);
                    end
                catch ME
                    fprintf(2, '[parpool] Group future failed: %s\n', ME.message);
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
    end

    methods (Static, Access = private)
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

        function deletePoolSafe(pool)
            try
                if ~isempty(pool) && isvalid(pool)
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

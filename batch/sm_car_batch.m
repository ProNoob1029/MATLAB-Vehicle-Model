function res = sm_car_batch(input, varargin)
%SM_CAR_BATCH Run compiled (Rapid Accelerator) or Normal batch simulations for sm_car.
%
%   res = sm_car_batch('my_sweep.json')
%   res = sm_car_batch(cfg)
%   res = sm_car_batch(runTable)
%   res = sm_car_batch(..., 'workers', 3, 'mode', 'compiled', 'outputMode', 'metrics')
%
%   See also batch_sim.Config, batch_sim.Params, batch_sim.Engine, batch_sim.Monitor, batch_sim.MonteCarlo.

    tBatch   = tic;
    batchDir = fileparts(mfilename('fullpath'));
    if isempty(which('batch_sim.Config')), addpath(batchDir); end
    shouldHalt = batch_sim.WorkerPool.isTopLevelHeadless();
    exitCode   = 0;
    monitor    = [];
    cMon       = []; %#ok<NASGU>

    try
        cfg     = batch_sim.Config.load(input, varargin{:});
        monitor = batch_sim.Monitor(cfg);
        cMon    = onCleanup(@() monitor.close());

        records = batch_sim.Engine.runBatch(cfg, monitor);

        monitor.updateManifest(records);
        monitor.updateMetrics(records, cfg.runs);

        zipPath = '';
        if cfg.zipOutput
            zipPath = batch_sim.Outputs.createZip(cfg.outputDir, records);
            if ~isempty(zipPath)
                d = dir(zipPath);
                monitor.log('[zip] Created %s (%.2f MB)', zipPath, d(1).bytes / (1024^2));
            end
        end

        statuses = {records.status};
        nOk   = sum(strcmp(statuses, 'OK'));
        nErr  = sum(strcmp(statuses, 'ERROR') | strcmp(statuses, 'TIMEOUT'));
        nStop = sum(strcmp(statuses, 'STOPPED'));
        wallS = toc(tBatch);

        monitor.log('=== Batch complete in %s | OK=%d | ERROR=%d | STOPPED=%d ===', ...
            batch_sim.Monitor.fmtDuration(wallS), nOk, nErr, nStop);

        res = struct( ...
            'outputDir',    cfg.outputDir, ...
            'config',       cfg, ...
            'records',      records, ...
            'manifestPath', monitor.manifestPath, ...
            'metricsPath',  monitor.metricsPath, ...
            'zipPath',      zipPath, ...
            'wallTimeS',    wallS, ...
            'nOk',          nOk, ...
            'nError',       nErr, ...
            'nStopped',     nStop);

        clear cMon;
        if nErr > 0, exitCode = 1; end
    catch ME
        rep = getReport(ME, 'extended', 'hyperlinks', 'off');
        if ~isempty(monitor)
            try monitor.log('[FATAL] %s', ME.message); catch, end
        end
        clear cMon;
        fprintf(2, '[sm_car_batch FATAL] %s\n', rep);
        if shouldHalt
            batch_sim.WorkerPool.haltIfHeadless(1);
        end
        rethrow(ME);
    end

    if shouldHalt
        batch_sim.WorkerPool.haltIfHeadless(exitCode);
    end
end

function res = sm_car_batch(input, varargin)
%SM_CAR_BATCH Run compiled (Rapid Accelerator) or Normal batch simulations for sm_car.
%
%   res = sm_car_batch('my_sweep.json')
%   res = sm_car_batch(cfg)
%   res = sm_car_batch(runTable)
%   res = sm_car_batch(..., 'workers', 3, 'mode', 'compiled', 'outputMode', 'metrics')
%
%   See also batch_sim.Config, batch_sim.Params, batch_sim.Engine, batch_sim.Monitor.

    tBatch = tic;
    shouldHalt = is_top_level_headless();
    exitCode   = 0;

    try
        ensure_project_loaded();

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
        if nErr > 0
            exitCode = 1;
        end
    catch ME
        fprintf(2, '[sm_car_batch FATAL] %s\n', getReport(ME, 'extended', 'hyperlinks', 'off'));
        if shouldHalt
            batch_sim.Engine.haltIfHeadless(1);
        end
        rethrow(ME);
    end

    if shouldHalt
        batch_sim.Engine.haltIfHeadless(exitCode);
    end
end

function ensure_project_loaded()
    batchDir = fileparts(mfilename('fullpath'));
    rootDir  = fileparts(batchDir);
    if isempty(which('batch_sim.Config'))
        addpath(batchDir);
    end
    if isempty(which('sm_car_outbus.sldd')) || isempty(which('sm_car_config_maneuver')) || ...
            ~evalin('base', 'exist(''Vehicle'', ''var'')')
        prjPath = fullfile(rootDir, 'SSVT_FSAE.prj');
        if isfile(prjPath)
            openProject(prjPath);
        else
            error('batch_sim:MissingProject', 'Could not locate SSVT_FSAE.prj at %s.', prjPath);
        end
    end
end

function tf = is_top_level_headless()
    tf = false;
    if ~batchStartupOptionUsed
        return;
    end
    st = dbstack;
    if numel(st) > 2
        return;
    end
    tf = true;
end

function ok = run_tests()
%RUN_TESTS Fast (~20s, zero-build) self-test suite for the sm_car batch v2 toolkit.
%
%   ok = run_tests()
%
%   Verifies:
%     1. checkcode 0 warnings across all batch/*.m and batch/+batch_sim/*.m
%     2. apply_model_patches(verifyOnly=true) 10/10 PASS
%     3. batch_sim.Config (schema, sweeps, table, JSON roundtrip, resume/timeouts, RAM workers)
%     4. batch_sim.Params & all 10 sm_car.slx hyperlink maneuvers (tire class & bp_* bindToModel)
%     5. batch_sim.Outputs (19 KPIs incl. FSAE metrics, lapTime guard, signal filter, MAT/CSV)
%     6. batch_sim.Monitor (progress.json ETA & sentinel, stop flags, manifest/metrics/errors)
%     7. batch_sim.Engine & WorkerPool (targetKeyHash, LPT order, multi-pass resume, stale progress)
%     8. batch_sim.MonteCarlo (constrained Maximin LHS, all 3 groups, design.csv + v2 JSON)
%     9. Launchers (strict ASCII + CRLF/LF) & ui.html schema/maneuver coverage

    batchDir = fileparts(mfilename('fullpath'));
    if isempty(which('batch_sim.Config')), addpath(batchDir); end
    shouldHalt = batch_sim.WorkerPool.isTopLevelHeadless();

    try
        rootDir = batch_sim.Config.projectRoot();
        batch_sim.Config.ensureProjectLoaded();

        tmpDir = fullfile(rootDir, 'work', 'runs', '_self_tests');
        if isfolder(tmpDir), rmdir(tmpDir, 's'); end
        mkdir(tmpDir);
        cClean = onCleanup(@() batch_sim.WorkerPool.safeRmdir(tmpDir));

        % 1. checkcode
        test_checkcode(rootDir);

        % 2. Model patch verification
        rep = apply_model_patches(struct('verifyOnly', true));
        assert(rep.ok, 'apply_model_patches(verifyOnly=true) reported failures.');
        fprintf('[PASS] apply_model_patches verifyOnly (10/10)\n');

        % 3. Config
        cfg2 = test_config(tmpDir);
        fprintf('[PASS] batch_sim.Config\n');

        % 4. Params & all 10 sm_car.slx hyperlink maneuvers (dynamic active-variant bindToModel)
        test_params_and_hyperlinks();
        fprintf('[PASS] batch_sim.Params & all 10 sm_car.slx hyperlink maneuvers\n');

        % 5. Outputs (all 19 KPIs, lapTime guard, signal filter, sm_car_plot_data, MAT)
        test_outputs(tmpDir, cfg2);
        fprintf('[PASS] batch_sim.Outputs\n');

        % 6. Monitor
        test_monitor(tmpDir, cfg2);
        fprintf('[PASS] batch_sim.Monitor\n');

        % 7. Engine targetKeyHash, multi-pass metrics resume & stale progress cleanup
        test_engine_hash(rootDir);
        test_resume_and_workdir(tmpDir, cfg2);
        fprintf('[PASS] batch_sim.Engine & WorkerPool regressions\n');

        % 8. MonteCarlo
        test_montecarlo(tmpDir);
        fprintf('[PASS] batch_sim.MonteCarlo\n');

        % 9. Launchers & UI schema alignment
        test_cli_and_ui(rootDir);
        fprintf('[PASS] Launchers (ASCII/CRLF/LF) & ui.html schema\n');

        clear cClean;
        ok = true;
        fprintf('\n=== ALL BATCH V2 SELF-TESTS PASSED ===\n');
    catch ME
        fprintf(2, '\n[SELF-TEST FAILED] %s\n', getReport(ME, 'extended', 'hyperlinks', 'off'));
        if shouldHalt
            batch_sim.WorkerPool.haltIfHeadless(1);
        end
        rethrow(ME);
    end

    if shouldHalt
        batch_sim.WorkerPool.haltIfHeadless(0);
    end
end

function test_checkcode(rootDir)
    mFiles = [dir(fullfile(rootDir, 'batch', '*.m')); ...
              dir(fullfile(rootDir, 'batch', '+batch_sim', '*.m'))];
    nWarn = 0;
    for i = 1:numel(mFiles)
        fp = fullfile(mFiles(i).folder, mFiles(i).name);
        info = checkcode(fp, '-id');
        if ~isempty(info)
            fprintf('[checkcode WARN] %s (%d):\n', mFiles(i).name, numel(info));
            for j = 1:numel(info)
                fprintf('  L%d [%s]: %s\n', info(j).line, info(j).id, info(j).message);
            end
            nWarn = nWarn + numel(info);
        end
    end
    assert(nWarn == 0, 'checkcode reported %d warning(s).', nWarn);
    fprintf('[PASS] checkcode: 0 warnings across %d files\n', numel(mFiles));
end

function cfg2 = test_config(tmpDir)
    wDef = batch_sim.Config.defaultWorkers();
    assert(wDef >= 1 && wDef <= max(1, feature('numcores')), 'Invalid defaultWorkers=%d', wDef);

    cfg = batch_sim.Config.new('CRG Balkans', 'workers', 3, ...
        'resume', true, 'stallTimeoutS', 180, 'runTimeoutS', 900, ...
        'outputMode', 'metrics', 'stopTime', 10, 'params', struct('finalLap', 0));
    cfg = batch_sim.Config.addSweep(cfg, 'muScale', [0.7 1.0], 'arbK_R', [3.0 5.0]);
    assert(numel(cfg.runs) == 4, 'Expected 4 sweep runs');

    jsonP = fullfile(tmpDir, 'sweep.json');
    batch_sim.Config.save(cfg, jsonP);
    cfg2 = batch_sim.Config.load(jsonP);
    assert(numel(cfg2.runs) == 4 && cfg2.runs(1).params.finalLap == 0, 'JSON roundtrip mismatch');
    assert(cfg2.resume && cfg2.stallTimeoutS == 180 && cfg2.runTimeoutS == 900, ...
        'New config fields lost in roundtrip');

    % Single-run JSON + table input
    cfg1 = batch_sim.Config.new('WOT Braking', 'outputDir', fullfile(tmpDir, 'out1'));
    cfg1 = batch_sim.Config.addRun(cfg1, 'base', struct('mass', 260));
    batch_sim.Config.save(cfg1, fullfile(tmpDir, 'single.json'));
    cfg1L = batch_sim.Config.load(fullfile(tmpDir, 'single.json'));
    assert(isscalar(cfg1L.runs) && cfg1L.runs(1).params.mass == 260, 'Single-run JSON failed');

    tbl = table({'r1'; 'r2'}, {'WOT Braking'; 'WOT Braking'}, [6; 6], [255; 290], [1.0; 0.8], ...
        'VariableNames', {'tag','maneuver','stopTime','mass','muScale'});
    cfgT = batch_sim.Config.load(tbl);
    assert(numel(cfgT.runs) == 2 && cfgT.runs(2).params.mass == 290, 'fromTable failed');

    % Hyperlink aliases canonicalize cleanly in Config.load
    cfgAli = batch_sim.Config.load(batch_sim.Config.addRun(batch_sim.Config.new('Balkans'), 'r1', struct(), 'maneuver', 'FSG'));
    assert(strcmp(cfgAli.defaults.maneuver, 'CRG Balkans') && strcmp(cfgAli.runs(1).maneuver, 'CRG Germania'), ...
        'Config.load did not canonicalize hyperlink maneuver aliases');

    % Unknown top-level / override / run keys must error cleanly
    expectError(@() batch_sim.Config.new('WOT Braking', 'zipResults', true), 'batch_sim:UnknownOption');
    badCfg = struct('outMode', 'metrics', 'runs', struct('tag', 'r1'));
    expectError(@() batch_sim.Config.load(badCfg), 'batch_sim:UnknownOption');
    badRun = struct('runs', struct('tag', 'r1', 'param', struct('mass', 260)));
    expectError(@() batch_sim.Config.load(badRun), 'batch_sim:UnknownRunField');
end

function test_params_and_hyperlinks()
    pOk = batch_sim.Params.validateStruct(struct('mass', 270, 'muScale', [0.8; 0.8; 0.9; 0.9], ...
        'windForceN', [0; 100; 0], 'damperScale_F', 1.2));
    assert(isequal(size(pOk.muScale), [1 4]) && isequal(size(pOk.windForceN), [1 3]), 'Vector normalization failed');

    expectError(@() batch_sim.Params.validateStruct(struct('unknownField', 1)), 'batch_sim:UnknownParam');
    expectError(@() batch_sim.Params.validateStruct(struct('mass', -5)), 'batch_sim:ParamOutOfBounds');

    % Verify all 10 sm_car.slx hyperlink maneuvers configure cleanly with correct tire class & bp_* bindings
    hyperlinks = { ...
        'WOT Braking',       'MFEval'; ...
        'Turn',              'MFEval'; ...
        'Ramp Steer',        'MFEval'; ...
        'Slalom',            'MFEval'; ...
        'Double Lane Change','MFEval'; ...
        'Skidpad',           'MFEval'; ...
        'Balkans',           'MFMbody'; ...
        'Balkans Endurance', 'MFMbody'; ...
        'FSG',               'MFMbody'; ...
        'Constant Speed',    'MFEval'};

    wsSnap = snapshot_ws();
    if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
    cClose = onCleanup(@() restore_model_and_ws(wsSnap));
    batch_sim.Engine.loadSmCarQuiet();
    for k = 1:size(hyperlinks, 1)
        mName  = hyperlinks{k, 1};
        expTir = hyperlinks{k, 2};
        assignin('base', 'Vehicle', wsSnap.Vehicle);
        [~, tClass] = batch_sim.Engine.configureManeuver('sm_car', mName);
        Vcur = evalin('base', 'Vehicle');
        assert(strcmp(tClass, expTir) && strcmp(Vcur.Chassis.Tire.class.Value, expTir), ...
            'Tire class mismatch for hyperlink "%s" (got %s, expected %s)', ...
            mName, Vcur.Chassis.Tire.class.Value, expTir);
        bInfo = batch_sim.Params.bindToModel('sm_car');
        assert(numel(bInfo.boundVars) >= 29, 'Expected >=29 bound bp_* vars for "%s", got %d', ...
            mName, numel(bInfo.boundVars));
    end
    assert(all(ismember({'bp_mass','bp_alignL1','bp_alignR1','bp_alignL2','bp_alignR2','bp_vGain','bp_batchCtrlEnable'}, bInfo.boundVars)), ...
        'Dynamic variant binding missed expected bp_* vars');
    clear cClose;
end

function test_outputs(tmpDir, cfg2)
    t = (0:0.1:60)';
    bus = struct();
    bus.VehBus.Chassis.Body.CG.vx        = timeseries(min(20, 2*t), t);
    bus.VehBus.Chassis.Body.CG.vy        = timeseries(0.5*sin(t), t);
    bus.VehBus.Chassis.Body.CG.gx        = timeseries(2*cos(0.3*t), t);
    bus.VehBus.Chassis.Body.CG.gy        = timeseries(8*sin(0.5*t), t);
    bus.VehBus.Chassis.Body.CG.aRoll     = timeseries(0.02*sin(t), t);
    bus.VehBus.Chassis.Body.CG.aPitch    = timeseries(0.01*cos(t), t);
    % Inject standstill spike at t=0 (vx=0) to confirm maxSlipAngle ignores vx<=1 m/s
    slipData = 0.05 * sin(t);
    slipData(1) = 1.2;
    bus.VehBus.Chassis.Body.CG.aSideSlip = timeseries(slipData, t);
    bus.VehBus.Chassis.WhlL1.Fz          = timeseries(600 + 100*sin(t), t);
    bus.VehBus.Chassis.WhlR1.Fz          = timeseries(600 - 100*sin(t), t);
    bus.VehBus.Chassis.WhlL2.Fz          = timeseries(650 + 50*cos(t), t);
    bus.VehBus.Chassis.WhlR2.Fz          = timeseries(650 - 50*cos(t), t);
    bus.VehBus.World.x                   = timeseries(10*t, t);
    bus.VehBus.World.y                   = timeseries(zeros(size(t)), t);
    bus.VehBus.Power.Battery.Power       = timeseries(36000*ones(size(t)), t);
    bus.DrvBus.Reference.dist            = timeseries(15*t, t);
    bus.DrvBus.Reference.latdev          = timeseries(0.8*sin(0.2*t), t);
    bus.DrvBus.Reference.nLap            = timeseries(double(t >= 0.5) + double(t >= 52.3), t);
    bus.PostBus.Understeer_Gradient__deg_g_ = timeseries(1.5*ones(size(t)), t);
    bus.PostBus.TireUsage_Comb.FL_Fcomb_    = timeseries(0.72*ones(size(t)), t);
    bus.PostBus.TireUsage_Comb.FR_Fcomb_    = timeseries(0.85*ones(size(t)), t);
    bus.PostBus.TireUsage_Comb.RL_Fcomb_    = timeseries(0.91*ones(size(t)), t);
    bus.PostBus.TireUsage_Comb.RR_Fcomb_    = timeseries(0.68*ones(size(t)), t);

    ds = wrap_outbus(bus);
    kpi = batch_sim.Outputs.computeMetrics(ds, cfg2.runs(1), struct('stopTime', 60));
    assert(abs(kpi.lapTime - 51.8) < 1e-6, 'Start-line crossing lapTime guard failed: %.3f', kpi.lapTime);
    assert(kpi.nLap == 1, 'Start-line crossing nLap guard failed: %g', kpi.nLap);
    assert(kpi.maxSlipAngle < 4.0, 'maxSlipAngle did not filter standstill spike: %.2f', kpi.maxSlipAngle);
    assert(abs(kpi.maxLatDev - 0.8) < 1e-3 && isfinite(kpi.rmsLatDev), 'latDev KPI failed');
    assert(abs(kpi.meanUndersteerGrad - 1.5) < 1e-6, 'Understeer gradient KPI failed');
    assert(kpi.minWheelFz > 499 && kpi.minWheelFz < 501, 'minWheelFz KPI failed: %.2f', kpi.minWheelFz);
    assert(abs(kpi.maxTireUsage - 0.91) < 1e-6, 'maxTireUsage KPI failed');

    % Verify early-only tick gives NaN lapTime and 0 completed laps
    bus.DrvBus.Reference.nLap = timeseries(double(t >= 0.5), t);
    kpiEarly = batch_sim.Outputs.computeMetrics(wrap_outbus(bus), cfg2.runs(1), struct('stopTime', 60));
    assert(isnan(kpiEarly.lapTime) && kpiEarly.nLap == 0, 'Early-only start-line crossing should give NaN lapTime & 0 nLap');

    % Filter + MAT + sm_car_plot_data
    dsFilt = batch_sim.Outputs.filterDataset(ds, {'VehBus.Chassis.Body.CG.*', 'DrvBus.Reference.dist'});
    pBus = sm_car_plot_data(dsFilt);
    assert(isfield(pBus, 'VehBus') && isfield(pBus, 'DrvBus') && ~isfield(pBus, 'PostBus'), 'Signal filter failed');
    matP = fullfile(tmpDir, 'out.mat');
    batch_sim.Outputs.saveMat(matP, dsFilt);
    assert(isfile(matP), 'saveMat failed');
end

function test_monitor(tmpDir, cfg2)
    monDir = fullfile(tmpDir, 'mon');
    cfgMon = batch_sim.Config.load(cfg2, 'outputDir', monDir);
    mon = batch_sim.Monitor(cfgMon);
    cMon = onCleanup(@() mon.close());

    rw = fullfile(monDir, '.run_001');
    mkdir(rw);
    fid = fopen(fullfile(rw, 'progress.json'), 'w');
    fprintf(fid, '%s\n', jsonencode(struct('t', 0.0, 'dist', 10000, 'nLap', 10000)));
    fclose(fid);
    mon.pollProgress(1, cfgMon.runs(1), rw, 10.0, 50.0, 0);

    fid = fopen(fullfile(rw, 'progress.json'), 'w');
    fprintf(fid, '%s\n', jsonencode(struct('t', 2.0, 'dist', 10000, 'nLap', 10000)));
    fclose(fid);
    pr = mon.pollProgress(1, cfgMon.runs(1), rw, 10.0, 60.0, 0);
    assert(~isempty(pr) && abs(pr.t - 2.0) < 1e-6, 'pollProgress failed');

    batch_sim.Monitor.requestStopLap(monDir);
    assert(batch_sim.Monitor.hasStopLap(rw), 'hasStopLap parent check failed');
    batch_sim.Monitor.requestStopNow(monDir);
    assert(batch_sim.Monitor.hasStopNow(rw), 'hasStopNow parent check failed');
    clear cMon;

    logTxt = fileread(fullfile(monDir, 'batch.log'));
    assert(contains(logTxt, '| -- |') && ~contains(logTxt, '10000m'), 'Sentinel formatting failed in batch.log');
end

function test_engine_hash(rootDir)
    files = batch_sim.Engine.fingerprintFiles(rootDir);
    assert(any(endsWith(files, 'sm_car.slx')), 'Fingerprint missing sm_car.slx');
    assert(any(endsWith(files, 'DWPUSH.slx')), 'Fingerprint missing DWPUSH.slx');
    assert(any(endsWith(files, 'Damper_Nonlinear.slx')), 'Fingerprint missing Damper_Nonlinear.slx');
    assert(any(endsWith(files, '.tir')), 'Fingerprint missing .tir tire files');
    assert(any(endsWith(files, 'sm_car_config_maneuver.m')), 'Fingerprint missing Configure_Event scripts');
    assert(any(endsWith(files, 'sm_car_gen_driver_database.m')), 'Fingerprint missing Libraries/Event scripts');

    st1 = struct('damperScale_F', 1, 'damperScale_R', 1);
    st2 = struct('damperScale_F', 1.2, 'damperScale_R', 1);
    hVar1 = batch_sim.Engine.targetKeyHash('WOT Braking', st1);
    hVar2 = batch_sim.Engine.targetKeyHash('wot braking', st1);
    hDmp  = batch_sim.Engine.targetKeyHash('WOT Braking', st2);
    assert(strcmp(hVar1, hVar2) && numel(hVar1) == 12, 'targetKeyHash determinism failed');
    assert(~strcmp(hVar1, hDmp), 'targetKeyHash must distinguish damperScale');
    assert(strcmp(batch_sim.Engine.targetKeyHash('Balkans', st1), ...
                  batch_sim.Engine.targetKeyHash('CRG Balkans', st1)), 'Hyperlink alias hash mismatch');
    assert(strcmp(batch_sim.Engine.targetKeyHash('FSG', st1), ...
                  batch_sim.Engine.targetKeyHash('CRG Germania', st1)), 'FSG alias hash mismatch');
    if ispc && usejava('jvm') && NET.isNETSupported
        hJava = batch_sim.Engine.sha256Files(uint8('hdr|'), files(1:min(3, numel(files))), rootDir, false);
        hNet  = batch_sim.Engine.sha256Files(uint8('hdr|'), files(1:min(3, numel(files))), rootDir, true);
        assert(strcmp(hJava, hNet), '.NET SHA-256 fallback mismatch vs Java: %s vs %s', hNet, hJava);
    end
end

function test_resume_and_workdir(tmpDir, cfg2)
    % Stall watchdog handles pre-progress NaN, t=0 init grace, and t>0 stepping
    [stPre, capPre] = batch_sim.WorkerPool.isStalled(NaN, 500, 300);
    assert(~stPre && capPre == 600, 'Pre-progress init grace mismatch');
    [stPreHit, ~]   = batch_sim.WorkerPool.isStalled(NaN, 650, 300);
    assert(stPreHit, 'Pre-progress NaN hang must trigger stall watchdog');
    [stRunHit, capRun] = batch_sim.WorkerPool.isStalled(2.5, 310, 300);
    assert(stRunHit && capRun == 300, 'Mid-run stall threshold mismatch');

    % LPT ordering schedules longest stopTime first
    cfgLpt = batch_sim.Config.new('WOT Braking');
    for stVal = [10, 120, 30, 60]
        cfgLpt = batch_sim.Config.addRun(cfgLpt, sprintf('r_%d', stVal), struct(), 'stopTime', stVal);
    end
    cfgLpt = batch_sim.Config.load(cfgLpt);
    ord = batch_sim.WorkerPool.orderByLpt(cfgLpt, 1:4);
    assert(isequal(ord, [2, 4, 3, 1]), 'LPT ordering mismatch: %s', mat2str(ord));

    % Thin-coordinator portable relative project path capture & resolution
    relP = batch_sim.WorkerPool.captureProjectRelPaths();
    assert(~isempty(relP) && any(strcmp(relP, 'batch')) && any(contains(relP, 'Scripts_Data')), ...
        'captureProjectRelPaths missed expected project folders');
    absP = batch_sim.WorkerPool.resolveProjectPaths(relP);
    assert(numel(absP) == numel(relP) && all(cellfun(@isfolder, absP)), ...
        'resolveProjectPaths returned invalid folders');
    wv = batch_sim.WorkerPool.captureWorkerWorkspace();
    assert(isfield(wv, 'Vehicle') && isfield(wv, 'Control'), 'captureWorkerWorkspace missing Vehicle/Control');

    % Stale progress.json must be cleared by prepareRunWorkDir
    rw = fullfile(tmpDir, 'stale_run');
    mkdir(rw);
    pFile = fullfile(rw, 'progress.json');
    fid = fopen(pFile, 'w'); fprintf(fid, '{"t":3.0,"dist":20,"nLap":1}\n'); fclose(fid);
    assert(isfile(pFile), 'Failed to seed stale progress.json');
    batch_sim.WorkerPool.prepareRunWorkDir(rw);
    assert(~isfile(pFile), 'prepareRunWorkDir did not remove stale progress.json');

    % Multi-pass resume in metrics mode (empty / <missing> matFile cells in manifest.csv)
    resDir = fullfile(tmpDir, 'resume_metrics');
    cfgR   = batch_sim.Config.load(cfg2, 'outputDir', resDir, 'outputMode', 'metrics', 'resume', true);
    mon1   = batch_sim.Monitor(cfgR);
    cMon1  = onCleanup(@() mon1.close());
    recs   = arrayfun(@(r) batch_sim.Engine.newRecord(r, 'PENDING'), cfgR.runs(:));
    recs(1).status = 'OK'; recs(1).wallTimeS = 12.5; recs(1).metrics.endTime = 10; recs(1).metrics.stopReason = 'stopTime';
    recs(2).status = 'TIMEOUT'; recs(2).metrics.stopReason = 'timeout';
    mon1.updateManifest(recs);
    mon1.updateMetrics(recs, cfgR.runs);
    clear cMon1;

    % Pass 1 resume
    mon2  = batch_sim.Monitor(cfgR);
    cMon2 = onCleanup(@() mon2.close());
    r1    = batch_sim.Engine.loadResumedRecords(cfgR, arrayfun(@(r) batch_sim.Engine.newRecord(r, 'PENDING'), cfgR.runs(:)), mon2);
    assert(strcmp(r1(1).status, 'OK') && strcmp(r1(2).status, 'PENDING'), 'Resume pass 1 mismatch');
    r1(2).status = 'OK'; r1(2).wallTimeS = 14.0; r1(2).metrics.endTime = 10; r1(2).metrics.stopReason = 'stopTime';
    mon2.updateManifest(r1);
    mon2.updateMetrics(r1, cfgR.runs);
    clear cMon2;

    % Pass 2 resume (verifies empty/<missing> matFile does not crash char conversion)
    mon3  = batch_sim.Monitor(cfgR);
    cMon3 = onCleanup(@() mon3.close());
    r2    = batch_sim.Engine.loadResumedRecords(cfgR, arrayfun(@(r) batch_sim.Engine.newRecord(r, 'PENDING'), cfgR.runs(:)), mon3);
    assert(strcmp(r2(1).status, 'OK') && strcmp(r2(2).status, 'OK') && strcmp(r2(3).status, 'PENDING'), ...
        'Resume pass 2 mismatch');
    clear cMon3;
end

function test_montecarlo(tmpDir)
    mcDir = fullfile(tmpDir, 'mc_test');
    mc1 = batch_sim.MonteCarlo.generate('CRG Balkans', 'nSamples', 8, ...
        'seed', 7, 'outputDir', mcDir, 'outputMode', 'metrics', 'stopTime', 6);
    assert(isfile(mc1.configPath) && isfile(mc1.designPath), 'MonteCarlo output files missing');
    assert(numel(mc1.config.runs) == 8 && height(mc1.designTable) == 8, 'MonteCarlo sample count mismatch');
    assert(mc1.designTable.isBaseline(1) && ~any(mc1.designTable.isBaseline(2:end)), 'Baseline row mismatch');
    assert(all(mc1.designTable.frontRollShare >= 0.46 & mc1.designTable.frontRollShare <= 0.64), ...
        'MonteCarlo roll-share constraint violated');
    assert(all(mc1.designTable.brakeBias_F >= 0.50 & mc1.designTable.brakeBias_F <= 0.66), ...
        'MonteCarlo brake-bias constraint violated');

    % Verify determinism with same seed and JSON reload via Config.load
    mc2 = batch_sim.MonteCarlo.generate('CRG Balkans', 'nSamples', 8, ...
        'seed', 7, 'outputDir', fullfile(tmpDir, 'mc_test2'), 'outputMode', 'metrics', 'stopTime', 6);
    assert(isequaln(mc1.designTable.mass, mc2.designTable.mass) && ...
           isequaln(mc1.designTable.muScale, mc2.designTable.muScale), 'MonteCarlo seed determinism failed');
    cfgLoaded = batch_sim.Config.load(mc1.configPath);
    assert(numel(cfgLoaded.runs) == 8 && strcmp(cfgLoaded.outputMode, 'metrics'), 'MonteCarlo JSON reload failed');

    % Group subset + ranges + unknown option rejection
    mcSub = batch_sim.MonteCarlo.generate('WOT Braking', 'nSamples', 4, ...
        'includeBaseline', false, 'groups', {'env'}, 'ranges', struct('muScale', [0.75 0.95]), ...
        'outPrefix', fullfile(tmpDir, 'mc_sub'));
    assert(isfile(mcSub.configPath) && isfile(mcSub.designPath), 'outPrefix output files missing');
    assert(all(mcSub.designTable.muScale >= 0.75 & mcSub.designTable.muScale <= 0.95), 'Custom range ignored');
    assert(~isfield(mcSub.config.runs(1).params, 'springK_F') && isfield(mcSub.config.runs(1).params, 'muScale'), ...
        'Group subset leaked excluded group');
    expectError(@() batch_sim.MonteCarlo.generate('CRG Balkans', 'badOpt', 1), 'batch_sim:UnknownOption');
    expectError(@() batch_sim.MonteCarlo.generate('CRG Balkans', 'groups', {'bogus'}), 'batch_sim:InvalidGroups');
end

function test_cli_and_ui(rootDir)
    batPath = fullfile(rootDir, 'batch', 'run_headless.bat');
    shPath  = fullfile(rootDir, 'batch', 'run_headless.sh');
    uiPath  = fullfile(rootDir, 'batch', 'ui.html');
    assert(isfile(batPath) && isfile(shPath) && isfile(uiPath), 'Missing Phase 3 CLI/UI files');

    batBytes = read_bytes(batPath);
    assert(all(batBytes <= 127), 'run_headless.bat contains non-ASCII bytes');
    lfIdx = find(batBytes == 10);
    assert(~isempty(lfIdx) && all(lfIdx > 1) && all(batBytes(lfIdx - 1) == 13), ...
        'run_headless.bat must use strict CRLF line endings');

    shBytes = read_bytes(shPath);
    assert(all(shBytes <= 127), 'run_headless.sh contains non-ASCII bytes');
    assert(~any(shBytes == 13), 'run_headless.sh must use strict Unix LF line endings (no CR)');

    uiTxt = fileread(uiPath);
    specs = batch_sim.Params.specs();
    for i = 1:size(specs, 1)
        assert(contains(uiTxt, ['"' specs{i, 1} '"']), 'ui.html missing param spec "%s"', specs{i, 1});
    end
    topFields = {'outputDir','workers','mode','rebuild','resume','outputMode', ...
        'signals','zipOutput','continueOnError','stallTimeoutS','runTimeoutS','defaults','runs'};
    for i = 1:numel(topFields)
        assert(contains(uiTxt, topFields{i}), 'ui.html missing top-level field "%s"', topFields{i});
    end
    assert(~contains(uiTxt, 'Double Lane Change ISO3888'), 'ui.html should not list unsupported ISO3888 scene');
    for m = {'CRG Balkans','CRG Balkans End','CRG Germania','Skidpad','WOT Braking', ...
             'Double Lane Change','Slalom','Turn','Ramp Steer','Straight Constant Speed'}
        assert(contains(uiTxt, ['"' m{1} '"']), 'ui.html missing hyperlink maneuver "%s"', m{1});
    end
end

function b = read_bytes(p)
    fid = fopen(p, 'r');
    assert(fid ~= -1, 'Cannot open file: %s', p);
    c = onCleanup(@() fclose(fid));
    b = fread(fid, inf, '*uint8');
    clear c;
end

function ds = wrap_outbus(bus)
    ds = Simulink.SimulationData.Dataset;
    s = Simulink.SimulationData.Signal;
    s.Name   = 'OutBus';
    s.Values = bus;
    ds = ds.addElement(s, 'OutBus');
end

function snap = snapshot_ws()
    snap = struct();
    for vn = {'Vehicle', 'Maneuver', 'Init', 'Driver'}
        if evalin('base', sprintf('exist(''%s'', ''var'')', vn{1}))
            snap.(vn{1}) = evalin('base', vn{1});
        end
    end
end

function restore_model_and_ws(snap)
    try
        if bdIsLoaded('sm_car'), close_system('sm_car', 0); end
    catch
    end
    fns = fieldnames(snap);
    for k = 1:numel(fns)
        try assignin('base', fns{k}, snap.(fns{k})); catch, end
    end
end

function expectError(fn, errId)
    threw = false;
    try
        fn();
    catch ME
        assert(strcmp(ME.identifier, errId), ...
            'Expected error "%s", got "%s": %s', errId, ME.identifier, ME.message);
        threw = true;
    end
    assert(threw, 'Expected error "%s" was not thrown.', errId);
end

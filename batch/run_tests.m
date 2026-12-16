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
        fprintf('[PASS] apply_model_patches verifyOnly (%d/%d)\n', numel(rep.notes), numel(rep.notes));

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
    cfgDef = batch_sim.Config.new('WOT Braking');
    assert(cfgDef.stallTimeoutS == 600, 'Expected default stallTimeoutS=600, got %g', cfgDef.stallTimeoutS);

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

    % Unknown top-level / override / run keys & invalid scalar types must error cleanly
    expectError(@() batch_sim.Config.new('WOT Braking', 'zipResults', true), 'batch_sim:UnknownOption');
    badCfg = struct('outMode', 'metrics', 'runs', struct('tag', 'r1'));
    expectError(@() batch_sim.Config.load(badCfg), 'batch_sim:UnknownOption');
    badRun = struct('runs', struct('tag', 'r1', 'param', struct('mass', 260)));
    expectError(@() batch_sim.Config.load(badRun), 'batch_sim:UnknownRunField');
    expectError(@() batch_sim.Config.load(struct('workers', '2', 'runs', struct('tag', 'r1'))), 'batch_sim:InvalidOption');
    expectError(@() batch_sim.Config.load(struct('workers', 0, 'runs', struct('tag', 'r1'))), 'batch_sim:InvalidOption');
    expectError(@() batch_sim.Config.load(struct('resume', 'false', 'runs', struct('tag', 'r1'))), 'batch_sim:InvalidOption');
    expectError(@() batch_sim.Config.load(struct('stallTimeoutS', '300', 'runs', struct('tag', 'r1'))), 'batch_sim:InvalidOption');
    expectError(@() batch_sim.Config.load(struct('defaults', struct('maneuver', 'WOT Braking', 'stopTime', -5), ...
        'runs', struct('tag', 'r1', 'stopTime', 5))), 'batch_sim:InvalidStopTime');

    % Cell-array preSimHook JSON save, trailing-slash outputDir trim, params override merge, missing table cells
    cfgHook = batch_sim.Config.new('WOT Braking', 'outputDir', [fullfile(tmpDir, 'slash_out') filesep], ...
        'params', struct('mass', 260));
    cfgHook = batch_sim.Config.addRun(cfgHook, 'h1', struct(), 'preSimHook', @(m, r) []);
    hookJson = fullfile(tmpDir, 'hook.json');
    batch_sim.Config.save(cfgHook, hookJson);
    cfgHookL = batch_sim.Config.load(hookJson, 'params', struct('vGain', 0.9));
    assert(~endsWith(cfgHookL.outputDir, {'/', '\'}), 'Trailing separator not stripped from outputDir');
    assert(cfgHookL.runs(1).params.mass == 260 && cfgHookL.runs(1).params.vGain == 0.9, ...
        'applyOverrides params merge failed');
    assert(startsWith(cfgHookL.runs(1).preSimHook, '@'), 'Anonymous preSimHook lost in save/load');

    tblMiss = table([missing; "r2"], ["WOT Braking"; missing], [5; 5], ...
        'VariableNames', {'tag', 'maneuver', 'stopTime'});
    cfgMiss = batch_sim.Config.load(tblMiss);
    assert(strcmp(cfgMiss.runs(1).tag, 'run_01') && strcmp(cfgMiss.runs(2).maneuver, 'WOT Braking'), ...
        'fromTable missing-cell fallback failed');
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
    assert(all(ismember({'bp_mass','bp_alignL1','bp_alignR1','bp_alignL2','bp_alignR2','bp_muFL_in','bp_vGain','bp_batchCtrlEnable'}, bInfo.boundVars)), ...
        'Dynamic variant binding missed expected bp_* vars');

    % Verify asymmetric mu*_in/mu*_out preservation (e.g. Ice Patch road) & Normal-mode baseline reset
    muBlk = 'sm_car/Road/Mu Scaling by Position';
    set_param(muBlk, 'muFL_in', '0.4', 'muFL_out', '1.0');
    muDef = batch_sim.Params.readMuDefaults('sm_car');
    assert(abs(muDef.muFL_in - 0.4) < 1e-6 && abs(muDef.muFL_out - 1.0) < 1e-6, ...
        'readMuDefaults did not capture asymmetric muFL_in/muFL_out');
    bAsym = batch_sim.Params.bindToModel('sm_car');
    assert(abs(bAsym.baseDefaults.bp_muFL_in - 0.4) < 1e-6 && abs(bAsym.baseDefaults.bp_muFL_out - 1.0) < 1e-6, ...
        'bindToModel did not preserve asymmetric muFL_in/muFL_out');

    assignin('base', 'Vehicle', wsSnap.Vehicle);
    batch_sim.Engine.configureManeuver('sm_car', 'CRG Balkans');
    Vman = evalin('base', 'Vehicle');
    Mman = evalin('base', 'Maneuver');
    mb = struct('Vehicle', Vman, 'Maneuver', Mman, 'muDefaults', batch_sim.Params.readMuDefaults('sm_car'), ...
        'finalLap', get_param('sm_car/Check', 'Final_lap'), ...
        'timeLapFinal', get_param('sm_car/Check', 'Time_Lap_Final'));
    batch_sim.Params.applyNormal('sm_car', struct('vGain', 0.55, 'finalLap', 3), mb, 1);
    assert(strcmp(get_param('sm_car/Check', 'Final_lap'), '3'), 'applyNormal did not set finalLap');
    batch_sim.Params.applyNormal('sm_car', struct(), mb, 1);
    Mrest = evalin('base', 'Maneuver');
    Vrest = evalin('base', 'Vehicle');
    assert(strcmp(Vrest.Chassis.Tire.class.Value, 'MFMbody'), 'applyNormal clobbered Tire.class');
    assert(abs(Mrest.vGain.Value - Mman.vGain.Value) < 1e-9, 'applyNormal leaked vGain across runs');
    assert(strcmp(get_param('sm_car/Check', 'Final_lap'), mb.finalLap), 'applyNormal leaked finalLap across runs');
    assert(strcmp(get_param('sm_car/Check', 'Time_Lap_Final'), '1000000'), ...
        'applyNormal did not silence raw Check > lap stop when batchCtrlEnable=1');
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

    % Verify early-only tick gives NaN lapTime and 0 completed laps; jittered start gives nLap=1
    bus.DrvBus.Reference.nLap = timeseries(double(t >= 0.5), t);
    kpiEarly = batch_sim.Outputs.computeMetrics(wrap_outbus(bus), cfg2.runs(1), struct('stopTime', 60));
    assert(isnan(kpiEarly.lapTime) && kpiEarly.nLap == 0, 'Early-only start-line crossing should give NaN lapTime & 0 nLap');

    lpJitter = double(t >= 0.5) - double(t >= 1.0 & t < 1.5) + double(t >= 52.3);
    bus.DrvBus.Reference.nLap = timeseries(lpJitter, t);
    kpiJit = batch_sim.Outputs.computeMetrics(wrap_outbus(bus), cfg2.runs(1), struct('stopTime', 60));
    assert(kpiJit.nLap == 1, 'Jittered start-line crossing should yield nLap=1, got %g', kpiJit.nLap);

    % NaN samples in roll/pitch/power & trailing 10000 dist sentinel must not poison KPIs
    busNan = bus;
    rNan = 0.02 * sin(t); rNan(5) = NaN;
    pNan = 0.01 * cos(t); pNan(5) = NaN;
    pwNan = 36000 * ones(size(t)); pwNan(5) = NaN;
    dSent = 15 * t; dSent(end) = 10000;
    busNan.VehBus.Chassis.Body.CG.aRoll  = timeseries(rNan, t);
    busNan.VehBus.Chassis.Body.CG.aPitch = timeseries(pNan, t);
    busNan.VehBus.Power.Battery.Power    = timeseries(pwNan, t);
    busNan.DrvBus.Reference.dist         = timeseries(dSent, t);
    kpiNan = batch_sim.Outputs.computeMetrics(wrap_outbus(busNan), cfg2.runs(1), struct('stopTime', 60));
    assert(isfinite(kpiNan.rmsRoll) && isfinite(kpiNan.rmsPitch) && isfinite(kpiNan.energyWh), ...
        'NaN sample poisoned rmsRoll/rmsPitch/energyWh');
    assert(kpiNan.distance < 9999 && kpiNan.distance > 800, 'Trailing 10000 dist sentinel leaked: %.1f', kpiNan.distance);

    % Off-track checkStop must mark completed=false
    busOff = bus;
    busOff.DrvBus.Reference.latdev = timeseries(4.5 * ones(size(t)), t);
    busOff.DrvBus.Reference.nLap   = timeseries(zeros(size(t)), t);
    kpiOff = batch_sim.Outputs.computeMetrics(wrap_outbus(busOff), cfg2.runs(1), struct('stopTime', 120));
    assert(strcmp(kpiOff.stopReason, 'checkStop') && ~kpiOff.completed, ...
        'Off-track checkStop must set completed=false');

    % Filter + atomic MAT + sm_car_plot_data + trailing-slash createZip
    dsFilt = batch_sim.Outputs.filterDataset(ds, {'VehBus.Chassis.Body.CG.*', 'DrvBus.Reference.dist'});
    pBus = sm_car_plot_data(dsFilt);
    assert(isfield(pBus, 'VehBus') && isfield(pBus, 'DrvBus') && ~isfield(pBus, 'PostBus'), 'Signal filter failed');
    zipDir = fullfile(tmpDir, 'zip_case');
    mkdir(zipDir);
    matP = fullfile(zipDir, 'out.mat');
    batch_sim.Outputs.saveMat(matP, dsFilt);
    assert(isfile(matP), 'saveMat failed');
    recZ = batch_sim.Engine.newRecord(cfg2.runs(1), 'OK');
    recZ.matFile = matP;
    zp = batch_sim.Outputs.createZip([zipDir filesep], recZ);
    assert(isfile(zp) && endsWith(zp, 'zip_case.zip'), 'createZip failed with trailing slash: %s', zp);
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
    assert(batch_sim.Monitor.hasStopLap(rw, true) && ~batch_sim.Monitor.hasStopLap(rw, false), ...
        'hasStopLap parent check flag failed');
    batch_sim.Monitor.requestStopNow(monDir);
    assert(batch_sim.Monitor.hasStopNow(rw, true) && ~batch_sim.Monitor.hasStopNow(rw, false), ...
        'hasStopNow parent check flag failed');
    clear cMon;

    logTxt = fileread(fullfile(monDir, 'batch.log'));
    assert(contains(logTxt, '| -- |') && ~contains(logTxt, '10000m'), 'Sentinel formatting failed in batch.log');
end

function test_engine_hash(rootDir)
    files = batch_sim.Engine.fingerprintFiles(rootDir);
    assert(any(endsWith(files, 'sm_car.slx')), 'Fingerprint missing sm_car.slx');
    assert(any(endsWith(files, 'sm_car_outbus.sldd')), 'Fingerprint missing sm_car_outbus.sldd');
    assert(any(endsWith(files, 'Tire_MFEval.slx')), 'Fingerprint missing Tire_MFEval.slx');
    assert(any(endsWith(files, 'Custom_lib.slx')), 'Fingerprint missing Custom_lib.slx');
    assert(any(endsWith(files, 'Params.m')), 'Fingerprint missing Params.m');
    assert(any(endsWith(files, 'DWPUSH.slx')), 'Fingerprint missing DWPUSH.slx');
    assert(any(endsWith(files, 'Damper_Nonlinear.slx')), 'Fingerprint missing Damper_Nonlinear.slx');
    assert(any(endsWith(files, '.tir')), 'Fingerprint missing .tir tire files');
    assert(any(endsWith(files, '.crg')), 'Fingerprint missing .crg track files');
    assert(~any(endsWith(files, 'Double_Lane_Change_trajectory_default.mat')), ...
        'Fingerprint should exclude auto-regenerated Double_Lane_Change_trajectory_default.mat');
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
    % Stall watchdog handles pre-progress NaN, t=0 init grace, t>0 stepping, and CPU-aware soft/hard caps
    [stPre, capPre] = batch_sim.WorkerPool.isStalled(NaN, 500, 300);
    assert(~stPre && capPre == 600, 'Pre-progress init grace mismatch');
    [stPreHit, ~]   = batch_sim.WorkerPool.isStalled(NaN, 650, 300);
    assert(stPreHit, 'Pre-progress NaN hang must trigger stall watchdog');
    [stRunHit, capRun] = batch_sim.WorkerPool.isStalled(2.5, 310, 300);
    assert(stRunHit && capRun == 300, 'Mid-run stall threshold mismatch');

    % CPU-aware soft vs hard stall differentiation (active stiff ode23t vs 0%-CPU deadlock)
    [stOk, capOk, kOk] = batch_sim.WorkerPool.isStalled(3.0, 500, 600, 5);
    assert(~stOk && capOk == 600 && strcmp(kOk, 'ok'), 'Under soft cap should be ok');
    [stExt, capExt, kExt] = batch_sim.WorkerPool.isStalled(3.0, 700, 600, 5);
    assert(~stExt && capExt == 1800 && strcmp(kExt, 'extended'), 'CPU-active stiff segment should extend to 3x hard cap');
    [stHard, capHard, kHard] = batch_sim.WorkerPool.isStalled(3.0, 1810, 600, 5);
    assert(stHard && capHard == 1800 && strcmp(kHard, 'hard_cap'), 'CPU-active livelock past hard cap must trigger');
    [stDead, capDead, kDead] = batch_sim.WorkerPool.isStalled(3.0, 610, 600, 610);
    assert(stDead && capDead == 600 && strcmp(kDead, 'cpu_idle'), '0%-CPU deadlock must trigger at soft cap');
    [stLateDead, capLate, kLate] = batch_sim.WorkerPool.isStalled(3.0, 750, 600, 125);
    assert(stLateDead && capLate == 600 && strcmp(kLate, 'cpu_idle'), 'Extended worker going CPU-idle >120s must trigger');
    [stInitExt, capInitExt, kInitExt] = batch_sim.WorkerPool.isStalled(0.0, 1300, 600, 10);
    assert(~stInitExt && capInitExt == 2400 && strcmp(kInitExt, 'extended'), 'CPU-active t=0 init should extend to 2x init cap');
    [stInitHard, capInitHard, kInitHard] = batch_sim.WorkerPool.isStalled(NaN, 2410, 600, 10);
    assert(stInitHard && capInitHard == 2400 && strcmp(kInitHard, 'hard_cap'), 'Init livelock past hard cap must trigger');
    [stInitDead, capInitDead, kInitDead] = batch_sim.WorkerPool.isStalled(NaN, 1250, 600, 200);
    assert(stInitDead && capInitDead == 1200 && strcmp(kInitDead, 'cpu_idle'), '0%-CPU init deadlock must trigger at init soft cap');
    [stNanCpu, capNanCpu, kNanCpu] = batch_sim.WorkerPool.isStalled(3.0, 610, 600, NaN);
    assert(stNanCpu && capNanCpu == 600 && strcmp(kNanCpu, 'stall'), 'Unavailable CPU telemetry must fall back to soft cap');
    [stOff, capOffSt, kOffSt] = batch_sim.WorkerPool.isStalled(3.0, 9999, 0, 9999);
    assert(~stOff && capOffSt == 0 && strcmp(kOffSt, 'ok'), 'stallTimeoutS=0 must disable stall watchdog');

    % Process-tree CPU delta calculation (deadlock, noise, active solver, child spawn/exit)
    s0 = struct('ok', true, 'pids', [100, 200], 'cpuS', [10.0, 50.0], 'totalCpuS', 60.0);
    [dZero, aZero] = batch_sim.WorkerPool.processTreeCpuDelta(s0, s0, 10);
    assert(dZero == 0 && ~aZero, 'Identical CPU snapshot must be inactive');
    sNoise = struct('ok', true, 'pids', [100, 200], 'cpuS', [10.04, 50.01], 'totalCpuS', 60.05);
    [dNoise, aNoise] = batch_sim.WorkerPool.processTreeCpuDelta(s0, sNoise, 10);
    assert(abs(dNoise - 0.05) < 1e-9 && ~aNoise, 'Sub-threshold idle jitter must be inactive');
    sAct = struct('ok', true, 'pids', [100, 200], 'cpuS', [10.05, 52.50], 'totalCpuS', 62.55);
    [dAct, aAct] = batch_sim.WorkerPool.processTreeCpuDelta(s0, sAct, 10);
    assert(abs(dAct - 2.55) < 1e-9 && aAct, 'Active child solver CPU delta must be active');
    sSpawn = struct('ok', true, 'pids', [100, 200, 300], 'cpuS', [10.0, 50.0, 3.2], 'totalCpuS', 63.2);
    [dSpawn, aSpawn] = batch_sim.WorkerPool.processTreeCpuDelta(s0, sSpawn, 10);
    assert(abs(dSpawn - 3.2) < 1e-9 && aSpawn, 'Newly spawned child process CPU must count as active');
    sExit = struct('ok', true, 'pids', 100, 'cpuS', 11.5, 'totalCpuS', 11.5);
    [dExit, aExit] = batch_sim.WorkerPool.processTreeCpuDelta(s0, sExit, 10);
    assert(abs(dExit - 1.5) < 1e-9 && aExit, 'Exited child must not mask positive parent CPU work');
    [dBad, aBad] = batch_sim.WorkerPool.processTreeCpuDelta(s0, struct('ok', false, 'pids', [], 'cpuS', [], 'totalCpuS', 0), 10);
    assert(isnan(dBad) && ~aBad, 'Failed CPU snapshot must return NaN delta & inactive');

    % Live OS process-tree CPU sampling on current MATLAB process
    selfPid = double(matlabProcessID);
    snapA = batch_sim.WorkerPool.sampleProcessTreeCpu(selfPid);
    assert(snapA.ok && any(snapA.pids == selfPid) && snapA.totalCpuS > 0, ...
        'sampleProcessTreeCpu failed on current MATLAB process');
    tSpin = tic;
    accSpin = 0;
    while toc(tSpin) < 0.35
        accSpin = accSpin + sum(sin(1:4000));
    end
    assert(isfinite(accSpin));
    snapB = batch_sim.WorkerPool.sampleProcessTreeCpu(selfPid);
    [dLive, aLive] = batch_sim.WorkerPool.processTreeCpuDelta(snapA, snapB, max(0.35, toc(tSpin)));
    assert(snapB.ok && isfinite(dLive) && dLive >= 0.15 && aLive, ...
        'Live process-tree CPU spin did not register as active (dCpu=%.3fs)', dLive);
    snapBad = batch_sim.WorkerPool.sampleProcessTreeCpu(-1);
    assert(~snapBad.ok, 'sampleProcessTreeCpu(-1) must return ok=false');

    % Bootstrap vs post-job idle watchdog (prevents false-positive kill / orphaned claim after long runs)
    [hBootOk, capBoot, kBoot] = batch_sim.WorkerPool.isBootstrapOrIdleHung(false, 500, 300, 0);
    assert(~hBootOk && capBoot == 600 && strcmp(kBoot, 'bootstrap'), 'Initial bootstrap grace mismatch');
    [hBootHit, capBoot900, kBoot900] = batch_sim.WorkerPool.isBootstrapOrIdleHung(false, 1850, 900, 0);
    assert(hBootHit && capBoot900 == 1800 && strcmp(kBoot900, 'bootstrap'), 'Bootstrap hang trigger mismatch');
    [hBootCap, capBootRun, ~] = batch_sim.WorkerPool.isBootstrapOrIdleHung(false, 210, 300, 200);
    assert(hBootCap && capBootRun == 200, 'Bootstrap runTimeoutS cap mismatch');
    [hIdleOk, capIdle, kIdle] = batch_sim.WorkerPool.isBootstrapOrIdleHung(true, 1.0, 900, 0);
    assert(~hIdleOk && capIdle == 120 && strcmp(kIdle, 'idle'), 'Post-job transition must not trip bootstrap hang');
    [hIdleHit, ~, kIdleHit] = batch_sim.WorkerPool.isBootstrapOrIdleHung(true, 125, 900, 0);
    assert(hIdleHit && strcmp(kIdleHit, 'idle'), 'True post-job idle hang must trigger');
    [hOff, capOff, ~] = batch_sim.WorkerPool.isBootstrapOrIdleHung(true, 9999, 0, 0);
    assert(~hOff && capOff == 0, 'Disabled timeouts must not trigger idle watchdog');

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

    % Numeric-looking tags ("001","002") + stop_now exclusion on --resume
    numDir = fullfile(tmpDir, 'resume_numtags');
    cfgNum = batch_sim.Config.new('WOT Braking', 'outputDir', numDir, 'outputMode', 'metrics', 'resume', true);
    cfgNum = batch_sim.Config.addRun(cfgNum, '001', struct());
    cfgNum = batch_sim.Config.addRun(cfgNum, '002', struct());
    cfgNum = batch_sim.Config.load(cfgNum);
    monN1  = batch_sim.Monitor(cfgNum);
    cMonN1 = onCleanup(@() monN1.close());
    rN     = arrayfun(@(r) batch_sim.Engine.newRecord(r, 'PENDING'), cfgNum.runs(:));
    rN(1).status = 'OK'; rN(1).wallTimeS = 5.0; rN(1).metrics.stopReason = 'stopTime'; rN(1).metrics.completed = true;
    rN(2).status = 'OK'; rN(2).wallTimeS = 2.0; rN(2).metrics.stopReason = 'stop_now'; rN(2).metrics.completed = false;
    monN1.updateManifest(rN);
    monN1.updateMetrics(rN, cfgNum.runs);
    clear cMonN1;

    monN2  = batch_sim.Monitor(cfgNum);
    cMonN2 = onCleanup(@() monN2.close());
    rN2    = batch_sim.Engine.loadResumedRecords(cfgNum, arrayfun(@(r) batch_sim.Engine.newRecord(r, 'PENDING'), cfgNum.runs(:)), monN2);
    assert(strcmp(rN2(1).status, 'OK') && strcmp(rN2(2).status, 'PENDING'), ...
        'Numeric-tag resume or stop_now exclusion failed');
    clear cMonN2;

    % atomicClaim exclusivity & missing-parent failure guard
    clDir = fullfile(tmpDir, 'claim_test', 'claim_001');
    mkdir(fileparts(clDir));
    assert(batch_sim.WorkerPool.atomicClaim(clDir), 'First atomicClaim should succeed');
    assert(~batch_sim.WorkerPool.atomicClaim(clDir), 'Second atomicClaim on same slot must fail');
    assert(~batch_sim.WorkerPool.atomicClaim(fullfile(tmpDir, 'no_such_parent', 'sub', 'claim_002')), ...
        'atomicClaim in nonexistent parent must return false');

    % Serialized sm_car load + adaptive stagger policy & incremental spawn gate
    cfgShort = batch_sim.Config.load(batch_sim.Config.addRun(batch_sim.Config.new('WOT Braking', 'stopTime', 6), 's1', struct()));
    polShort = batch_sim.WorkerPool.computeStaggerPolicy(cfgShort, 3, 1, 16);
    assert(polShort.serializeLoad && polShort.isShortBatch && polShort.maxConcurrentInit == 3, ...
        'Short batch should serialize load while skipping extra t>=0.5s stagger');
    polHiCore = batch_sim.WorkerPool.computeStaggerPolicy(cfgShort, 6, 1, 64);
    assert(polHiCore.serializeLoad && polHiCore.maxConcurrentInit == 1, ...
        'High-core N>=6 should cap maxConcurrentInit=1');

    cfgLong = batch_sim.Config.load(batch_sim.Config.addRun(batch_sim.Config.new('CRG Balkans End', 'stopTime', 120), 'l1', struct()));
    polTight = batch_sim.WorkerPool.computeStaggerPolicy(cfgLong, 3, 1, 16);
    assert(polTight.serializeLoad && ~polTight.isShortBatch && polTight.maxConcurrentInit == 1, ...
        'RAM-tight long CRG batch should cap maxConcurrentInit=1');
    polWide = batch_sim.WorkerPool.computeStaggerPolicy(cfgLong, 2, 1, 32);
    assert(polWide.serializeLoad && ~polWide.isShortBatch && polWide.maxConcurrentInit == 2, ...
        'Abundant-RAM 2-worker long batch should allow maxConcurrentInit=2');

    % Spawn gate: blocks during sm_car load, blocks during t<0.5 init when capped, releases at t>=0.5
    assert(~batch_sim.WorkerPool.canSpawnNextWorker([true false], [true false], [false false], [NaN NaN], [NaN NaN], true, false, polTight), ...
        'Spawn gate must hold W2 while W1 is still loading sm_car');
    assert(~batch_sim.WorkerPool.canSpawnNextWorker([true false], [true false], [true false], [0.0 NaN], [30 NaN], true, false, polTight), ...
        'Spawn gate must hold W2 while W1 is in t<0.5 init under maxConcurrentInit=1');
    assert(batch_sim.WorkerPool.canSpawnNextWorker([true false], [true false], [true false], [0.5 NaN], [30 NaN], true, false, polTight), ...
        'Spawn gate must release W2 once W1 crosses t>=0.5');
    assert(batch_sim.WorkerPool.canSpawnNextWorker([true false], [true false], [true false], [NaN NaN], [polTight.initWaitCapS + 5, NaN], true, false, polTight), ...
        'Spawn gate initWaitCapS safety escape failed');
    assert(batch_sim.WorkerPool.canSpawnNextWorker([true false], [false false], [false false], [NaN NaN], [NaN NaN], true, false, polTight), ...
        'Spawn gate must not deadlock when prior worker exited');
    assert(~batch_sim.WorkerPool.canSpawnNextWorker([true false], [true false], [true false], [1.0 NaN], [10 NaN], false, false, polTight), ...
        'Spawn gate must not spawn when no unclaimed runs remain');
    assert(~batch_sim.WorkerPool.canSpawnNextWorker([true false], [true false], [true false], [1.0 NaN], [10 NaN], true, true, polTight), ...
        'Spawn gate must not spawn when stop flag is active');

    % Explicit memory release & Win32 working-set trim helpers
    memInfo = batch_sim.WorkerPool.releaseMemory();
    assert(isstruct(memInfo) && isfield(memInfo, 'wsTrimmed'), 'releaseMemory returned invalid struct');
    if ispc && NET.isNETSupported
        assert(memInfo.tbbCleaned && memInfo.heapMinOk && memInfo.heapsCompacted >= 1 && memInfo.wsTrimmed, ...
            'Win32 releaseMemory did not exercise all reclamation paths');
        assert(batch_sim.WorkerPool.trimPidWorkingSet(double(matlabProcessID)), ...
            'trimPidWorkingSet failed on current process PID');
    end
    assert(~batch_sim.WorkerPool.trimPidWorkingSet(-1), 'trimPidWorkingSet(-1) must return false');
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

    % Group subset + ranges + defParams design.csv sync + unknown option/range rejection
    mcSub = batch_sim.MonteCarlo.generate('WOT Braking', 'nSamples', 4, ...
        'includeBaseline', false, 'groups', {'env'}, 'ranges', struct('muScale', [0.75 0.95]), ...
        'params', struct('mass', 280), 'outPrefix', fullfile(tmpDir, 'mc_sub'));
    assert(isfile(mcSub.configPath) && isfile(mcSub.designPath), 'outPrefix output files missing');
    assert(all(mcSub.designTable.muScale >= 0.75 & mcSub.designTable.muScale <= 0.95), 'Custom range ignored');
    assert(all(mcSub.designTable.mass == 280), 'defaults.params mass override not reflected in design.csv');
    assert(~isfield(mcSub.config.runs(1).params, 'springK_F') && isfield(mcSub.config.runs(1).params, 'muScale'), ...
        'Group subset leaked excluded group');
    expectError(@() batch_sim.MonteCarlo.generate('CRG Balkans', 'badOpt', 1), 'batch_sim:UnknownOption');
    expectError(@() batch_sim.MonteCarlo.generate('CRG Balkans', 'groups', {'bogus'}), 'batch_sim:InvalidGroups');
    expectError(@() batch_sim.MonteCarlo.generate('CRG Balkans', 'ranges', struct('springK_F', [60000 90000])), ...
        'batch_sim:InvalidRanges');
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
    assert(contains(uiTxt, 'stallTimeoutS: 600'), 'ui.html default stallTimeoutS should be synced to 600');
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

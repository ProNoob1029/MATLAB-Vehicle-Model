function summary = sm_car_batch_sim(userCfg)
%SM_CAR_BATCH_SIM Batch-simulate sm_car maneuvers and export SDI-format .mat files.
%
%   summary = sm_car_batch_sim()
%   summary = sm_car_batch_sim(userCfg)
%
%   Automates running multiple maneuvers back-to-back in SSVT_FSAE (sm_car.slx),
%   resetting vehicle/control/scene/model parameters to a clean baseline before
%   every run, applying optional parameter-tweak hooks (tire friction, vehicle
%   mass, torque vectoring / controller mode, custom callback), and exporting
%   each run's logged dataset as:
%       data = out.yout             (Simulink.SimulationData.Dataset, OutBus)
%   (or legacy out.logsout_sm_car when SignalLogging is enabled),
%   matching Simulation Data Inspector's MAT-file export format and
%   sm_car_plot_data(data), plus an optional compressed .zip archive and a
%   batch_manifest.csv summary.
%
%   TARGET MANEUVERS SUPPORTED (default list excludes Slalom):
%     All sm_car.slx hyperlink-table maneuvers (aside from Slalom):
%       - 'WOT Braking'             (alias: 'Accel/Decel')        [native, MFEval]
%       - 'Turn'                    (alias: 'Constant Steer')     [native, MFEval]
%       - 'Ramp Steer'                                            [native, MFEval]
%       - 'Double Lane Change'      (alias: 'DLC')                [native, MFEval]
%       - 'Skidpad'                                               [native, MFEval]
%       - 'CRG Balkans'             (alias: 'Balkans')            [native, MFMbody]
%       - 'CRG Balkans End'         (alias: 'Balkans Endurance')  [native, MFMbody]
%       - 'CRG Germania'            (alias: 'FSG')                [native, MFMbody]
%       - 'Straight Constant Speed' (alias: 'Constant Speed')     [native, MFEval]
%     Plus additional requested maneuvers:
%       - 'Double Lane Change ISO3888'  (native Init/Maneuver/Driver on Plane Grid)
%       - 'Low Speed Steer'             (native if present, else open-loop fallback)
%       - 'Mallory Park'                (native if present, else repo trajectory)
%       - 'Mallory Park CCW'            (native if present, else reversed trajectory)
%
%   ADDITIONAL NATIVE SSVT_FSAE MANEUVERS YOU CAN ADD TO cfg.runs:
%     'CRG Hockenheim', 'CRG Hockenheim F', 'CRG Balkans F',
%     'CRG Balkans End F', 'CRG Germania F', 'CRG Dej Wide F',
%     'Slalom' (once configured)
%
%   EXAMPLES:
%     % 1) Run the default batch defined in default_config() below:
%     summary = sm_car_batch_sim();
%
%     % 2) Run a config exported from sm_car_batch_ui.html:
%     summary = sm_car_batch_sim('batch_config.json');
%
%     % 3) Run a quick subset with parameter tweaks and ZIP export:
%     cfg = struct();
%     cfg.createZip = true;
%     cfg.runs = { ...
%         struct('maneuver', 'WOT Braking', 'tag', 'baseline'), ...
%         struct('maneuver', 'WOT Braking', 'tag', 'wet_mu065', 'muScale', 0.65), ...
%         struct('maneuver', 'Skidpad',     'tag', 'heavy_tv',  'massDeltaKg', 30, 'tvEnable', true) ...
%     };
%     summary = sm_car_batch_sim(cfg);
%
%     % 4) Pass custom maneuver list as a cell array shorthand:
%     summary = sm_car_batch_sim(struct('maneuvers', {{'WOT Braking', 'Skidpad'}}));

    if nargin < 1 || isempty(userCfg)
        userCfg = struct();
    elseif ischar(userCfg) || (isstring(userCfg) && isscalar(userCfg))
        jsonPath = char(userCfg);
        if exist(jsonPath, 'file') ~= 2
            error('sm_car_batch_sim:ConfigFileNotFound', ...
                'JSON config file not found: %s', jsonPath);
        end
        fprintf('[batch] Loading configuration from %s\n', jsonPath);
        userCfg = jsondecode(fileread(jsonPath));
    end

    projectRoot = fileparts(mfilename('fullpath'));
    cfg = merge_config(default_config(projectRoot), userCfg);

    % ---------------------------------------------------------------------
    % 1. Determine worker mode & bootstrap project (avoiding sm_car load on
    %    client in lowMemoryMode + parallel mode to save ~2.5 GB RAM & ~90 s,
    %    and avoiding open_system('sm_car') UI launch in headless -batch mode)
    % ---------------------------------------------------------------------
    mdl = cfg.modelName;
    nRunsPreview = numel(cfg.runs);
    reqWorkers   = max(1, round(double(cfg.numWorkers)));
    effWorkers   = resolve_effective_workers(reqWorkers, max(1, nRunsPreview));
    isHeadless   = false;
    try
        isHeadless = logical(batchStartupOptionUsed);
    catch
        isHeadless = ~usejava('desktop');
    end
    skipClientModelLoad = cfg.lowMemoryMode && (effWorkers > 1) && ~bdIsLoaded(mdl);
    useLightweightBoot  = skipClientModelLoad || isHeadless;

    % In headless -batch mode, always tear down parpool cleanly before exit
    if isHeadless && effWorkers > 1 && ~cfg.shutDownPoolAfterBatch
        cfg.shutDownPoolAfterBatch = true;
    end

    ensure_project_loaded(projectRoot, useLightweightBoot);

    if ~skipClientModelLoad
        if ~bdIsLoaded(mdl)
            fprintf('[batch] Loading model "%s"...\n', mdl);
            load_system(mdl);
        end
        % Only touch SignalLogging port flags when SignalLogging is enabled;
        % modern sm_car.slx exports typed OutBus via root outport `out.yout`.
        if is_signal_logging_enabled(mdl)
            sm_car_config_logging(mdl);
        end
    else
        fprintf('[lowMem] Skipping "%s" load on parallel client (~2.5 GB RAM & ~90 s saved).\n', mdl);
    end

    % Verify required base-workspace structures exist
    requiredVars = {'Vehicle', 'Control', 'Scene', 'IDatabase', 'MDatabase', 'DDatabase'};
    for iVar = 1:numel(requiredVars)
        if ~evalin('base', sprintf('exist(''%s'', ''var'')', requiredVars{iVar}))
            error('sm_car_batch_sim:MissingWorkspaceVar', ...
                ['Base workspace variable "%s" is missing. Open SSVT_FSAE.prj ' ...
                 'or run startup_sm_car first.'], requiredVars{iVar});
        end
    end

    % ---------------------------------------------------------------------
    % 2. Snapshot clean baseline & register onCleanup restoration
    % ---------------------------------------------------------------------
    baseline = capture_baseline(mdl);
    restoreGuard = onCleanup(@() restore_after_batch(mdl, baseline)); %#ok<NASGU>

    % Batch-friendly model settings on client (only when model is loaded)
    if bdIsLoaded(mdl)
        set_param(mdl, 'FastRestart', 'off');
        set_param(mdl, 'SimulationMode', 'normal');
        if cfg.hideMechanicsExplorer
            set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
        end
        if cfg.disableSimscapeLog
            set_param(mdl, 'SimscapeLogType', 'none');
        end
        if is_signal_logging_enabled(mdl)
            apply_bus_logging_selection(mdl, cfg.logBuses);
        end
    end

    % ---------------------------------------------------------------------
    % 3. Prepare output directory, normalize runs & build execution groups
    % ---------------------------------------------------------------------
    if ~exist(cfg.outputDir, 'dir')
        mkdir(cfg.outputDir);
    end

    runs = cfg.runs;
    nRuns = numel(runs);
    if nRuns == 0
        error('sm_car_batch_sim:EmptyRuns', 'cfg.runs is empty — nothing to simulate.');
    end

    normRuns = cell(nRuns, 1);
    for iRun = 1:nRuns
        if iscell(runs)
            rawRun = runs{iRun};
        else
            rawRun = runs(iRun);
        end
        normRuns{iRun} = normalize_run_spec(rawRun, iRun);
    end

    % Resolve effective parallel worker count (graceful fallback if no PCT)
    reqWorkers = max(1, round(double(cfg.numWorkers)));
    effWorkers = resolve_effective_workers(reqWorkers, nRuns);

    % Build execution groups for Fast Restart (same maneuver/tire/controller/mass)
    % and split large groups when needed so all parallel workers stay busy.
    execGroups = build_execution_groups(normRuns, cfg.useFastRestart, effWorkers);

    fprintf('\n==============================================================\n');
    fprintf(' sm_car Batch Runner | %d run(s) | %d group(s) | workers=%d | fastRestart=%s | lowMem=%s\n', ...
        nRuns, numel(execGroups), effWorkers, string(logical(cfg.useFastRestart)), string(logical(cfg.lowMemoryMode)));
    fprintf(' Output dir: %s\n', cfg.outputDir);
    fprintf('==============================================================\n');

    results = repmat(empty_result_struct(), nRuns, 1);
    batchTic = tic;

    % ---------------------------------------------------------------------
    % 4. Execute groups serially or in parallel via parpool + parfeval
    % ---------------------------------------------------------------------
    if effWorkers <= 1
        nGrps = numel(execGroups);
        for iGrp = 1:nGrps
            ensure_model_ready_for_batch(mdl, cfg);
            grp = execGroups{iGrp};
            grpRes = execute_run_group(mdl, grp, baseline, cfg, nRuns, '');
            for k = 1:numel(grpRes)
                results(grpRes(k).index) = grpRes(k);
            end
        end
    else
        results = execute_groups_parallel( ...
            projectRoot, mdl, execGroups, baseline, cfg, nRuns, effWorkers, results);
    end

    exportedFiles = {};
    for iRun = 1:nRuns
        if strcmp(results(iRun).status, 'OK') && ~isempty(results(iRun).matFile)
            exportedFiles{end+1} = results(iRun).matFile; %#ok<AGROW>
        end
    end

    % ---------------------------------------------------------------------
    % 5. Write manifest CSV and optional compressed ZIP archive
    % ---------------------------------------------------------------------
    manifestTable = struct2table(results, 'AsArray', true);
    manifestPath  = fullfile(cfg.outputDir, 'batch_manifest.csv');
    writetable(manifestTable, manifestPath);

    zipPath = '';
    if cfg.createZip && ~isempty(exportedFiles)
        if isempty(cfg.zipFileName)
            [~, folderLeaf] = fileparts(cfg.outputDir);
            zipName = [folderLeaf '.zip'];
        else
            zipName = cfg.zipFileName;
            if ~endsWith(lower(zipName), '.zip')
                zipName = [zipName '.zip'];
            end
        end
        zipPath = fullfile(cfg.outputDir, zipName);
        filesToZip = [exportedFiles, {manifestPath}];
        fprintf('\n[zip] Compressing %d file(s) -> %s\n', numel(filesToZip), zipPath);
        zip(zipPath, filesToZip);
        zInfo = dir(zipPath);
        fprintf('[zip] Archive created (%.2f MB).\n', zInfo.bytes / (1024^2));
    end

    % ---------------------------------------------------------------------
    % 6. Final summary
    % ---------------------------------------------------------------------
    totalWall = toc(batchTic);
    nOk      = sum(strcmp({results.status}, 'OK'));
    nSkipped = sum(strcmp({results.status}, 'SKIPPED'));
    nFailed  = sum(strcmp({results.status}, 'FAILED'));

    fprintf('\n==============================================================\n');
    fprintf(' Batch complete in %.1f s | OK: %d | SKIPPED: %d | FAILED: %d\n', ...
        totalWall, nOk, nSkipped, nFailed);
    fprintf(' Manifest: %s\n', manifestPath);
    if ~isempty(zipPath)
        fprintf(' Archive:  %s\n', zipPath);
    end
    fprintf('==============================================================\n');

    summary = struct();
    summary.outputDir     = cfg.outputDir;
    summary.manifestPath  = manifestPath;
    summary.zipPath       = zipPath;
    summary.totalWall_s   = totalWall;
    summary.results       = results;
    summary.table         = manifestTable;
end

% =========================================================================
% DEFAULT CONFIGURATION (edit here for your standard training-data batch)
% =========================================================================
function cfg = default_config(projectRoot)
    stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));

    cfg = struct();
    cfg.modelName               = 'sm_car';
    cfg.outputDir               = fullfile(projectRoot, 'work', 'batch_exports', ['batch_' stamp]);
    cfg.createZip               = true;      % Set false to skip .zip compression
    cfg.zipFileName             = '';        % Empty => <outputDirName>.zip
    cfg.matVersion              = '-v7';     % '-v7' (compressed, matches SDI) or '-v7.3' (>2 GB)
    cfg.hideMechanicsExplorer   = true;      % Avoid Mechanics Explorer popups during batch
    cfg.disableSimscapeLog      = true;      % Saves RAM; out.yout / OutBus and logsout_sm_car are unaffected
    cfg.clearSdiAfterRun        = true;      % Clears SDI run after export to bound RAM
    cfg.suppressSimWarnings     = true;      % Silences high-frequency tire model warnings during sim()
    cfg.enableFallbackManeuvers = true;      % Enables fallbacks for missing SSVT_FSAE scenes/data
    cfg.continueOnError         = true;      % Log failure and continue remaining runs
    cfg.numWorkers              = 1;         % 1 = serial; 2 = parpool('Processes',2) (recommended max on 16 GB RAM)
    cfg.useFastRestart          = true;      % Groups same-maneuver tunable sweeps (muScale/tvParams/stopTime) to skip recompiles
    cfg.shutDownPoolAfterBatch  = false;     % Set true to delete(gcp) after batch to immediately free worker RAM
    cfg.lowMemoryMode           = true;      % Skips loading sm_car on parallel client (saves ~2.5 GB RAM & ~90 s) & avoids R2026b close_system hangs
    cfg.logBuses                = {};        % Empty = all buses; or subset of {'VehBus','DrvBus','CtrlBus','RdBus','PostBus','TrlBus'}
    cfg.logElements             = {};        % Empty = keep all elements/buses; or cell array of element/bus names
    cfg.logSignalPaths          = {};        % Empty = keep full elements; or dot-paths e.g. {'VehBus.Chassis.Body.CG.gx','VehBus.Chassis.Whl*.n'}

    % Default run list: all 9 sm_car.slx test-table maneuvers (Slalom excluded)
    % plus ISO3888 DLC, Low Speed Steer, and Mallory Park CW/CCW.
    % Uncomment or add entries below to expand training-data diversity with
    % tire friction (muScale), mass (massDeltaKg / massKg / massScale),
    % Torque Vectoring (tvEnable / controllerMode / tvParams), or customHook.
    cfg.runs = [ ...
        make_run('WOT Braking',                'baseline'), ...             % Accel/Decel
        make_run('Turn',                       'baseline'), ...             % Constant Steer
        make_run('Ramp Steer',                 'baseline'), ...             % Ramp Steer
        make_run('Double Lane Change',         'baseline'), ...             % DLC
        make_run('Skidpad',                    'baseline'), ...             % Skidpad
        make_run('CRG Balkans',                'baseline'), ...             % Balkans
        make_run('CRG Balkans End',            'baseline'), ...             % Balkans Endurance
        make_run('CRG Germania',               'baseline'), ...             % FSG
        make_run('Straight Constant Speed',    '50kph', 'targetSpeedKph', 50), ... % Constant Speed
        make_run('Double Lane Change ISO3888', 'baseline'), ...
        make_run('Low Speed Steer',            'baseline'), ...
        make_run('Mallory Park',               'baseline'), ...
        make_run('Mallory Park CCW',           'baseline') ...
    ];

    % --- Example parameter-variation runs (uncomment to include) ---
    % cfg.runs = [cfg.runs, ...
    %     make_run('Double Lane Change',      'mu080',         'muScale', 0.80), ...
    %     make_run('WOT Braking',             'split_mu',      'muScale', [1.0 0.7 1.0 0.7]), ...
    %     make_run('Skidpad',                 'mass_plus25kg', 'massDeltaKg', 25), ...
    %     make_run('Skidpad',                 'dyc_v3',        'controllerMode', 'FLC_DYC_V3'), ...
    %     make_run('Skidpad',                 'tv_on',         'tvEnable', true, ...
    %         'tvParams', struct('max_torque_delta', 200, 'pGain', 4000)), ...
    %     make_run('Straight Constant Speed', '80kph',         'targetSpeedKph', 80), ...
    %     make_run('Ramp Steer',              '40kph_45deg',   'rampSteerArgs', {40, 8, NaN, 45, 0.1, 10, 8}), ...
    %     make_run('WOT Braking',             'custom_pedal', ...
    %         'customHook', @(mdl, spec) evalin('base', 'Maneuver.Accel.rPedal.Value = [0 0 1 1 0 0];')) ...
    % ];
end

% =========================================================================
% RUN SPECIFICATION BUILDER
% =========================================================================
function r = make_run(maneuver, tag, varargin)
    r = struct( ...
        'maneuver',       char(maneuver), ...
        'tag',            char(tag), ...
        'muScale',        [], ...       % Scalar (e.g. 0.75) or [muFL muFR muRL muRR]
        'massKg',         [], ...       % Absolute Vehicle.Chassis.Body.m.Value (kg)
        'massDeltaKg',    [], ...       % Additive delta on baseline mass (kg)
        'massScale',      [], ...       % Multiplicative factor on baseline mass
        'syncDriverMass', false, ...    % Also update Driver.Long.mVehicle.Value
        'controllerMode', '', ...       % Exact sm_car/Controller popup_control value
        'tvEnable',       [], ...       % true -> 'Torque Vector 4 Motor', false -> 'Default'
        'tvParams',       struct(), ... % Field overrides for Control.TrqVec
        'tireClass',      '', ...       % Optional override ('MFEval' or 'MFMbody')
        'targetSpeedKph', [], ...       % Target speed (km/h) for Straight Constant Speed
        'rampSteerArgs',  {{}}, ...     % Optional cell args for sm_car_maneuverdata_ramp_steer
        'stopTime',       [], ...       % Optional StopTime override (s)
        'customHook',     [], ...       % Optional @(mdl, runSpec) callback
        'customHookExpr', '');          % Optional MATLAB expression evaluated in base workspace (JSON-friendly)

    if mod(numel(varargin), 2) ~= 0
        error('sm_car_batch_sim:InvalidRunArgs', ...
            'Optional arguments to make_run must be Name-Value pairs.');
    end
    for k = 1:2:numel(varargin)
        name = char(varargin{k});
        if ~isfield(r, name)
            error('sm_car_batch_sim:UnknownRunField', ...
                'Unknown run field "%s".', name);
        end
        r.(name) = varargin{k+1};
    end
end

function cfg = merge_config(cfg, userCfg)
    if ~isstruct(userCfg)
        error('sm_car_batch_sim:InvalidConfig', 'userCfg must be a struct.');
    end

    % Convenience shorthand: userCfg.maneuvers = {'WOT Braking', 'Slalom'}
    if isfield(userCfg, 'maneuvers') && ~isempty(userCfg.maneuvers)
        mList = cellstr(userCfg.maneuvers);
        shorthandRuns = make_run(mList{1}, 'baseline');
        for k = 2:numel(mList)
            shorthandRuns(k) = make_run(mList{k}, 'baseline'); %#ok<AGROW>
        end
        cfg.runs = shorthandRuns;
        userCfg = rmfield(userCfg, 'maneuvers');
    end

    fnames = fieldnames(userCfg);
    for k = 1:numel(fnames)
        fn = fnames{k};
        if ~isfield(cfg, fn)
            warning('sm_car_batch_sim:UnknownConfigField', ...
                'Ignoring unknown configuration field "%s".', fn);
        elseif strcmp(fn, 'outputDir') && isempty(userCfg.(fn))
            % Keep default timestamped outputDir when JSON leaves it blank
            continue;
        else
            cfg.(fn) = userCfg.(fn);
        end
    end
    cfg.logBuses       = ensure_cellstr(cfg.logBuses);
    cfg.logElements    = ensure_cellstr(cfg.logElements);
    cfg.logSignalPaths = ensure_cellstr(cfg.logSignalPaths);
end

function c = ensure_cellstr(val)
    if isempty(val)
        c = {};
    elseif ischar(val)
        c = {val};
    elseif isstring(val)
        c = cellstr(val(:)');
    elseif iscell(val)
        c = cellfun(@char, val(:)', 'UniformOutput', false);
    else
        c = {};
    end
end

function r = normalize_run_spec(raw, idx)
    defaults = make_run('', sprintf('run%02d', idx));
    fnames = fieldnames(defaults);
    r = defaults;
    for k = 1:numel(fnames)
        fn = fnames{k};
        if isfield(raw, fn)
            r.(fn) = raw.(fn);
        end
    end
    if isempty(r.maneuver)
        error('sm_car_batch_sim:MissingManeuver', 'Run %d is missing "maneuver".', idx);
    end
    r.maneuver = char(r.maneuver);
    if isempty(r.tag)
        r.tag = sprintf('run%02d', idx);
    else
        r.tag = char(r.tag);
    end
end

% =========================================================================
% PROJECT & BASELINE MANAGEMENT
% =========================================================================
function ensure_project_loaded(projectRoot, lightweightBootstrap)
    if nargin < 2
        lightweightBootstrap = false;
    end

    alreadyOpen = false;
    try
        p = matlab.project.rootProject;
        if ~isempty(p) && strcmpi(char(p.RootFolder), projectRoot)
            alreadyOpen = true;
        end
    catch
        alreadyOpen = false;
    end

    hasBaseVars = evalin('base', 'exist(''Vehicle'',''var'') && exist(''MDatabase'',''var'') && exist(''Control'',''var'')');
    if (alreadyOpen || lightweightBootstrap) && hasBaseVars
        return;
    end

    % In lowMemoryMode + parallel mode when the project isn't open yet,
    % bootstrap paths and databases directly without calling startup_sm_car's
    % open_system('sm_car') on the client (saves ~2.5 GB RAM & ~90 s).
    if lightweightBootstrap && ~alreadyOpen
        fprintf('[lowMem] Lightweight project bootstrap (no client sm_car load)...\n');
        origDir = pwd;
        cd(projectRoot);
        dirGuard = onCleanup(@() cd(origDir)); %#ok<NASGU>

        addpath(projectRoot);
        addpath(genpath(fullfile(projectRoot, 'Scripts_Data')));
        addpath(genpath(fullfile(projectRoot, 'Libraries')));
        mfMbodyDir = fullfile(projectRoot, 'Libraries', 'Vehicle', 'Tire', 'MFMbody', 'MFMbody');
        if exist(mfMbodyDir, 'dir')
            addpath(mfMbodyDir);
        end

        % Build Custom_lib only if missing (mirrors startup_sm_car.m)
        customLibPath = fullfile(projectRoot, 'Libraries', 'Vehicle', 'Utilities', 'Custom_lib.slx');
        if exist(customLibPath, 'file') ~= 2
            customCode = dir(fullfile(projectRoot, '**', 'custom_abs.ssc'));
            if ~isempty(customCode)
                cd(customCode(1).folder);
                ssc_build;
                cd(projectRoot);
            end
        end

        Visual = sm_car_param_visual('default');
        assignin('base', 'Visual', Visual);
        evalin('base', 'Vehicle = sm_car_read_database;');
        sm_car_gen_init_database;
        evalin('base', 'Init = IDatabase.Skidpad.FSAE_Achilles;');
        sm_car_import_maneuver_data;
        sm_car_gen_driver_database;
        CDatabase.Camera = sm_car_gen_camera_database;
        assignin('base', 'CDatabase', CDatabase);
        Scene = sm_car_import_scene_data;
        assignin('base', 'Scene', Scene);
        Control = sm_car_import_control_param;
        Control.TrqVec = Control.Ideal_L1_R1_L2_R2_achilles;
        assignin('base', 'Control', Control);
        % Mirror startup_sm_car solver patches (needed when running serial
        % headless without openProject)
        try limitDerivativePerturbations(); catch, end
        try daesscSetMultibody(); catch, end
        return;
    end

    fprintf('[batch] Opening MATLAB project at %s...\n', projectRoot);
    openProject(projectRoot);
end

function baseline = capture_baseline(mdl)
    baseline = struct();
    baseline.Vehicle   = evalin('base', 'Vehicle');
    baseline.Control   = evalin('base', 'Control');
    baseline.Scene     = evalin('base', 'Scene');
    baseline.MDatabase = evalin('base', 'MDatabase');

    if bdIsLoaded(mdl)
        ctrlBlk = [mdl '/Controller'];
        if getSimulinkBlockHandle(ctrlBlk) ~= -1
            baseline.popup_control = get_param(ctrlBlk, 'popup_control');
        else
            baseline.popup_control = 'Default';
        end

        muBlk = find_mu_scaling_block(mdl);
        if ~isempty(muBlk)
            baseline.muScaling = { ...
                get_param(muBlk, 'muFL_in'), ...
                get_param(muBlk, 'muFR_in'), ...
                get_param(muBlk, 'muRL_in'), ...
                get_param(muBlk, 'muRR_in')};
        else
            baseline.muScaling = {'1', '1', '1', '1'};
        end

        baseline.simMechanicsOpenEditor = get_param(mdl, 'SimMechanicsOpenEditorOnUpdate');
        baseline.simscapeLogType        = get_param(mdl, 'SimscapeLogType');
        baseline.fastRestart            = get_param(mdl, 'FastRestart');
        baseline.wasModelShown          = strcmpi(get_param(mdl, 'Shown'), 'on');
    else
        % Defaults when client skipped loading sm_car in lowMemoryMode
        baseline.popup_control          = 'Default';
        baseline.muScaling              = {'1', '1', '1', '1'};
        baseline.simMechanicsOpenEditor = 'on';
        baseline.simscapeLogType        = 'all';
        baseline.fastRestart            = 'off';
        baseline.wasModelShown          = false;
    end
end

function restore_baseline_state(mdl, baseline)
    assignin('base', 'Vehicle',   baseline.Vehicle);
    assignin('base', 'Control',   baseline.Control);
    assignin('base', 'Scene',     baseline.Scene);
    assignin('base', 'MDatabase', baseline.MDatabase);

    ctrlBlk = [mdl '/Controller'];
    if ~isempty(baseline.popup_control) && getSimulinkBlockHandle(ctrlBlk) ~= -1
        set_param(ctrlBlk, 'popup_control', baseline.popup_control);
    end

    muBlk = find_mu_scaling_block(mdl);
    if ~isempty(muBlk)
        set_param(muBlk, ...
            'muFL_in', baseline.muScaling{1}, ...
            'muFR_in', baseline.muScaling{2}, ...
            'muRL_in', baseline.muScaling{3}, ...
            'muRR_in', baseline.muScaling{4});
    end
end

function restore_after_batch(mdl, baseline)
    % Always restore base workspace variables even if model was unloaded in lowMemoryMode
    try
        assignin('base', 'Vehicle',   baseline.Vehicle);
        assignin('base', 'Control',   baseline.Control);
        assignin('base', 'Scene',     baseline.Scene);
        assignin('base', 'MDatabase', baseline.MDatabase);
    catch
    end

    if ~bdIsLoaded(mdl)
        % Re-open model diagram only if the user visibly had it open before the batch
        if isfield(baseline, 'wasModelShown') && baseline.wasModelShown
            try
                open_system(mdl);
            catch
                return;
            end
        else
            return;
        end
    end

    try
        % Turn FastRestart OFF first so structural parameters and logging can be restored
        set_param(mdl, 'FastRestart', 'off');
        restore_baseline_state(mdl, baseline);
        if is_signal_logging_enabled(mdl)
            sm_car_config_logging(mdl);
        end
        set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', baseline.simMechanicsOpenEditor);
        set_param(mdl, 'SimscapeLogType', baseline.simscapeLogType);
        set_param(mdl, 'FastRestart', baseline.fastRestart);
    catch ME
        warning('sm_car_batch_sim:RestoreFailed', ...
            'Could not fully restore baseline settings: %s', ME.message);
    end
end

function ensure_model_ready_for_batch(mdl, cfg)
    if ~bdIsLoaded(mdl)
        load_system(mdl);
    end
    safe_disable_fast_restart(mdl);
    set_param(mdl, 'SimulationMode', 'normal');
    if cfg.hideMechanicsExplorer
        set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
    end
    if cfg.disableSimscapeLog
        set_param(mdl, 'SimscapeLogType', 'none');
    end
    if is_signal_logging_enabled(mdl)
        sm_car_config_logging(mdl);
        apply_bus_logging_selection(mdl, cfg.logBuses);
    end
end

% =========================================================================
% EXECUTION GROUPS, FAST RESTART & PARPOOL PARALLEL DISPATCH
% =========================================================================
function r = empty_result_struct()
    r = struct( ...
        'index',           0, ...
        'maneuver',        '', ...
        'tag',             '', ...
        'configMode',      '', ...
        'fastRestartUsed', false, ...
        'tweaksDesc',      '', ...
        'status',          '', ...
        'simEndTime_s',    NaN, ...
        'wallTime_s',      NaN, ...
        'numElements',     0, ...
        'matFile',         '', ...
        'fileSizeMB',      NaN, ...
        'message',         '');
end

function effWorkers = resolve_effective_workers(reqWorkers, nRuns)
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

function groups = build_execution_groups(normRuns, useFastRestart, effWorkers)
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
        [keys{i}, tunableOnly(i)] = compute_fast_restart_key(normRuns{i}, i);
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

function [key, isTunableSafe] = compute_fast_restart_key(runSpec, idx)
    % Any mass tweak or custom hook may alter compile-time Simscape parameters,
    % so isolate those runs into their own non-Fast-Restart group.
    hasMass = ~isempty(runSpec.massKg) || ~isempty(runSpec.massDeltaKg) || ~isempty(runSpec.massScale);
    hasCustom = ~isempty(runSpec.customHook) || ~isempty(strtrim(char(runSpec.customHookExpr)));
    if hasMass || hasCustom
        key = sprintf('__single_%d__', idx);
        isTunableSafe = false;
        return;
    end

    manName   = lower(strtrim(canonicalize_maneuver_name(runSpec.maneuver)));
    tireCls   = lower(strtrim(resolve_tire_class(manName, runSpec.tireClass)));
    ctrlMode  = lower(strtrim(resolve_target_controller(runSpec)));
    spdStr    = num2str(runSpec.targetSpeedKph);
    rsStr     = serialize_ramp_args(runSpec.rampSteerArgs);

    key = sprintf('%s|%s|%s|%s|%s', manName, tireCls, ctrlMode, spdStr, rsStr);
    isTunableSafe = true;
end

function ctrl = resolve_target_controller(runSpec)
    ctrl = '';
    if ~isempty(runSpec.controllerMode)
        ctrl = char(runSpec.controllerMode);
    elseif ~isempty(runSpec.tvEnable)
        if logical(runSpec.tvEnable)
            ctrl = 'Torque Vector 4 Motor';
        else
            ctrl = 'Default';
        end
    end
end

function s = serialize_ramp_args(args)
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

function grpResults = execute_run_group(mdl, grp, baseline, cfg, totalRuns, workerPrefix)
    nGrp = numel(grp.indices);
    grpResults = repmat(empty_result_struct(), nGrp, 1);

    useFR = cfg.useFastRestart && grp.allowFastRestart && (nGrp > 1);
    frActive = false;
    groupDefaultStopTime = '';
    groupConfigMode = '';
    groupConfigNote = '';

    frCleanup = onCleanup(@() safe_disable_fast_restart(mdl)); %#ok<NASGU>

    for k = 1:nGrp
        iRun    = grp.indices(k);
        runSpec = grp.runs{k};

        res = empty_result_struct();
        res.index    = iRun;
        res.maneuver = runSpec.maneuver;
        res.tag      = runSpec.tag;

        fprintf('\n%s[%d/%d] Maneuver: %s | Tag: %s\n', ...
            workerPrefix, iRun, totalRuns, runSpec.maneuver, runSpec.tag);

        runTic = tic;
        sdiIdsBefore = safe_sdi_run_ids();

        try
            if ~frActive
                % Full structural reset & maneuver setup
                safe_disable_fast_restart(mdl);
                restore_baseline_state(mdl, baseline);

                [configMode, configNote] = configure_maneuver_safe( ...
                    mdl, runSpec, cfg.enableFallbackManeuvers);
                groupConfigMode = configMode;
                groupConfigNote = configNote;
                res.configMode  = configMode;
                if ~isempty(configNote)
                    fprintf('%s  [config:%s] %s\n', workerPrefix, configMode, configNote);
                end

                if strcmp(configMode, 'skipped')
                    res.status     = 'SKIPPED';
                    res.wallTime_s = toc(runTic);
                    res.message    = configNote;
                    grpResults(k)  = res;
                    continue;
                end

                groupDefaultStopTime = get_param(mdl, 'StopTime');
                tweaksDesc = apply_run_tweaks(mdl, runSpec, baseline);
                res.tweaksDesc = tweaksDesc;
                if ~isempty(tweaksDesc)
                    fprintf('%s  [tweaks] %s\n', workerPrefix, tweaksDesc);
                end

                stopTimeStr = resolve_stop_time_str(runSpec, groupDefaultStopTime);
                if useFR
                    set_param(mdl, 'FastRestart', 'on');
                    frActive = true;
                    fprintf('%s  [sim:FastRestart compile] Running (StopTime = %s s)...\n', ...
                        workerPrefix, stopTimeStr);
                else
                    fprintf('%s  [sim] Running (StopTime = %s s)...\n', workerPrefix, stopTimeStr);
                end

                out = run_sim_with_warning_control(mdl, cfg.suppressSimWarnings, stopTimeStr);
                if ~isempty(out.ErrorMessage)
                    error('sm_car_batch_sim:SimFailed', '%s', out.ErrorMessage);
                end
                res.fastRestartUsed = false; % First run performs the compile
            else
                % Fast Restart warm path: reset only tunable parameters & re-apply
                res.configMode = groupConfigMode;
                try
                    tweaksDesc = apply_tunable_tweaks_fast_restart(mdl, runSpec, baseline);
                    res.tweaksDesc = tweaksDesc;
                    if ~isempty(tweaksDesc)
                        fprintf('%s  [tweaks:FastRestart] %s\n', workerPrefix, tweaksDesc);
                    end

                    stopTimeStr = resolve_stop_time_str(runSpec, groupDefaultStopTime);
                    fprintf('%s  [sim:FastRestart warm] Running (StopTime = %s s)...\n', ...
                        workerPrefix, stopTimeStr);
                    out = run_sim_with_warning_control(mdl, cfg.suppressSimWarnings, stopTimeStr);
                    if ~isempty(out.ErrorMessage)
                        error('sm_car_batch_sim:FastRestartSimFailed', '%s', out.ErrorMessage);
                    end
                    res.fastRestartUsed = true;
                catch ME_fr
                    % Safe automatic fallback to full non-Fast-Restart simulation
                    fprintf('%s  [FastRestart fallback] %s — retrying with full recompile...\n', ...
                        workerPrefix, ME_fr.message);
                    safe_disable_fast_restart(mdl);
                    frActive = false;
                    restore_baseline_state(mdl, baseline);
                    [configMode, configNote] = configure_maneuver_safe( ...
                        mdl, runSpec, cfg.enableFallbackManeuvers);
                    groupConfigMode = configMode;
                    groupConfigNote = configNote;
                    res.configMode  = configMode;
                    groupDefaultStopTime = get_param(mdl, 'StopTime');
                    tweaksDesc = apply_run_tweaks(mdl, runSpec, baseline);
                    res.tweaksDesc = tweaksDesc;
                    stopTimeStr = resolve_stop_time_str(runSpec, groupDefaultStopTime);
                    out = run_sim_with_warning_control(mdl, cfg.suppressSimWarnings, stopTimeStr);
                    if ~isempty(out.ErrorMessage)
                        error('sm_car_batch_sim:SimFailed', '%s', out.ErrorMessage);
                    end
                    res.fastRestartUsed = false;
                end
            end

            % Extract SDI / sm_car_plot_data-compatible Dataset:
            % prefer typed root outport `out.yout` (OutBus), falling back to
            % legacy signal-logged `out.logsout_sm_car` if enabled.
            [rawData, outSource] = extract_output_dataset(out);

            simEndTime = extract_sim_end_time(out, rawData);
            data = filter_logged_dataset(rawData, cfg.logBuses, cfg.logElements, cfg.logSignalPaths, outSource);
            if data.numElements == 0
                error('sm_car_batch_sim:EmptyFilteredOutput', ...
                    'Signal filter matched 0 signals in %s.', outSource);
            end
            clear rawData;

            % Save `.mat` containing `data` (matching SDI MAT export)
            baseName = build_filename(iRun, runSpec);
            matPath  = fullfile(cfg.outputDir, [baseName '.mat']);
            save_dataset_mat(matPath, data, cfg.matVersion);

            fInfo = dir(matPath);
            fileSizeMB = fInfo.bytes / (1024^2);

            res.status       = 'OK';
            res.simEndTime_s = simEndTime;
            res.wallTime_s   = toc(runTic);
            res.numElements  = data.numElements;
            res.matFile      = matPath;
            res.fileSizeMB   = fileSizeMB;
            res.message      = groupConfigNote;

            frTag = '';
            if res.fastRestartUsed
                frTag = ' [FR]';
            end
            fprintf('%s  [OK%s] t_end=%.2f s | wall=%.1f s | %d elements | %.2f MB -> %s\n', ...
                workerPrefix, frTag, simEndTime, res.wallTime_s, data.numElements, fileSizeMB, matPath);

            clear out data;

        catch ME
            safe_disable_fast_restart(mdl);
            frActive = false;
            res.status     = 'FAILED';
            res.wallTime_s = toc(runTic);
            res.message    = ME.message;
            fprintf(2, '%s  [FAILED] %s\n', workerPrefix, ME.message);
            if ~cfg.continueOnError
                cleanup_new_sdi_runs(sdiIdsBefore, cfg.clearSdiAfterRun);
                rethrow(ME);
            end
        end

        grpResults(k) = res;
        cleanup_new_sdi_runs(sdiIdsBefore, cfg.clearSdiAfterRun);
    end

    safe_disable_fast_restart(mdl);
end

function stopTimeStr = resolve_stop_time_str(runSpec, defaultStopTimeStr)
    if ~isempty(runSpec.stopTime)
        stopTimeStr = num2str(runSpec.stopTime, '%.6g');
    else
        stopTimeStr = char(defaultStopTimeStr);
    end
end

function desc = apply_tunable_tweaks_fast_restart(mdl, runSpec, baseline)
    % Reset tunable baseline parameters without touching structural variants
    parts = {};

    % Reset Mu Scaling to baseline, then apply runSpec.muScale if provided
    muBlk = find_mu_scaling_block(mdl);
    if ~isempty(muBlk)
        if isempty(runSpec.muScale)
            set_param(muBlk, ...
                'muFL_in', baseline.muScaling{1}, ...
                'muFR_in', baseline.muScaling{2}, ...
                'muRL_in', baseline.muScaling{3}, ...
                'muRR_in', baseline.muScaling{4});
        else
            muVec = double(runSpec.muScale);
            if isscalar(muVec)
                muVec = repmat(muVec, 1, 4);
            elseif numel(muVec) ~= 4
                error('sm_car_batch_sim:InvalidMuScale', ...
                    'muScale must be a scalar or 4-element [FL FR RL RR] vector.');
            end
            set_param(muBlk, ...
                'muFL_in', num2str(muVec(1), '%.6g'), ...
                'muFR_in', num2str(muVec(2), '%.6g'), ...
                'muRL_in', num2str(muVec(3), '%.6g'), ...
                'muRR_in', num2str(muVec(4), '%.6g'));
            if all(muVec == muVec(1))
                parts{end+1} = sprintf('mu=%.3g', muVec(1)); %#ok<AGROW>
            else
                parts{end+1} = sprintf('mu=[%.2g,%.2g,%.2g,%.2g]', muVec); %#ok<AGROW>
            end
        end
    end

    % Reset Control to baseline, then apply runSpec.tvParams if provided
    Control = baseline.Control;
    if isstruct(runSpec.tvParams) && ~isempty(fieldnames(runSpec.tvParams))
        tvFields = fieldnames(runSpec.tvParams);
        for k = 1:numel(tvFields)
            fn = tvFields{k};
            Control.TrqVec.(fn) = runSpec.tvParams.(fn);
        end
        parts{end+1} = sprintf('tvParams(%s)', strjoin(tvFields, ',')); %#ok<AGROW>
    end
    assignin('base', 'Control', Control);

    if ~isempty(runSpec.stopTime)
        parts{end+1} = sprintf('stopTime=%.3gs', runSpec.stopTime); %#ok<AGROW>
    end

    desc = strjoin(parts, '; ');
end

function safe_disable_fast_restart(mdl)
    try
        if bdIsLoaded(mdl) && strcmpi(get_param(mdl, 'FastRestart'), 'on')
            set_param(mdl, 'FastRestart', 'off');
        end
    catch
    end
end

function results = execute_groups_parallel(projectRoot, mdl, execGroups, baseline, cfg, totalRuns, effWorkers, results)
    % Capture base-workspace databases & project path ONCE on the client so
    % workers never race on openProject(), Excel imports, or ssc_build().
    workerEnv = capture_worker_env(projectRoot);

    % Start or reuse a Process-based parpool
    pool = gcp('nocreate');
    if isempty(pool)
        fprintf('[parpool] Starting process pool with %d worker(s)...\n', effWorkers);
        pool = parpool('Processes', effWorkers);
    else
        fprintf('[parpool] Reusing active pool (%d worker(s)).\n', pool.NumWorkers);
    end

    if cfg.shutDownPoolAfterBatch
        poolGuard = onCleanup(@() delete_pool_safe(pool)); %#ok<NASGU>
    end

    nGroups = numel(execGroups);
    futures(1, nGroups) = parallel.FevalFuture;
    for g = 1:nGroups
        futures(g) = parfeval(pool, @execute_group_on_worker, 1, ...
            projectRoot, mdl, execGroups{g}, baseline, cfg, totalRuns, workerEnv);
    end
    cancelGuard = onCleanup(@() cancel_pending_futures(futures)); %#ok<NASGU>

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

function workerEnv = capture_worker_env(projectRoot)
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

function grpRes = execute_group_on_worker(projectRoot, mdl, grp, baseline, cfg, totalRuns, workerEnv)
    % Runs inside a parpool worker process with isolated Simulink cache dir
    % and zero openProject/ssc_build contention.
    persistent workerInitialized

    taskObj = getCurrentTask();
    pidVal  = get_worker_pid();
    if ~isempty(taskObj)
        wNum = taskObj.ID;
    else
        wNum = pidVal;
    end
    workerPrefix = sprintf('[W%d] ', wNum);

    if isempty(workerInitialized)
        if ~isempty(workerEnv.projectPaths)
            addpath(workerEnv.projectPaths{:});
        end
        addpath(projectRoot);
        cd(projectRoot);

        % Isolated Simulink cache & codegen folder per worker PID
        cacheDir = fullfile(projectRoot, 'work', sprintf('par_worker_%d', pidVal));
        if ~exist(cacheDir, 'dir')
            mkdir(cacheDir);
        end
        Simulink.fileGenControl('set', ...
            'CacheFolder', cacheDir, ...
            'CodeGenFolder', cacheDir, ...
            'createDir', true);

        % Populate worker base workspace from client snapshot (no Excel/ssc_build)
        vNames = fieldnames(workerEnv.vars);
        for k = 1:numel(vNames)
            assignin('base', vNames{k}, workerEnv.vars.(vNames{k}));
        end

        % Mirror startup_sm_car solver patches
        try limitDerivativePerturbations(); catch, end
        try daesscSetMultibody(); catch, end

        workerInitialized = true;
    end

    % Ensure model is loaded & configured for this group
    ensure_model_ready_for_batch(mdl, cfg);

    grpRes = execute_run_group(mdl, grp, baseline, cfg, totalRuns, workerPrefix);
end

function pid = get_worker_pid()
    if exist('matlabProcessID', 'builtin') || exist('matlabProcessID', 'file')
        pid = matlabProcessID();
    else
        pid = feature('getpid'); %#ok<FEATGPID>
    end
end

function delete_pool_safe(pool)
    try
        if ~isempty(pool) && isvalid(pool)
            fprintf('[parpool] Shutting down pool to release worker RAM...\n');
            delete(pool);
        end
    catch
    end
end

function cancel_pending_futures(futures)
    try
        for k = 1:numel(futures)
            if isvalid(futures(k)) && ~strcmp(futures(k).State, 'finished')
                cancel(futures(k));
            end
        end
    catch
    end
end

% =========================================================================
% MANEUVER CONFIGURATION (NATIVE + SAFE SSVT_FSAE FALLBACKS)
% =========================================================================
function [mode, note] = configure_maneuver_safe(mdl, runSpec, enableFallbacks)
    mode = 'native';
    note = '';

    vehInst      = resolve_vehicle_instance();
    maneuverName = canonicalize_maneuver_name(runSpec.maneuver);
    mKey         = lower(strtrim(maneuverName));
    MDatabase    = evalin('base', 'MDatabase');

    % Apply tire model class matching the sm_car.slx test-table hyperlinks
    % (or explicit runSpec.tireClass override) BEFORE sm_car_config_maneuver
    % so sm_car_config_road configures the road file & checks consistently.
    desiredTireClass = resolve_tire_class(mKey, runSpec.tireClass);
    if ~isempty(desiredTireClass)
        Vehicle = evalin('base', 'Vehicle');
        if isfield(Vehicle.Chassis, 'Tire') && isfield(Vehicle.Chassis.Tire, 'class')
            Vehicle.Chassis.Tire.class.Value = desiredTireClass;
            assignin('base', 'Vehicle', Vehicle);
        end
    end

    % Mirror hyperlink-specific MDatabase generation for Ramp Steer and
    % Straight Constant Speed (without GUI inputdlg prompts).
    switch mKey
        case 'ramp steer'
            if ~isempty(runSpec.rampSteerArgs)
                if iscell(runSpec.rampSteerArgs)
                    rsArgs = runSpec.rampSteerArgs;
                    for ia = 1:numel(rsArgs)
                        if isempty(rsArgs{ia})
                            rsArgs{ia} = NaN;
                        end
                    end
                else
                    rsArgs = num2cell(double(runSpec.rampSteerArgs));
                end
            else
                % Matches the sm_car.slx 'Ramp Steer' hyperlink exactly:
                % (tgtSpd=10 km/h, tgtTime=8 s, tgtDist=NaN, qStr=30 deg,
                %  tStr=0.1 s, tStart=10 s, tOff=8 s)
                rsArgs = {10, 8, NaN, 30, 0.1, 10, 8};
            end
            MDatabase.Ramp_Steer.(vehInst) = sm_car_maneuverdata_ramp_steer(rsArgs{:});
            assignin('base', 'MDatabase', MDatabase);
            sm_car_config_maneuver(mdl, 'ramp steer');
            return;

        case 'straight constant speed'
            if ~isempty(runSpec.targetSpeedKph)
                tgtSpdKph = double(runSpec.targetSpeedKph);
            else
                tgtSpdKph = 50; % Default target speed (km/h) replacing inputdlg
            end
            MDatabase.Straight_Constant_Speed.(vehInst) = ...
                sm_car_maneuverdata_straight_constant_speed(tgtSpdKph);
            assignin('base', 'MDatabase', MDatabase);
            sm_car_config_maneuver(mdl, 'straight constant speed');
            note = sprintf('Constant speed target = %.3g km/h (MFEval).', tgtSpdKph);
            return;

        case 'double lane change iso3888'
            if has_world_scene_variant(mdl, 'Double_Lane_Change_ISO3888') ...
                    && isfield(MDatabase, 'Double_Lane_Change_ISO3888')
                sm_car_config_maneuver(mdl, maneuverName);
                return;
            end
            if ~enableFallbacks
                mode = 'skipped';
                note = 'Skipped: sm_car/World/Scene lacks Double_Lane_Change_ISO3888 variant.';
                return;
            end
            configure_common_maneuver_defaults(mdl);
            evalin('base', sprintf('Init = IDatabase.Double_Lane_Change_ISO3888.%s;', vehInst));
            evalin('base', sprintf('Maneuver = MDatabase.Double_Lane_Change_ISO3888.%s;', vehInst));
            evalin('base', sprintf('Driver = DDatabase.Double_Lane_Change_ISO3888.%s;', vehInst));
            set_driver_type(mdl, 'Closed Loop');
            sm_car_config_road(mdl, 'Plane Grid');
            set_param(mdl, 'StopTime', '35');
            set_param([mdl '/Driver/Closed Loop/Driver Override'], 'popup_driver_override', 'None');
            mode = 'fallback_scene';
            note = ['Using native ISO3888 Init/Maneuver/Driver on Plane Grid flat road ' ...
                    '(Double_Lane_Change_ISO3888 visual variant absent in sm_car/World/Scene).'];
            return;

        case 'low speed steer'
            if isfield(MDatabase, 'Low_Speed_Steer')
                sm_car_config_maneuver(mdl, maneuverName);
                return;
            end
            if ~enableFallbacks
                mode = 'skipped';
                note = 'Skipped: MDatabase.Low_Speed_Steer is not present in SSVT_FSAE.';
                return;
            end
            configure_common_maneuver_defaults(mdl);
            evalin('base', sprintf('Init = IDatabase.Flat.%s;', vehInst));
            assignin('base', 'Maneuver', build_fallback_low_speed_steer(vehInst));
            set_driver_type(mdl, 'Open Loop');
            set_param(mdl, 'StopTime', '25');
            sm_car_config_road(mdl, 'Plane Grid');
            set_param([mdl '/Driver/Closed Loop/Driver Override'], 'popup_driver_override', 'None');
            mode = 'fallback_maneuver';
            note = ['MDatabase.Low_Speed_Steer absent in SSVT_FSAE; using built-in ' ...
                    'open-loop low-speed steering fallback on Plane Grid.'];
            return;

        case {'mallory park', 'mallory park ccw'}
            isCCW = strcmp(mKey, 'mallory park ccw');
            hasNativeM = isfield(MDatabase, 'Mallory_Park') && ...
                ((~isCCW && isfield(MDatabase.Mallory_Park, vehInst)) || ...
                 ( isCCW && isfield(MDatabase.Mallory_Park, ['CCW_' vehInst])));
            if hasNativeM && has_world_scene_variant(mdl, 'Track_Mallory_Park')
                sm_car_config_maneuver(mdl, maneuverName);
                return;
            end
            if ~enableFallbacks
                mode = 'skipped';
                note = sprintf('Skipped: "%s" requires MDatabase.Mallory_Park and Track_Mallory_Park scene.', maneuverName);
                return;
            end
            trajPath = which('Mallory_Park_trajectory_default.mat');
            if isempty(trajPath)
                mode = 'skipped';
                note = sprintf('Skipped: "%s" trajectory file Mallory_Park_trajectory_default.mat not found.', maneuverName);
                return;
            end
            configure_common_maneuver_defaults(mdl);
            [initStruct, manvStruct] = build_fallback_mallory_park(vehInst, trajPath, isCCW);
            assignin('base', 'Init', initStruct);
            assignin('base', 'Maneuver', manvStruct);
            evalin('base', sprintf('Driver = DDatabase.Mallory_Park.%s;', vehInst));
            set_driver_type(mdl, 'Closed Loop');
            sm_car_config_road(mdl, 'Plane Grid');
            set_param(mdl, 'StopTime', '200');
            set_param([mdl '/Check'], 'start_check_time_end_lap', '20');
            set_param([mdl '/Driver/Closed Loop/Driver Override'], 'popup_driver_override', 'None');
            mode = 'fallback_track';
            if isCCW
                note = ['MDatabase.Mallory_Park absent in SSVT_FSAE; using reversed ' ...
                        'Mallory_Park_trajectory_default.mat on Plane Grid flat road.'];
            else
                note = ['MDatabase.Mallory_Park absent in SSVT_FSAE; using repo ' ...
                        'Mallory_Park_trajectory_default.mat on Plane Grid flat road.'];
            end
            return;
    end

    % Default path: call the project's native sm_car_config_maneuver directly
    sm_car_config_maneuver(mdl, maneuverName);
    if ~isempty(desiredTireClass)
        note = sprintf('Tire class = %s.', desiredTireClass);
    end
end

function name = canonicalize_maneuver_name(rawName)
    % Accepts both sm_car_config_maneuver names and sm_car.slx table labels
    key = lower(strtrim(char(rawName)));
    switch key
        case {'accel/decel', 'accel decel'}
            name = 'WOT Braking';
        case 'constant steer'
            name = 'Turn';
        case 'dlc'
            name = 'Double Lane Change';
        case 'balkans'
            name = 'CRG Balkans';
        case {'balkans endurance', 'balkans end'}
            name = 'CRG Balkans End';
        case 'fsg'
            name = 'CRG Germania';
        case 'constant speed'
            name = 'Straight Constant Speed';
        otherwise
            name = strtrim(char(rawName));
    end
end

function tireClass = resolve_tire_class(mKey, explicitTireClass)
    if ~isempty(explicitTireClass)
        tireClass = char(explicitTireClass);
        return;
    end
    switch mKey
        case {'crg balkans', 'crg balkans f', ...
              'crg balkans end', 'crg balkans end f', ...
              'crg germania', 'crg germania f', ...
              'crg hockenheim', 'crg hockenheim f', ...
              'crg dej wide', 'crg dej wide f'}
            % Matches sm_car.slx hyperlinks for Balkans, Balkans Endurance, FSG
            tireClass = 'MFMbody';
        case {'wot braking', 'turn', 'ramp steer', 'slalom', ...
              'double lane change', 'double lane change iso3888', ...
              'skidpad', 'straight constant speed', ...
              'low speed steer', 'mallory park', 'mallory park ccw'}
            tireClass = 'MFEval';
        otherwise
            tireClass = '';
    end
end

function configure_common_maneuver_defaults(mdl)
    % Mirrors the reset preamble in sm_car_config_maneuver.m (lines 45-67)
    f = Simulink.FindOptions('regexp', 1);
    override_h = Simulink.findBlocks(mdl, 'popup_override_type', '.*', f);

    set_param([mdl '/Road/Road Surface Height'], 'LabelModeActiveChoice', 'None');
    set_param([mdl '/Check'], 'start_check_time', '5', 'stop_speed', '0.1');
    set_param([mdl '/Check'], 'start_check_time_max_speed', '20000', 'max_speed', '0.4');
    set_param([mdl '/Check'], 'start_check_time_ld', '4', 'lat_dev_threshold', '4');
    set_param([mdl '/Check'], 'start_check_time_end_lap', '10000');
    set_param([mdl '/Check'], 'start_check_time_max_dist', '10000', 'max_dist_threshold', '10000');
    set_param(override_h, 'popup_override_type', 'None');
    sm_car_config_wind(mdl, 0, 0);
    set_param([mdl '/World'], 'popup_gravity', 'Constant');
    set_param([mdl '/Vehicle/Vehicle Constraint'], 'LabelModeActiveChoice', 'NoConstraint');
    set_param([mdl '/Driver/Closed Loop/Maneuver'], 'popup_window', 'No');
end

function set_driver_type(mdl, driverType)
    f = Simulink.FindOptions('regexp', 1);
    drive_h = Simulink.findBlocks(mdl, 'popup_driver_type', '.*', f);
    set_param(drive_h, 'popup_driver_type', driverType);
end

function tf = has_world_scene_variant(mdl, variantLabel)
    tf = false;
    sceneSub = [mdl '/World/Scene'];
    if getSimulinkBlockHandle(sceneSub) == -1
        return;
    end
    try
        blks = find_system(sceneSub, 'SearchDepth', 1, ...
            'MatchFilter', @Simulink.match.allVariants, ...
            'LookUnderMasks', 'all', 'FollowLinks', 'on');
    catch
        blks = find_system(sceneSub, 'SearchDepth', 1, ...
            'LookUnderMasks', 'all', 'FollowLinks', 'on');
    end
    for k = 2:numel(blks)
        try
            vc = get_param(blks{k}, 'VariantControl');
            if strcmp(vc, variantLabel)
                tf = true;
                return;
            end
        catch
        end
    end
end

function vehInst = resolve_vehicle_instance()
    vehConfig = evalin('base', 'Vehicle.config');
    parts = strsplit(vehConfig, '_');
    switch lower(parts{1})
        case 'achilles',     vehInst = 'FSAE_Achilles';
        case 'hamba',        vehInst = 'Sedan_Hamba';
        case 'hambalg',      vehInst = 'Sedan_HambaLG';
        case 'amandla3axle', vehInst = 'Truck_Amandla';
        case 'makhulu',      vehInst = 'Bus_Makhulu';
        case 'makhulu3axle', vehInst = 'Bus_Makhulu_Axle3';
        otherwise
            error('sm_car_batch_sim:UnknownVehicle', ...
                'Unrecognized Vehicle.config prefix "%s".', parts{1});
    end
end

function m = build_fallback_low_speed_steer(vehInst)
    % Open-loop low-speed steering profile matching SVT MDatabase open-loop schema
    m = struct();
    m.Type     = 'Low_Speed_Steer';
    m.Instance = vehInst;

    m.Brake.t.Value      = [0.00  20.00  20.20  25.00  200.00];
    m.Brake.t.Units      = 'sec';
    m.Brake.t.Comments   = '';
    m.Brake.rPedal.Value = [0.00   0.00   0.40   0.40    0.00];
    m.Brake.rPedal.Units = '0-1';
    m.Brake.rPedal.Comments = '';

    m.Accel.t.Value      = [0.00   0.50   1.00  19.50  19.80  200.00];
    m.Accel.t.Units      = 'sec';
    m.Accel.t.Comments   = '';
    m.Accel.rPedal.Value = [0.00   0.00   0.18   0.18   0.00    0.00];
    m.Accel.rPedal.Units = '0-1';
    m.Accel.rPedal.Comments = '';

    m.Steer.t.Value      = [0.00  3.00  5.00  9.00  11.00  15.00  17.00  200.00];
    m.Steer.t.Units      = 'sec';
    m.Steer.t.Comments   = '';
    m.Steer.aWheel.Value = deg2rad([0  0  45  45  -45  -45  0  0]);
    m.Steer.aWheel.Units = 'rad';
    m.Steer.aWheel.Comments = 'Open-loop low-speed left/right steering fallback';

    m.nPreviewPoints.Value    = 5;
    m.nPreviewPoints.Units    = '';
    m.nPreviewPoints.Comments = '';
end

function [initStruct, m] = build_fallback_mallory_park(vehInst, trajPath, isCCW)
    traj = load(trajPath);
    IDatabase = evalin('base', 'IDatabase');

    if isCCW
        traj = reverse_trajectory_ccw(traj);
        initStruct = IDatabase.Mallory_Park.(['CCW_' vehInst]);
        % Align initial pose with start of reversed trajectory so lateral
        % deviation check starts near zero
        initStruct.Chassis.sChassis.Value(1) = traj.x.Value(1);
        initStruct.Chassis.sChassis.Value(2) = traj.y.Value(1);
        initStruct.Chassis.aChassis.Value(3) = traj.aYaw.Value(1);
        v0 = max(1.0, min(10.0, traj.vx.Value(1)));
        initStruct.Chassis.vChassis.Value(1) = v0;
        wheelRad = 0.23323;
        if isfield(initStruct, 'Axle1') && numel(initStruct.Axle1.nWheel.Value) >= 3
            wheelRad = initStruct.Axle1.nWheel.Value(3);
        end
        initStruct.Axle1.nWheel.Value = round([[1 1]*v0/wheelRad wheelRad], 4);
        initStruct.Axle2.nWheel.Value = round([[1 1]*v0/wheelRad wheelRad], 4);
        instName = ['CCW_' vehInst];
    else
        initStruct = IDatabase.Mallory_Park.(vehInst);
        instName = vehInst;
    end

    m = struct();
    m.Type     = 'Mallory_Park';
    m.Instance = instName;
    m.Trajectory_LoadFile.Value    = 'Mallory_Park_trajectory_default.mat';
    m.Trajectory_LoadFile.Units    = '';
    m.Trajectory_LoadFile.Comments = '';
    m.Trajectory = traj;

    m.xMaxLat.Value      = 5;
    m.xMaxLat.Units      = 'm';
    m.xMaxLat.Comments   = '';
    m.vMinTarget.Value   = 5;
    m.vMinTarget.Units   = 'm/s';
    m.vMinTarget.Comments = '';
    m.vGain.Value        = 1;
    m.vGain.Units        = '';
    m.vGain.Comments     = 'Scales target speed Trajectory vx';
    m.xPreview.x.Value   = [2.5 3 10];
    m.xPreview.x.Units   = 'm';
    m.xPreview.x.Comments = '';
    m.xPreview.v.Value   = [0 5 20];
    m.xPreview.v.Units   = 'm/s';
    m.xPreview.v.Comments = '';
    m.nPreviewPoints.Value    = 5;
    m.nPreviewPoints.Units    = '';
    m.nPreviewPoints.Comments = 'For Pure Pursuit Driver';
end

function trajCCW = reverse_trajectory_ccw(traj)
    trajCCW = traj;
    x  = flip(traj.x.Value(:)');
    y  = flip(traj.y.Value(:)');
    vx = flip(traj.vx.Value(:));

    dx = gradient(x);
    dy = gradient(y);
    aYaw = unwrap(atan2(dy, dx));
    ds = hypot(diff(x), diff(y));
    xTraj = [0, cumsum(ds)];

    % Preserve exact column/row orientations of Mallory_Park_trajectory_default.mat
    trajCCW.x.Value           = x;
    trajCCW.y.Value           = y;
    trajCCW.vx.Value          = reshape(vx, size(traj.vx.Value));
    trajCCW.aYaw.Value        = reshape(aYaw, size(traj.aYaw.Value));
    trajCCW.xTrajectory.Value = reshape(xTraj, size(traj.xTrajectory.Value));
    if isfield(trajCCW, 'z') && isstruct(trajCCW.z) && isfield(trajCCW.z, 'Value')
        trajCCW.z.Value = reshape(flip(traj.z.Value(:)), size(traj.z.Value));
    end
end

function out = run_sim_with_warning_control(mdl, suppressWarnings, stopTimeStr)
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

% =========================================================================
% PARAMETER-TWEAK HOOKS (TIRE FRICTION / MASS / TORQUE VECTORING / CUSTOM)
% =========================================================================
function desc = apply_run_tweaks(mdl, runSpec, baseline)
    parts = {};

    % 1) Tire / road friction scaling (scalar or [muFL muFR muRL muRR])
    if ~isempty(runSpec.muScale)
        muVec = double(runSpec.muScale);
        if isscalar(muVec)
            muVec = repmat(muVec, 1, 4);
        elseif numel(muVec) ~= 4
            error('sm_car_batch_sim:InvalidMuScale', ...
                'muScale must be a scalar or 4-element [FL FR RL RR] vector.');
        end
        muBlk = find_mu_scaling_block(mdl);
        if isempty(muBlk)
            error('sm_car_batch_sim:MissingMuBlock', ...
                'Could not find "Mu Scaling by Position" block in %s.', mdl);
        end
        set_param(muBlk, ...
            'muFL_in', num2str(muVec(1), '%.6g'), ...
            'muFR_in', num2str(muVec(2), '%.6g'), ...
            'muRL_in', num2str(muVec(3), '%.6g'), ...
            'muRR_in', num2str(muVec(4), '%.6g'));
        if all(muVec == muVec(1))
            parts{end+1} = sprintf('mu=%.3g', muVec(1)); %#ok<AGROW>
        else
            parts{end+1} = sprintf('mu=[%.2g,%.2g,%.2g,%.2g]', muVec); %#ok<AGROW>
        end
    end

    % 2) Chassis mass (massKg, massDeltaKg, or massScale)
    hasMassTweak = ~isempty(runSpec.massKg) || ~isempty(runSpec.massDeltaKg) || ~isempty(runSpec.massScale);
    if hasMassTweak
        Vehicle = evalin('base', 'Vehicle');
        baseMass = baseline.Vehicle.Chassis.Body.m.Value;
        newMass = baseMass;
        if ~isempty(runSpec.massKg)
            newMass = double(runSpec.massKg);
        elseif ~isempty(runSpec.massScale)
            newMass = baseMass * double(runSpec.massScale);
        end
        if ~isempty(runSpec.massDeltaKg)
            newMass = newMass + double(runSpec.massDeltaKg);
        end
        if newMass <= 0
            error('sm_car_batch_sim:InvalidMass', 'Resulting chassis mass (%.2f kg) must be > 0.', newMass);
        end
        Vehicle.Chassis.Body.m.Value = newMass;
        assignin('base', 'Vehicle', Vehicle);

        if runSpec.syncDriverMass && evalin('base', 'exist(''Driver'',''var'')')
            Driver = evalin('base', 'Driver');
            if isfield(Driver, 'Long') && isfield(Driver.Long, 'mVehicle')
                Driver.Long.mVehicle.Value = Driver.Long.mVehicle.Value + (newMass - baseMass);
                assignin('base', 'Driver', Driver);
            end
        end
        parts{end+1} = sprintf('mass=%.2fkg (base %.2f)', newMass, baseMass); %#ok<AGROW>
    end

    % 3) Torque Vectoring / Controller mode & Control.TrqVec parameters
    ctrlBlk = [mdl '/Controller'];
    targetCtrlMode = '';
    if ~isempty(runSpec.controllerMode)
        targetCtrlMode = char(runSpec.controllerMode);
    elseif ~isempty(runSpec.tvEnable)
        if logical(runSpec.tvEnable)
            targetCtrlMode = 'Torque Vector 4 Motor';
        else
            targetCtrlMode = 'Default';
        end
    end

    if ~isempty(targetCtrlMode)
        set_param(ctrlBlk, 'popup_control', targetCtrlMode);
        % Compatibility shim: the stock 'Torque Vector 4 Motor' variant's
        % Brake Control block references Vehicle.Chassis.TireA1/TireA2, while
        % SSVT_FSAE's Achilles_DWishbone stores tires under Vehicle.Chassis.Tire.
        if strcmpi(targetCtrlMode, 'Torque Vector 4 Motor')
            Vehicle = evalin('base', 'Vehicle');
            if isfield(Vehicle.Chassis, 'Tire')
                if ~isfield(Vehicle.Chassis, 'TireA1')
                    Vehicle.Chassis.TireA1 = Vehicle.Chassis.Tire;
                end
                if ~isfield(Vehicle.Chassis, 'TireA2')
                    Vehicle.Chassis.TireA2 = Vehicle.Chassis.Tire;
                end
                assignin('base', 'Vehicle', Vehicle);
            end
        end
        parts{end+1} = sprintf('ctrl=%s', targetCtrlMode); %#ok<AGROW>
    end

    if isstruct(runSpec.tvParams) && ~isempty(fieldnames(runSpec.tvParams))
        Control = evalin('base', 'Control');
        tvFields = fieldnames(runSpec.tvParams);
        for k = 1:numel(tvFields)
            fn = tvFields{k};
            Control.TrqVec.(fn) = runSpec.tvParams.(fn);
        end
        assignin('base', 'Control', Control);
        parts{end+1} = sprintf('tvParams(%s)', strjoin(tvFields, ',')); %#ok<AGROW>
    end

    % 4) Optional StopTime override
    if ~isempty(runSpec.stopTime)
        set_param(mdl, 'StopTime', num2str(runSpec.stopTime, '%.6g'));
        parts{end+1} = sprintf('stopTime=%.3gs', runSpec.stopTime); %#ok<AGROW>
    end

    % 5) Optional user-supplied custom hook @(mdl, runSpec) or MATLAB expr
    if ~isempty(runSpec.customHook)
        if ~isa(runSpec.customHook, 'function_handle')
            error('sm_car_batch_sim:InvalidHook', 'customHook must be a function handle @(mdl, runSpec).');
        end
        runSpec.customHook(mdl, runSpec);
        parts{end+1} = sprintf('hook=%s', func2str(runSpec.customHook)); %#ok<AGROW>
    end
    if ~isempty(runSpec.customHookExpr)
        exprStr = strtrim(char(runSpec.customHookExpr));
        if ~isempty(exprStr)
            evalin('base', exprStr);
            parts{end+1} = 'customExpr'; %#ok<AGROW>
        end
    end

    desc = strjoin(parts, '; ');
end

% =========================================================================
% BUS LOGGING, OUTPUT EXTRACTION & SIGNAL FILTERING
% =========================================================================
function tf = is_signal_logging_enabled(mdl)
    tf = false;
    try
        tf = bdIsLoaded(mdl) && strcmpi(get_param(mdl, 'SignalLogging'), 'on');
    catch
    end
end

function [rawData, outSource] = extract_output_dataset(out)
    outNames = out.who;
    % Prefer typed root outport `yout` (OutBus), matching sm_car_plot_data.m
    if any(strcmp(outNames, 'yout'))
        cand = out.get('yout');
        if isa(cand, 'Simulink.SimulationData.Dataset') && cand.numElements > 0
            rawData   = cand;
            outSource = 'yout';
            return;
        end
    end
    % Legacy fallback: signal-logged `logsout_sm_car`
    if any(strcmp(outNames, 'logsout_sm_car'))
        cand = out.get('logsout_sm_car');
        if isa(cand, 'Simulink.SimulationData.Dataset') && cand.numElements > 0
            rawData   = cand;
            outSource = 'logsout_sm_car';
            return;
        end
    end
    error('sm_car_batch_sim:MissingSimOutput', ...
        ['SimulationOutput does not contain a non-empty "yout" (OutBus) or ' ...
         '"logsout_sm_car" Dataset. Available outputs: %s'], strjoin(outNames, ', '));
end

function apply_bus_logging_selection(mdl, logBuses)
    if isempty(logBuses)
        return; % Keep all buses enabled by sm_car_config_logging
    end
    busPorts = { ...
        'DrvBus',  [mdl '/Driver'],     1; ...
        'CtrlBus', [mdl '/Controller'], 1; ...
        'TrlBus',  [mdl '/Vehicle'],    1; ...
        'VehBus',  [mdl '/Vehicle'],    2; ...
        'RdBus',   [mdl '/Road'],       1  ...
    };
    for k = 1:size(busPorts, 1)
        bName = busPorts{k, 1};
        bBlk  = busPorts{k, 2};
        pIdx  = busPorts{k, 3};
        if getSimulinkBlockHandle(bBlk) == -1
            continue;
        end
        ph = get_param(bBlk, 'PortHandles');
        if numel(ph.Outport) >= pIdx
            isOn = any(strcmpi(logBuses, bName));
            if isOn
                state = 'on';
            else
                state = 'off';
            end
            set_param(ph.Outport(pIdx), ...
                'DataLogging', state, ...
                'DataLoggingNameMode', 'Custom', ...
                'DataLoggingName', bName);
        end
    end
end

function dsOut = filter_logged_dataset(dsIn, logBuses, logElements, logSignalPaths, outSource)
    if nargin < 5
        outSource = '';
    end

    % Pre-step for OutBus (`out.yout`): apply `logBuses` by pruning top-level
    % bus fields inside OutBus.Values while preserving the OutBus Dataset wrapper
    % (so sm_car_plot_data(data) continues to work when VehBus is retained).
    dsWork = dsIn;
    outBusElem = find_dataset_element(dsWork, 'OutBus');
    hasOutBusStruct = ~isempty(outBusElem) && isprop(outBusElem, 'Values') && isstruct(outBusElem.Values);
    if hasOutBusStruct && ~isempty(logBuses) && ~strcmp(outSource, 'logsout_sm_car')
        dsWork = prune_outbus_fields(dsWork, logBuses, true);
        outBusElem = find_dataset_element(dsWork, 'OutBus');
        hasOutBusStruct = ~isempty(outBusElem) && isprop(outBusElem, 'Values') && isstruct(outBusElem.Values);
    end

    % Mode 1: Extract specific dot-separated sensor paths (supports '*' wildcards).
    % Supports both legacy bus-rooted paths ('VehBus.Chassis.Body.CG.gx') and
    % explicit OutBus-rooted paths ('OutBus.VehBus.Chassis.Body.CG.gx').
    if ~isempty(logSignalPaths)
        dsOut = Simulink.SimulationData.Dataset;
        dsOut.Name = dsWork.Name;
        for iPath = 1:numel(logSignalPaths)
            rawPath = strtrim(logSignalPaths{iPath});
            if isempty(rawPath)
                continue;
            end
            tokens = strsplit(rawPath, '.');
            elemName = tokens{1};
            elem = find_dataset_element(dsWork, elemName);
            rootVal = [];
            rootElemForMeta = elem;
            if ~isempty(elem)
                rootVal = elem.Values;
            elseif hasOutBusStruct
                subField = match_struct_field(outBusElem.Values, elemName);
                if ~isempty(subField)
                    elemName = subField;
                    rootVal = outBusElem.Values.(subField);
                    rootElemForMeta = outBusElem;
                end
            end

            if isempty(rootElemForMeta)
                warning('sm_car_batch_sim:SignalNotFound', ...
                    'Logged element "%s" (from path "%s") not found.', tokens{1}, rawPath);
                continue;
            end

            if numel(tokens) == 1
                if ~isempty(elem)
                    dsOut = dsOut.addElement(elem, elemName);
                else
                    sig = Simulink.SimulationData.Signal;
                    sig.Name   = elemName;
                    sig.Values = rootVal;
                    if isprop(rootElemForMeta, 'BlockPath')
                        sig.BlockPath = rootElemForMeta.BlockPath;
                    end
                    dsOut = dsOut.addElement(sig, elemName);
                end
            else
                matches = resolve_struct_path(rootVal, tokens(2:end), elemName);
                if isempty(matches)
                    warning('sm_car_batch_sim:SignalPathNotFound', ...
                        'Signal path "%s" matched no fields.', rawPath);
                end
                for m = 1:numel(matches)
                    sig = Simulink.SimulationData.Signal;
                    sig.Name   = matches(m).name;
                    sig.Values = matches(m).value;
                    if isprop(rootElemForMeta, 'BlockPath')
                        sig.BlockPath = rootElemForMeta.BlockPath;
                    end
                    dsOut = dsOut.addElement(sig, matches(m).name);
                end
            end
        end
        return;
    end

    % Mode 2: Keep only selected top-level elements (or selected OutBus sub-buses
    % such as {'VehBus','DrvBus'} while preserving the OutBus wrapper).
    if ~isempty(logElements)
        dsOut = Simulink.SimulationData.Dataset;
        dsOut.Name = dsWork.Name;
        matchedOutBusDirect = false;
        for k = 1:dsWork.numElements
            elem = dsWork.getElement(k);
            eName = char(elem.Name);
            if any(strcmp(logElements, eName))
                dsOut = dsOut.addElement(elem, eName);
                if strcmp(eName, 'OutBus')
                    matchedOutBusDirect = true;
                end
            end
        end
        if hasOutBusStruct && ~matchedOutBusDirect
            dsPruned = prune_outbus_fields(dsWork, logElements, false);
            prunedElem = find_dataset_element(dsPruned, 'OutBus');
            if ~isempty(prunedElem)
                dsOut = dsOut.addElement(prunedElem, 'OutBus');
            end
        end
        return;
    end

    % Mode 3: Default — export full dataset (or logBuses-pruned OutBus) unchanged
    dsOut = dsWork;
end

function dsOut = prune_outbus_fields(dsIn, keepNames, ignoreCase)
    dsOut = Simulink.SimulationData.Dataset;
    dsOut.Name = dsIn.Name;
    for k = 1:dsIn.numElements
        elem = dsIn.getElement(k);
        eName = char(elem.Name);
        if strcmp(eName, 'OutBus') && isprop(elem, 'Values') && isstruct(elem.Values)
            fns = fieldnames(elem.Values);
            prunedStruct = struct();
            for j = 1:numel(fns)
                fn = fns{j};
                if ignoreCase
                    keep = any(strcmpi(keepNames, fn));
                else
                    keep = any(strcmp(keepNames, fn));
                end
                if keep
                    prunedStruct.(fn) = elem.Values.(fn);
                end
            end
            if ~isempty(fieldnames(prunedStruct))
                newSig = Simulink.SimulationData.Signal;
                newSig.Name   = eName;
                newSig.Values = prunedStruct;
                if isprop(elem, 'BlockPath')
                    newSig.BlockPath = elem.BlockPath;
                end
                if isprop(elem, 'PortType') && isprop(elem, 'PortIndex')
                    try
                        newSig.PortType  = elem.PortType;
                        newSig.PortIndex = elem.PortIndex;
                    catch
                    end
                end
                dsOut = dsOut.addElement(newSig, eName);
            end
        else
            dsOut = dsOut.addElement(elem, eName);
        end
    end
end

function fieldName = match_struct_field(s, target)
    fieldName = '';
    if ~isstruct(s)
        return;
    end
    if isfield(s, target)
        fieldName = target;
        return;
    end
    fns = fieldnames(s);
    hit = find(strcmpi(fns, target), 1);
    if ~isempty(hit)
        fieldName = fns{hit};
    end
end

function elem = find_dataset_element(ds, elemName)
    elem = [];
    for k = 1:ds.numElements
        e = ds.getElement(k);
        if strcmp(char(e.Name), elemName)
            elem = e;
            return;
        end
    end
end

function matches = resolve_struct_path(node, tokens, prefix)
    matches = struct('name', {}, 'value', {});
    if isempty(tokens)
        matches(1) = struct('name', prefix, 'value', node);
        return;
    end
    if ~isstruct(node)
        return;
    end
    tok = tokens{1};
    fns = fieldnames(node);
    if contains(tok, '*')
        rx = ['^' strrep(regexptranslate('escape', tok), '\*', '.*') '$'];
        hitIdx = ~cellfun(@isempty, regexp(fns, rx, 'once'));
        hitNames = fns(hitIdx);
    else
        hitNames = fns(strcmp(fns, tok));
    end
    for i = 1:numel(hitNames)
        fn = hitNames{i};
        sub = resolve_struct_path(node.(fn), tokens(2:end), [prefix '.' fn]);
        matches = [matches, sub]; %#ok<AGROW>
    end
end

function muBlk = find_mu_scaling_block(mdl)
    f = Simulink.FindOptions('LookUnderMasks', 'all');
    h = Simulink.findBlocks(mdl, 'Name', 'Mu Scaling by Position', f);
    if isempty(h)
        muBlk = '';
    else
        muBlk = getfullname(h(1));
    end
end

% =========================================================================
% EXPORT, SDI CLEANUP & UTILITIES
% =========================================================================
function save_dataset_mat(matPath, data, matVersion) %#ok<INUSD>
    % Save variable named `data` (matching Simulation Data Inspector MAT export).
    % Auto-upgrades to -v7.3 if -v7 hits the 2 GB MAT-file limit.
    if isempty(matVersion) || strcmpi(matVersion, '-v7')
        wState = warning('off', 'MATLAB:save:sizeTooBigForMATFile');
        lastwarn('');
        try
            save(matPath, 'data', '-v7');
            [~, warnId] = lastwarn;
            if strcmp(warnId, 'MATLAB:save:sizeTooBigForMATFile')
                fprintf('  [save] Dataset > 2 GB; re-saving with -v7.3...\n');
                save(matPath, 'data', '-v7.3');
            end
        catch
            warning(wState);
            save(matPath, 'data', '-v7.3');
            return;
        end
        warning(wState);
    else
        save(matPath, 'data', matVersion);
    end
end

function tEnd = extract_sim_end_time(out, data)
    tEnd = NaN;
    try
        if any(strcmp(out.who, 'tout'))
            tVec = out.get('tout');
            if ~isempty(tVec)
                tEnd = tVec(end);
                return;
            end
        end
    catch
    end
    try
        outBus = find_dataset_element(data, 'OutBus');
        if ~isempty(outBus) && isstruct(outBus.Values) && isfield(outBus.Values, 'VehBus') && ...
                isfield(outBus.Values.VehBus, 'World') && isfield(outBus.Values.VehBus.World, 'vx')
            tEnd = outBus.Values.VehBus.World.vx.Time(end);
            return;
        end
    catch
    end
    try
        vehElem = find_dataset_element(data, 'VehBus');
        if ~isempty(vehElem) && isfield(vehElem.Values, 'World') && isfield(vehElem.Values.World, 'vx')
            tEnd = vehElem.Values.World.vx.Time(end);
            return;
        end
    catch
    end
    try
        if data.numElements > 0
            tEnd = find_first_timeseries_end(data.getElement(1).Values);
        end
    catch
    end
end

function tEnd = find_first_timeseries_end(node)
    tEnd = NaN;
    if isa(node, 'timeseries') && ~isempty(node.Time)
        tEnd = node.Time(end);
        return;
    end
    if isstruct(node) && isscalar(node)
        fns = fieldnames(node);
        for k = 1:numel(fns)
            tEnd = find_first_timeseries_end(node.(fns{k}));
            if ~isnan(tEnd)
                return;
            end
        end
    end
end

function baseName = build_filename(idx, runSpec)
    manSlug = sanitize_slug(runSpec.maneuver);
    tagSlug = sanitize_slug(runSpec.tag);
    baseName = sprintf('%02d_%s__%s', idx, manSlug, tagSlug);
end

function s = sanitize_slug(str)
    s = regexprep(char(str), '[^a-zA-Z0-9]+', '_');
    s = regexprep(s, '^_+|_+$', '');
    if isempty(s)
        s = 'unnamed';
    end
end

function ids = safe_sdi_run_ids()
    ids = [];
    try
        ids = Simulink.sdi.getAllRunIDs;
    catch
    end
end

function cleanup_new_sdi_runs(idsBefore, doClear)
    if ~doClear
        return;
    end
    try
        idsAfter = Simulink.sdi.getAllRunIDs;
        newIds = setdiff(idsAfter, idsBefore);
        for k = reshape(newIds, 1, [])
            Simulink.sdi.deleteRun(k);
        end
    catch
    end
end

classdef Config
%BATCH_SIM.CONFIG Default configuration, run specs, merging, and result schema.

    methods (Static)
        function cfg = loadAndMerge(projectRoot, userCfg)
            if nargin < 2 || isempty(userCfg)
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
            cfg = batch_sim.Config.merge(batch_sim.Config.defaults(projectRoot), userCfg);
        end

        function cfg = defaults(projectRoot)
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
            cfg.numWorkers              = 1;         % 1 = serial; 2 = parpool('Processes',2) (recommended max on 16 GB RAM for Normal; 3w ok for Rapid)
            cfg.simulationMode          = 'normal';  % 'normal' (Normal + FastRestart) or 'rapid-accelerator' ('rapid')
            cfg.rapidTargetCacheDir     = fullfile(projectRoot, 'work', 'rapid_targets'); % Persistent Rapid Accel compiled targets
            cfg.rebuildRapidTarget      = false;     % Set true to force rebuilding cached Rapid Accel target(s)
            cfg.rapidFallbackToNormal   = true;      % Fall back to Normal+FR for runs incompatible with Rapid Accel (mass/customHook/unmapped param/no compiler)
            cfg.useFastRestart          = true;      % Groups same-maneuver tunable sweeps (muScale/tvParams/stopTime) to skip recompiles
            cfg.staggerLoadSec          = [];        % Empty = auto (RAM-based: serial load_gate.lock if tight, off if ample); 'serial', 0, or numeric > 0 overrides
            cfg.staggerCompile          = [];        % Empty = auto (RAM-based: compile_gate.lock if tight, off if ample); true/false overrides
            cfg.minFreeCommitGB         = 1.5;       % RAM guardrail (Windows commitFree / Linux MemAvailable GB) before load/compile (0 = disable)
            cfg.shutDownPoolAfterBatch  = false;     % Set true to delete(gcp) after batch to immediately free worker RAM
            cfg.lowMemoryMode           = true;      % Skips loading sm_car on parallel client (saves ~2.5 GB RAM & ~90 s) & avoids R2026b close_system hangs
            cfg.headlessSerialExitGuard = true;      % Auto-exits cleanly via Runtime.halt(0) in top-level serial -batch runs (R2026b shutdown hang workaround)
            cfg.enableBatchLog          = true;      % Crash-resilient batch.log, batch_events.jsonl, error dumps & incremental manifest
            cfg.persistentWorkerCache   = true;      % Reuse lock-protected work/par_worker_slot_1..N caches across batches (avoids orphaned PID folders)
            cfg.cleanWorkerCache        = false;     % Set true to wipe unlocked worker cache slots before starting a batch
            cfg.seedWorkerCache         = true;      % Pre-seed cold slots from a compatible unlocked warm slot before workers start
            cfg.logBuses                = {};        % Empty = all buses; or subset of {'VehBus','DrvBus','CtrlBus','RdBus','PostBus','TrlBus'}
            cfg.logElements             = {};        % Empty = keep all elements/buses; or cell array of element/bus names
            cfg.logSignalPaths          = {};        % Empty = keep full elements; or dot-paths e.g. {'VehBus.Chassis.Body.CG.gx','VehBus.Chassis.Whl*.n'}

            % Default run list: all 9 sm_car.slx test-table maneuvers (Slalom excluded)
            % plus ISO3888 DLC, Low Speed Steer, and Mallory Park CW/CCW.
            mk = @batch_sim.Config.makeRun;
            cfg.runs = [ ...
                mk('WOT Braking',                'baseline'), ...             % Accel/Decel
                mk('Turn',                       'baseline'), ...             % Constant Steer
                mk('Ramp Steer',                 'baseline'), ...             % Ramp Steer
                mk('Double Lane Change',         'baseline'), ...             % DLC
                mk('Skidpad',                    'baseline'), ...             % Skidpad
                mk('CRG Balkans',                'baseline'), ...             % Balkans
                mk('CRG Balkans End',            'baseline'), ...             % Balkans Endurance
                mk('CRG Germania',               'baseline'), ...             % FSG
                mk('Straight Constant Speed',    '50kph', 'targetSpeedKph', 50), ... % Constant Speed
                mk('Double Lane Change ISO3888', 'baseline'), ...
                mk('Low Speed Steer',            'baseline'), ...
                mk('Mallory Park',               'baseline'), ...
                mk('Mallory Park CCW',           'baseline') ...
            ];

            % --- Example parameter-variation runs (uncomment to include) ---
            % cfg.runs = [cfg.runs, ...
            %     mk('Double Lane Change',      'mu080',         'muScale', 0.80), ...
            %     mk('WOT Braking',             'split_mu',      'muScale', [1.0 0.7 1.0 0.7]), ...
            %     mk('Skidpad',                 'mass_plus25kg', 'massDeltaKg', 25), ...
            %     mk('Skidpad',                 'dyc_v3',        'controllerMode', 'FLC_DYC_V3'), ...
            %     mk('Skidpad',                 'tv_on',         'tvEnable', true, ...
            %         'tvParams', struct('max_torque_delta', 200, 'pGain', 4000)), ...
            %     mk('Straight Constant Speed', '80kph',         'targetSpeedKph', 80), ...
            %     mk('Ramp Steer',              '40kph_45deg',   'rampSteerArgs', {40, 8, NaN, 45, 0.1, 10, 8}), ...
            %     mk('WOT Braking',             'custom_pedal', ...
            %         'customHook', @(mdl, spec) evalin('base', 'Maneuver.Accel.rPedal.Value = [0 0 1 1 0 0];')) ...
            % ];
        end

        function r = makeRun(maneuver, tag, varargin)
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
                'setupParams',    struct(), ... % Runtime-tunable setup/env overrides (springs, ARBs, aero, brakes, wind, vGain)
                'tireClass',      '', ...       % Optional override ('MFEval' or 'MFMbody')
                'targetSpeedKph', [], ...       % Target speed (km/h) for Straight Constant Speed
                'rampSteerArgs',  {{}}, ...     % Optional cell args for sm_car_maneuverdata_ramp_steer
                'stopTime',       [], ...       % Optional StopTime override (s)
                'customHook',     [], ...       % Optional @(mdl, runSpec) callback
                'customHookExpr', '');          % Optional MATLAB expression evaluated in base workspace (JSON-friendly)

            if mod(numel(varargin), 2) ~= 0
                error('sm_car_batch_sim:InvalidRunArgs', ...
                    'Optional arguments to makeRun must be Name-Value pairs.');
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

        function cfg = merge(cfg, userCfg)
            if ~isstruct(userCfg)
                error('sm_car_batch_sim:InvalidConfig', 'userCfg must be a struct.');
            end

            % Convenience shorthand: userCfg.maneuvers = {'WOT Braking', 'Slalom'}
            if isfield(userCfg, 'maneuvers') && ~isempty(userCfg.maneuvers)
                mList = cellstr(userCfg.maneuvers);
                shorthandRuns = batch_sim.Config.makeRun(mList{1}, 'baseline');
                for k = 2:numel(mList)
                    shorthandRuns(k) = batch_sim.Config.makeRun(mList{k}, 'baseline'); %#ok<AGROW>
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
                elseif (strcmp(fn, 'outputDir') || strcmp(fn, 'rapidTargetCacheDir')) && isempty(userCfg.(fn))
                    % Keep default directory when JSON leaves it blank
                    continue;
                else
                    cfg.(fn) = userCfg.(fn);
                end
            end
            cfg.simulationMode = batch_sim.Config.normalizeSimulationMode(cfg.simulationMode);
            cfg.logBuses       = batch_sim.Config.ensureCellstr(cfg.logBuses);
            cfg.logElements    = batch_sim.Config.ensureCellstr(cfg.logElements);
            cfg.logSignalPaths = batch_sim.Config.ensureCellstr(cfg.logSignalPaths);
        end

        function normRuns = normalizeRuns(runs)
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
                normRuns{iRun} = batch_sim.Config.normalizeRunSpec(rawRun, iRun);
            end
        end

        function r = normalizeRunSpec(raw, idx)
            defaults = batch_sim.Config.makeRun('', sprintf('run%02d', idx));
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

        function r = emptyResult()
            r = struct( ...
                'index',           0, ...
                'maneuver',        '', ...
                'tag',             '', ...
                'configMode',      '', ...
                'simMode',         '', ...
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
    end

    methods (Static, Access = private)
        function mode = normalizeSimulationMode(rawMode)
            if isempty(rawMode)
                mode = 'normal';
                return;
            end
            k = lower(strtrim(char(rawMode)));
            switch k
                case {'normal', 'norm'}
                    mode = 'normal';
                case {'rapid', 'rapid-accelerator', 'rapid_accelerator', 'rapidaccelerator', 'raccel'}
                    mode = 'rapid-accelerator';
                otherwise
                    error('sm_car_batch_sim:InvalidSimulationMode', ...
                        'Unknown simulationMode "%s". Supported values: ''normal'', ''rapid-accelerator'' (or ''rapid'').', ...
                        char(rawMode));
            end
        end

        function c = ensureCellstr(val)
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
    end
end

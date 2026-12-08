classdef Workspace
%BATCH_SIM.WORKSPACE Project bootstrap, baseline snapshotting, model preparation & cleanup.

    methods (Static)
        function ensureProjectLoaded(projectRoot, lightweightBootstrap)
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

            hasBaseVars = evalin('base', ...
                'exist(''Vehicle'',''var'') && exist(''MDatabase'',''var'') && exist(''Control'',''var'')');
            if (alreadyOpen || lightweightBootstrap) && hasBaseVars
                return;
            end

            % In lowMemoryMode + parallel mode (or headless -batch) when the project
            % isn't open yet, bootstrap paths and databases directly without calling
            % startup_sm_car's open_system('sm_car') on the client (~2.5 GB RAM & ~90 s saved).
            if lightweightBootstrap && ~alreadyOpen
                tBoot = tic;
                fprintf('[boot] Loading project paths & databases (lightweight, no client sm_car)... ');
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

                % Build Custom_lib only if missing (mirrors startup_sm_car.m;
                % use isfile() because exist() returns 4 for .slx files)
                customLibPath = fullfile(projectRoot, 'Libraries', 'Vehicle', 'Utilities', 'Custom_lib.slx');
                if ~isfile(customLibPath)
                    customCode = dir(fullfile(projectRoot, '**', 'custom_abs.ssc'));
                    if ~isempty(customCode)
                        cd(customCode(1).folder);
                        evalc('ssc_build;');
                        cd(projectRoot);
                    end
                end

                % Suppress ~55 lines of verbose startup chatter while preserving errors
                Visual = sm_car_param_visual('default');
                assignin('base', 'Visual', Visual);
                evalc('evalin(''base'', ''Vehicle = sm_car_read_database;'');');
                evalc('sm_car_gen_init_database;');
                evalin('base', 'Init = IDatabase.Skidpad.FSAE_Achilles;');
                evalc('sm_car_import_maneuver_data;');
                evalc('sm_car_gen_driver_database;');
                [~, camDb] = evalc('sm_car_gen_camera_database');
                CDatabase.Camera = camDb;
                assignin('base', 'CDatabase', CDatabase);
                [~, Scene] = evalc('sm_car_import_scene_data');
                assignin('base', 'Scene', Scene);
                [~, Control] = evalc('sm_car_import_control_param');
                Control.TrqVec = Control.Ideal_L1_R1_L2_R2_achilles;
                assignin('base', 'Control', Control);

                % Mirror startup_sm_car solver patches
                try limitDerivativePerturbations(); catch, end
                try daesscSetMultibody(); catch, end
                fprintf('done (%.1f s)\n', toc(tBoot));
                return;
            end

            fprintf('[batch] Opening MATLAB project at %s...\n', projectRoot);
            openProject(projectRoot);
        end

        function verifyBaseVars()
            requiredVars = {'Vehicle', 'Control', 'Scene', 'IDatabase', 'MDatabase', 'DDatabase'};
            for iVar = 1:numel(requiredVars)
                if ~evalin('base', sprintf('exist(''%s'', ''var'')', requiredVars{iVar}))
                    error('sm_car_batch_sim:MissingWorkspaceVar', ...
                        ['Base workspace variable "%s" is missing. Open SSVT_FSAE.prj ' ...
                         'or run startup_sm_car first.'], requiredVars{iVar});
                end
            end
        end

        function baseline = captureBaseline(mdl)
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

                muBlk = batch_sim.Tweaks.findMuScalingBlock(mdl);
                if ~isempty(muBlk)
                    baseline.muScaling = { ...
                        get_param(muBlk, 'muFL_in'),  ...
                        get_param(muBlk, 'muFR_in'),  ...
                        get_param(muBlk, 'muRL_in'),  ...
                        get_param(muBlk, 'muRR_in'),  ...
                        get_param(muBlk, 'muFL_out'), ...
                        get_param(muBlk, 'muFR_out'), ...
                        get_param(muBlk, 'muRL_out'), ...
                        get_param(muBlk, 'muRR_out')};
                else
                    baseline.muScaling = {'1', '1', '1', '1', '1', '1', '1', '1'};
                end

                windBlk = batch_sim.Tweaks.findWindCarBlock(mdl);
                if ~isempty(windBlk)
                    baseline.windCar = struct( ...
                        'fWind', char(get_param(windBlk, 'fWind')), ...
                        'dWind', char(get_param(windBlk, 'dWind')), ...
                        'tWind', char(get_param(windBlk, 'tWind')));
                else
                    baseline.windCar = struct('fWind', '[0 0 0]', 'dWind', '30000', 'tWind', '10');
                end

                baseline.simMechanicsOpenEditor = get_param(mdl, 'SimMechanicsOpenEditorOnUpdate');
                baseline.simscapeLogType        = get_param(mdl, 'SimscapeLogType');
                baseline.fastRestart            = get_param(mdl, 'FastRestart');
                baseline.simulationMode         = get_param(mdl, 'SimulationMode');
                baseline.startFcn               = get_param(mdl, 'StartFcn');
                baseline.saveOutput             = get_param(mdl, 'SaveOutput');
                baseline.signalLogging          = get_param(mdl, 'SignalLogging');
                baseline.signalLoggingName      = get_param(mdl, 'SignalLoggingName');
                rtBlk = [mdl '/Rate Transition'];
                if getSimulinkBlockHandle(rtBlk) ~= -1
                    baseline.rateTransitionCommented = get_param(rtBlk, 'Commented');
                else
                    baseline.rateTransitionCommented = 'off';
                end
                baseline.wasModelShown          = strcmpi(get_param(mdl, 'Shown'), 'on');
            else
                % Defaults when client skipped loading sm_car in lowMemoryMode
                baseline.popup_control           = 'Default';
                baseline.muScaling               = {'1', '1', '1', '1', '1', '1', '1', '1'};
                baseline.windCar                 = struct('fWind', '[0 0 0]', 'dWind', '30000', 'tWind', '10');
                baseline.simMechanicsOpenEditor  = 'on';
                baseline.simscapeLogType         = 'all';
                baseline.fastRestart             = 'off';
                baseline.simulationMode          = 'normal';
                baseline.startFcn                = '';
                baseline.saveOutput              = 'on';
                baseline.signalLogging           = 'off';
                baseline.signalLoggingName       = 'logsout_sm_car';
                baseline.rateTransitionCommented = 'off';
                baseline.wasModelShown           = false;
            end
        end

        function restoreBaseline(mdl, baseline)
            assignin('base', 'Vehicle',   baseline.Vehicle);
            assignin('base', 'Control',   baseline.Control);
            assignin('base', 'Scene',     baseline.Scene);
            assignin('base', 'MDatabase', baseline.MDatabase);

            ctrlBlk = [mdl '/Controller'];
            if ~isempty(baseline.popup_control) && getSimulinkBlockHandle(ctrlBlk) ~= -1
                set_param(ctrlBlk, 'popup_control', baseline.popup_control);
            end

            muBlk = batch_sim.Tweaks.findMuScalingBlock(mdl);
            if ~isempty(muBlk)
                batch_sim.Tweaks.restoreMuScaling(muBlk, baseline.muScaling);
            end

            windBlk = batch_sim.Tweaks.findWindCarBlock(mdl);
            if ~isempty(windBlk) && isfield(baseline, 'windCar') && isstruct(baseline.windCar)
                batch_sim.Tweaks.restoreWindCar(windBlk, baseline.windCar);
            end

            % Restore OutBus / SignalLogging settings (may be toggled for MFMbody CRG tracks)
            try
                rtBlk = [mdl '/Rate Transition'];
                if isfield(baseline, 'rateTransitionCommented') && getSimulinkBlockHandle(rtBlk) ~= -1
                    set_param(rtBlk, 'Commented', baseline.rateTransitionCommented);
                end
                if isfield(baseline, 'saveOutput') && ~isempty(baseline.saveOutput)
                    set_param(mdl, 'SaveOutput', baseline.saveOutput);
                end
                if isfield(baseline, 'signalLogging') && ~isempty(baseline.signalLogging)
                    set_param(mdl, 'SignalLogging', baseline.signalLogging);
                end
                if isfield(baseline, 'signalLoggingName') && ~isempty(baseline.signalLoggingName)
                    set_param(mdl, 'SignalLoggingName', baseline.signalLoggingName);
                end
            catch
            end
        end

        function restoreAfterBatch(mdl, baseline)
            % Always restore base workspace variables even if model was not loaded on client
            try
                assignin('base', 'Vehicle',   baseline.Vehicle);
                assignin('base', 'Control',   baseline.Control);
                assignin('base', 'Scene',     baseline.Scene);
                assignin('base', 'MDatabase', baseline.MDatabase);
            catch
            end

            if ~bdIsLoaded(mdl)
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
                batch_sim.Workspace.restoreBaseline(mdl, baseline);
                if batch_sim.Logging.isSignalLoggingEnabled(mdl)
                    sm_car_config_logging(mdl);
                end
                set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', baseline.simMechanicsOpenEditor);
                set_param(mdl, 'SimscapeLogType', baseline.simscapeLogType);
                if isfield(baseline, 'simulationMode') && ~isempty(baseline.simulationMode)
                    set_param(mdl, 'SimulationMode', baseline.simulationMode);
                end
                if isfield(baseline, 'startFcn')
                    set_param(mdl, 'StartFcn', baseline.startFcn);
                end
                set_param(mdl, 'FastRestart', baseline.fastRestart);
            catch ME
                warning('sm_car_batch_sim:RestoreFailed', ...
                    'Could not fully restore baseline settings: %s', ME.message);
            end
        end

        function prepareModel(mdl, cfg)
            if ~bdIsLoaded(mdl)
                load_system(mdl);
            end
            batch_sim.Workspace.disableFastRestart(mdl);
            set_param(mdl, 'SimulationMode', 'normal');
            if cfg.hideMechanicsExplorer
                set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
            end
            if cfg.disableSimscapeLog
                set_param(mdl, 'SimscapeLogType', 'none');
            end
            if batch_sim.Logging.isSignalLoggingEnabled(mdl)
                sm_car_config_logging(mdl);
                batch_sim.Logging.applyBusSelection(mdl, cfg.logBuses);
            end
        end

        function disableFastRestart(mdl)
            try
                if bdIsLoaded(mdl) && strcmpi(get_param(mdl, 'FastRestart'), 'on')
                    set_param(mdl, 'FastRestart', 'off');
                end
            catch
            end
        end
    end
end

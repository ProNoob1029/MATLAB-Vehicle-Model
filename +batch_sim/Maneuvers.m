classdef Maneuvers
%BATCH_SIM.MANEUVERS Native SSVT_FSAE maneuver configuration, aliases, tire class & fallbacks.

    methods (Static)
        function [mode, note] = configure(mdl, runSpec, enableFallbacks)
            mode = 'native';
            note = '';

            vehInst      = batch_sim.Maneuvers.resolveVehicleInstance();
            maneuverName = batch_sim.Maneuvers.canonicalize(runSpec.maneuver);
            mKey         = lower(strtrim(maneuverName));
            MDatabase    = evalin('base', 'MDatabase');

            % Apply tire model class matching the sm_car.slx test-table hyperlinks
            % (or explicit runSpec.tireClass override) BEFORE sm_car_config_maneuver
            % so sm_car_config_road configures the road file & checks consistently.
            desiredTireClass = batch_sim.Maneuvers.resolveTireClass(mKey, runSpec.tireClass);
            if ~isempty(desiredTireClass)
                Vehicle = evalin('base', 'Vehicle');
                if isfield(Vehicle.Chassis, 'Tire') && isfield(Vehicle.Chassis.Tire, 'class')
                    Vehicle.Chassis.Tire.class.Value = desiredTireClass;
                    assignin('base', 'Vehicle', Vehicle);
                end
            end

            % Compatibility shim matching upstream sm_car_config_plane_grid_bump.m:
            % sm_car/OutBus (sm_car_outbus.sldd) is statically typed for MFEval;
            % MFMbody tires emit a slightly different tire bus schema. For MFMbody
            % maneuvers (all CRG tracks), comment out Rate Transition in memory and
            % switch to SignalLogging (logsout_sm_car), which Logging.extractDataset
            % and sm_car_plot_data both consume natively.
            if strcmpi(desiredTireClass, 'MFMbody')
                rtBlk = [mdl '/Rate Transition'];
                if getSimulinkBlockHandle(rtBlk) ~= -1
                    set_param(rtBlk, 'Commented', 'on');
                end
                set_param(mdl, ...
                    'SaveOutput',        'off', ...
                    'SignalLogging',     'on', ...
                    'SignalLoggingName', 'logsout_sm_car');
                sm_car_config_logging(mdl);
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
                    if batch_sim.Maneuvers.hasWorldSceneVariant(mdl, 'Double_Lane_Change_ISO3888') ...
                            && isfield(MDatabase, 'Double_Lane_Change_ISO3888')
                        sm_car_config_maneuver(mdl, maneuverName);
                        return;
                    end
                    if ~enableFallbacks
                        mode = 'skipped';
                        note = 'Skipped: sm_car/World/Scene lacks Double_Lane_Change_ISO3888 variant.';
                        return;
                    end
                    batch_sim.Maneuvers.configureCommonDefaults(mdl);
                    evalin('base', sprintf('Init = IDatabase.Double_Lane_Change_ISO3888.%s;', vehInst));
                    evalin('base', sprintf('Maneuver = MDatabase.Double_Lane_Change_ISO3888.%s;', vehInst));
                    evalin('base', sprintf('Driver = DDatabase.Double_Lane_Change_ISO3888.%s;', vehInst));
                    batch_sim.Maneuvers.setDriverType(mdl, 'Closed Loop');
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
                    batch_sim.Maneuvers.configureCommonDefaults(mdl);
                    evalin('base', sprintf('Init = IDatabase.Flat.%s;', vehInst));
                    assignin('base', 'Maneuver', batch_sim.Maneuvers.buildFallbackLowSpeedSteer(vehInst));
                    batch_sim.Maneuvers.setDriverType(mdl, 'Open Loop');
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
                    if hasNativeM && batch_sim.Maneuvers.hasWorldSceneVariant(mdl, 'Track_Mallory_Park')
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
                    batch_sim.Maneuvers.configureCommonDefaults(mdl);
                    [initStruct, manvStruct] = batch_sim.Maneuvers.buildFallbackMalloryPark(vehInst, trajPath, isCCW);
                    assignin('base', 'Init', initStruct);
                    assignin('base', 'Maneuver', manvStruct);
                    evalin('base', sprintf('Driver = DDatabase.Mallory_Park.%s;', vehInst));
                    batch_sim.Maneuvers.setDriverType(mdl, 'Closed Loop');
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

        function name = canonicalize(rawName)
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

        function tireClass = resolveTireClass(mKey, explicitTireClass)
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
    end

    methods (Static, Access = private)
        function configureCommonDefaults(mdl)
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

        function setDriverType(mdl, driverType)
            f = Simulink.FindOptions('regexp', 1);
            drive_h = Simulink.findBlocks(mdl, 'popup_driver_type', '.*', f);
            set_param(drive_h, 'popup_driver_type', driverType);
        end

        function tf = hasWorldSceneVariant(mdl, variantLabel)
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

        function vehInst = resolveVehicleInstance()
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

        function m = buildFallbackLowSpeedSteer(vehInst)
            % Open-loop low-speed steering profile matching SVT MDatabase open-loop schema
            m = struct();
            m.Type     = 'Low_Speed_Steer';
            m.Instance = vehInst;

            m.Brake.t.Value         = [0.00  20.00  20.20  25.00  200.00];
            m.Brake.t.Units         = 'sec';
            m.Brake.t.Comments      = '';
            m.Brake.rPedal.Value    = [0.00   0.00   0.40   0.40    0.00];
            m.Brake.rPedal.Units    = '0-1';
            m.Brake.rPedal.Comments = '';

            m.Accel.t.Value         = [0.00   0.50   1.00  19.50  19.80  200.00];
            m.Accel.t.Units         = 'sec';
            m.Accel.t.Comments      = '';
            m.Accel.rPedal.Value    = [0.00   0.00   0.18   0.18   0.00    0.00];
            m.Accel.rPedal.Units    = '0-1';
            m.Accel.rPedal.Comments = '';

            m.Steer.t.Value         = [0.00  3.00  5.00  9.00  11.00  15.00  17.00  200.00];
            m.Steer.t.Units         = 'sec';
            m.Steer.t.Comments      = '';
            m.Steer.aWheel.Value    = deg2rad([0  0  45  45  -45  -45  0  0]);
            m.Steer.aWheel.Units    = 'rad';
            m.Steer.aWheel.Comments = 'Open-loop low-speed left/right steering fallback';

            m.nPreviewPoints.Value    = 5;
            m.nPreviewPoints.Units    = '';
            m.nPreviewPoints.Comments = '';
        end

        function [initStruct, m] = buildFallbackMalloryPark(vehInst, trajPath, isCCW)
            traj = load(trajPath);
            IDatabase = evalin('base', 'IDatabase');

            if isCCW
                traj = batch_sim.Maneuvers.reverseTrajectoryCCW(traj);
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

            m.xMaxLat.Value           = 5;
            m.xMaxLat.Units           = 'm';
            m.xMaxLat.Comments        = '';
            m.vMinTarget.Value        = 5;
            m.vMinTarget.Units        = 'm/s';
            m.vMinTarget.Comments     = '';
            m.vGain.Value             = 1;
            m.vGain.Units             = '';
            m.vGain.Comments          = 'Scales target speed Trajectory vx';
            m.xPreview.x.Value        = [2.5 3 10];
            m.xPreview.x.Units        = 'm';
            m.xPreview.x.Comments     = '';
            m.xPreview.v.Value        = [0 5 20];
            m.xPreview.v.Units        = 'm/s';
            m.xPreview.v.Comments     = '';
            m.nPreviewPoints.Value    = 5;
            m.nPreviewPoints.Units    = '';
            m.nPreviewPoints.Comments = 'For Pure Pursuit Driver';
        end

        function trajCCW = reverseTrajectoryCCW(traj)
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
    end
end

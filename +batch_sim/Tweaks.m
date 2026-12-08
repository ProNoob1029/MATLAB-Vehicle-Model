classdef Tweaks
%BATCH_SIM.TWEAKS Per-run parameter-tweak hooks (muScale, mass, TV/controller, custom hooks).

    methods (Static)
        function desc = applyAll(mdl, runSpec, baseline)
            parts = {};

            % 1) Tire / road friction scaling (scalar or [muFL muFR muRL muRR])
            if ~isempty(runSpec.muScale)
                muVec = batch_sim.Tweaks.normalizeMuScale(runSpec.muScale);
                muBlk = batch_sim.Tweaks.findMuScalingBlock(mdl);
                if ~isempty(muBlk)
                    % Set both mu*_in (inside Ice Patch box) and mu*_out (rest of track)
                    % so muScale applies uniformly across the entire MFEval maneuver.
                    batch_sim.Tweaks.applyMuScaling(muBlk, muVec);
                end
                % Also scale LMUX/LMUY in a cached .tir file for MFMbody tires (CRG tracks),
                % which do not consume sm_car/Road/Mu Scaling by Position.
                [mfApplied, mfDesc] = batch_sim.Tweaks.applyMfmbodyMuScaling(muVec);
                if ~mfApplied && isempty(muBlk)
                    error('sm_car_batch_sim:MissingMuBlock', ...
                        'Could not find "Mu Scaling by Position" block or MFMbody tire in %s.', mdl);
                end
                if mfApplied
                    parts{end+1} = mfDesc;
                else
                    parts{end+1} = batch_sim.Tweaks.formatMuDesc(muVec);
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
            targetCtrlMode = batch_sim.Tweaks.resolveTargetController(runSpec);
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

            % 3b) Runtime-tunable vehicle setup & environment overrides (setupParams)
            if isfield(runSpec, 'setupParams') && isstruct(runSpec.setupParams) && ...
                    ~isempty(fieldnames(runSpec.setupParams))
                setupDesc = batch_sim.Tweaks.applySetupParams(mdl, runSpec.setupParams);
                if ~isempty(setupDesc)
                    parts{end+1} = setupDesc;
                end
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

        function desc = applyTunableFastRestart(mdl, runSpec, baseline)
            % Reset tunable baseline parameters without touching structural variants
            parts = {};

            % Reset Mu Scaling to baseline, then apply runSpec.muScale if provided
            muBlk = batch_sim.Tweaks.findMuScalingBlock(mdl);
            if ~isempty(muBlk)
                if isempty(runSpec.muScale)
                    batch_sim.Tweaks.restoreMuScaling(muBlk, baseline.muScaling);
                else
                    muVec = batch_sim.Tweaks.normalizeMuScale(runSpec.muScale);
                    batch_sim.Tweaks.applyMuScaling(muBlk, muVec);
                    parts{end+1} = batch_sim.Tweaks.formatMuDesc(muVec);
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

            % Reset tunable setup fields to baseline (preserving active Tire class/.tir), then re-apply
            batch_sim.Tweaks.resetTunableSetupParams(mdl, baseline);
            if isfield(runSpec, 'setupParams') && isstruct(runSpec.setupParams) && ...
                    ~isempty(fieldnames(runSpec.setupParams))
                setupDesc = batch_sim.Tweaks.applySetupParams(mdl, runSpec.setupParams);
                if ~isempty(setupDesc)
                    parts{end+1} = setupDesc;
                end
            end

            if ~isempty(runSpec.stopTime)
                parts{end+1} = sprintf('stopTime=%.3gs', runSpec.stopTime); %#ok<AGROW>
            end

            desc = strjoin(parts, '; ');
        end

        function ctrl = resolveTargetController(runSpec)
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

        function desc = formatMuDesc(muVec)
            if all(muVec == muVec(1))
                desc = sprintf('mu=%.3g', muVec(1));
            else
                desc = sprintf('mu=[%.2g,%.2g,%.2g,%.2g]', muVec);
            end
        end

        function muVec = normalizeMuScale(rawMu)
            muVec = double(rawMu(:)');
            if isscalar(muVec)
                muVec = repmat(muVec, 1, 4);
            elseif numel(muVec) ~= 4
                error('sm_car_batch_sim:InvalidMuScale', ...
                    'muScale must be a scalar or 4-element [FL FR RL RR] vector.');
            end
            if any(~isfinite(muVec)) || any(muVec <= 0)
                error('sm_car_batch_sim:InvalidMuScale', ...
                    'muScale values must be finite and strictly > 0.');
            end
        end

        function keyStr = effectiveMfmbodyMuKey(runSpec, tireCls)
            % Returns a structural cache/group key suffix when an MFMbody run uses
            % non-unit muScale (requiring compile-time .tir LMUX/LMUY scaling).
            % Returns '' for MFEval runs or unit-mu MFMbody baselines (preserving
            % existing Rapid target hashes).
            keyStr = '';
            if ~strcmpi(strtrim(char(tireCls)), 'MFMbody') || isempty(runSpec.muScale)
                return;
            end
            muVec = batch_sim.Tweaks.normalizeMuScale(runSpec.muScale);
            if all(abs(muVec - 1.0) < 1e-9)
                return;
            end
            if all(abs(muVec - muVec(1)) < 1e-9)
                keyStr = sprintf('mfmu=%.6g', muVec(1));
            else
                keyStr = sprintf('mfmu=%.6g,%.6g', mean(muVec(1:2)), mean(muVec(3:4)));
            end
        end

        function [applied, desc] = applyMfmbodyMuScaling(muVec, projectRootOverride)
            % Scales LMUX and LMUY in a cached copy of the active .tir file(s) under
            % work/tir_cache/ and points Vehicle.Chassis.Tire*.tirFile.Value to it.
            applied = false;
            desc    = '';
            if ~evalin('base', 'exist(''Vehicle'', ''var'')')
                return;
            end
            Vehicle = evalin('base', 'Vehicle');
            if ~isstruct(Vehicle) || ~isfield(Vehicle, 'Chassis') || ~isstruct(Vehicle.Chassis)
                return;
            end

            chassisFns = fieldnames(Vehicle.Chassis);
            tireFns = chassisFns(startsWith(chassisFns, 'Tire'));
            if isempty(tireFns)
                return;
            end

            if nargin >= 2 && ~isempty(projectRootOverride)
                projectRoot = char(projectRootOverride);
            else
                projectRoot = fileparts(fileparts(mfilename('fullpath')));
            end
            tirCacheDir = fullfile(projectRoot, 'work', 'tir_cache');

            hasSeparateAxles = any(strcmp(tireFns, 'TireA1')) && any(strcmp(tireFns, 'TireA2'));
            scaledMus = [];
            scaledFileNames = {};
            createdAny = false;
            warnedSplit = false;

            for k = 1:numel(tireFns)
                tf = tireFns{k};
                tStruct = Vehicle.Chassis.(tf);
                if ~isstruct(tStruct) || ~isfield(tStruct, 'class') || ...
                        ~isfield(tStruct.class, 'Value') || ...
                        ~strcmpi(strtrim(char(tStruct.class.Value)), 'MFMbody')
                    continue;
                end

                % Resolve which wheels this Tire struct represents
                if hasSeparateAxles && strcmp(tf, 'TireA1')
                    subMu = muVec(1:2);
                elseif hasSeparateAxles && strcmp(tf, 'TireA2')
                    subMu = muVec(3:4);
                else
                    subMu = muVec;
                end
                muScalar = mean(subMu);
                if ~warnedSplit && any(abs(subMu - muScalar) > 1e-6)
                    warning('sm_car_batch_sim:MfmbodyUniformMu', ...
                        ['MFMbody shares a single .tir file across %s; applying averaged ' ...
                         'LMUX/LMUY scale %.4g instead of per-wheel split-mu.'], tf, muScalar);
                    warnedSplit = true;
                end

                applied = true;
                scaledMus(end+1) = muScalar; %#ok<AGROW>
                if abs(muScalar - 1.0) < 1e-9
                    continue;
                end

                if isfield(tStruct, 'tirFile') && isstruct(tStruct.tirFile) && isfield(tStruct.tirFile, 'Value')
                    srcPath = batch_sim.Tweaks.resolveTirPath(tStruct.tirFile.Value);
                    [scaledPath, wasCreated] = batch_sim.Tweaks.ensureScaledTirFile(srcPath, muScalar, tirCacheDir);
                    createdAny = createdAny || wasCreated;
                    [~, nm, ext] = fileparts(scaledPath);
                    scaledFileNames{end+1} = [nm ext]; %#ok<AGROW>
                    Vehicle.Chassis.(tf).tirFile.Value = sprintf('which(''%s%s'')', nm, ext);
                elseif isfield(tStruct, 'TireInner') && isstruct(tStruct.TireInner) && ...
                        isfield(tStruct.TireInner, 'tirFile') && isfield(tStruct.TireInner.tirFile, 'Value')
                    srcPath = batch_sim.Tweaks.resolveTirPath(tStruct.TireInner.tirFile.Value);
                    [scaledPath, wasCreated] = batch_sim.Tweaks.ensureScaledTirFile(srcPath, muScalar, tirCacheDir);
                    createdAny = createdAny || wasCreated;
                    [~, nm, ext] = fileparts(scaledPath);
                    scaledFileNames{end+1} = [nm ext]; %#ok<AGROW>
                    Vehicle.Chassis.(tf).TireInner.tirFile.Value = sprintf('which(''%s%s'')', nm, ext);
                end
            end

            if ~applied
                return;
            end

            if exist(tirCacheDir, 'dir') == 7
                allPaths = strsplit(path, pathsep);
                if ~any(strcmpi(allPaths, tirCacheDir))
                    addpath(tirCacheDir);
                end
                % Rehash if newly created OR if a sibling worker created the file first
                needsRehash = createdAny;
                for sIdx = 1:numel(scaledFileNames)
                    if isempty(which(scaledFileNames{sIdx}))
                        needsRehash = true;
                        break;
                    end
                end
                if needsRehash
                    rehash;
                end
            end
            assignin('base', 'Vehicle', Vehicle);

            if isscalar(scaledMus) || all(abs(scaledMus - scaledMus(1)) < 1e-9)
                desc = sprintf('mu=%.3g (MFMbody LMUX/LMUY)', scaledMus(1));
            else
                desc = sprintf('mu=[%.3g,%.3g] (MFMbody LMUX/LMUY)', scaledMus(1), scaledMus(2));
            end
        end

        function [scaledPath, wasCreated] = ensureScaledTirFile(srcTirPath, muScalar, tirCacheDir)
            wasCreated = false;
            if isempty(srcTirPath) || ~isfile(srcTirPath)
                error('sm_car_batch_sim:MissingTirFile', ...
                    'Could not locate source .tir file for MFMbody scaling: %s', char(srcTirPath));
            end
            if exist(tirCacheDir, 'dir') ~= 7
                mkdir(tirCacheDir);
            end
            [~, baseName, ext] = fileparts(srcTirPath);
            muSlug = strrep(sprintf('%.6g', double(muScalar)), '.', 'p');
            muSlug = strrep(muSlug, '-', 'm');
            scaledPath = fullfile(tirCacheDir, sprintf('%s_mu%s%s', baseName, muSlug, ext));

            if isfile(scaledPath)
                d = dir(scaledPath);
                if ~isempty(d) && d(1).bytes > 0
                    return;
                end
            end

            rawTxt = fileread(srcTirPath);
            [newTxt, foundX, foundY] = batch_sim.Tweaks.scaleTirLmuText(rawTxt, muScalar);
            if ~foundX || ~foundY
                error('sm_car_batch_sim:MissingTirLmu', ...
                    'Source .tir file "%s" is missing LMUX (%d) or LMUY (%d).', ...
                    srcTirPath, foundX, foundY);
            end

            tmpPath = sprintf('%s.tmp_%d_%d', scaledPath, round(batch_sim.Util.currentPid()), randi(99999));
            fid = fopen(tmpPath, 'w');
            if fid == -1
                error('sm_car_batch_sim:TirWriteFailed', 'Failed to create scaled .tir file: %s', tmpPath);
            end
            cleanupFid = onCleanup(@() fclose(fid)); %#ok<NASGU>
            fwrite(fid, newTxt, 'char');
            clear cleanupFid;
            movefile(tmpPath, scaledPath, 'f');
            wasCreated = true;
        end

        function srcPath = resolveTirPath(tirExpr)
            expr = strtrim(char(tirExpr));
            expr = strrep(expr, '''''', '''');
            srcPath = '';
            if isfile(expr)
                srcPath = expr;
                return;
            end
            tok = regexp(expr, 'which\s*\(\s*''([^'']+)''\s*\)', 'tokens', 'once');
            if ~isempty(tok)
                srcPath = which(tok{1});
                if ~isempty(srcPath) && isfile(srcPath)
                    return;
                end
            end
            try
                val = eval(expr);
                if (ischar(val) || isstring(val)) && isfile(char(val))
                    srcPath = char(val);
                    return;
                end
            catch
            end
            w = which(expr);
            if ~isempty(w) && isfile(w)
                srcPath = w;
            end
        end

        function [newTxt, foundX, foundY] = scaleTirLmuText(rawTxt, muScalar)
            lines = regexp(rawTxt, '\r\n|\n|\r', 'split');
            foundX = false;
            foundY = false;
            for i = 1:numel(lines)
                ln = lines{i};
                tok = regexp(ln, '^(\s*)(LMUX|LMUY)(\s*=\s*)([+-]?\d*\.?\d+(?:[eEdD][+-]?\d+)?)(.*)$', ...
                    'tokens', 'once');
                if ~isempty(tok)
                    valStr = strrep(strrep(tok{4}, 'D', 'E'), 'd', 'e');
                    oldVal = str2double(valStr);
                    if ~isnan(oldVal)
                        newVal = oldVal * double(muScalar);
                        lines{i} = sprintf('%s%s%s%.8g%s', tok{1}, tok{2}, tok{3}, newVal, tok{5});
                        if strcmp(tok{2}, 'LMUX'), foundX = true; end
                        if strcmp(tok{2}, 'LMUY'), foundY = true; end
                    end
                end
            end
            newTxt = strjoin(lines, newline);
        end

        function desc = applySetupParams(mdl, sp)
            % Applies runtime-tunable vehicle setup & environment overrides to base
            % workspace (Vehicle, Maneuver) and block params (Road/Input fWindCar).
            desc = '';
            if ~isstruct(sp) || isempty(fieldnames(sp))
                return;
            end
            fns = fieldnames(sp);
            Vehicle = evalin('base', 'Vehicle');
            vehDirty = false;
            appliedNames = {};

            for k = 1:numel(fns)
                fn  = fns{k};
                val = sp.(fn);
                if isempty(val)
                    continue;
                end
                switch fn
                    case 'springK_F'
                        Vehicle.Chassis.Spring.Axle1.K.Value = double(val);
                        vehDirty = true;
                    case 'springK_R'
                        Vehicle.Chassis.Spring.Axle2.K.Value = double(val);
                        vehDirty = true;
                    case 'springPreload_F'
                        Vehicle.Chassis.Spring.Axle1.xPreload.Value = double(val);
                        vehDirty = true;
                    case 'springPreload_R'
                        Vehicle.Chassis.Spring.Axle2.xPreload.Value = double(val);
                        vehDirty = true;
                    case 'arbK_F'
                        Vehicle.Chassis.SuspA1.AntiRollBar.k.Value = double(val);
                        vehDirty = true;
                    case 'arbK_R'
                        Vehicle.Chassis.SuspA2.AntiRollBar.k.Value = double(val);
                        vehDirty = true;
                    case 'aeroCL'
                        Vehicle.Chassis.Aero.CL.Value = double(val);
                        vehDirty = true;
                    case 'aeroCD'
                        Vehicle.Chassis.Aero.CD.Value = double(val);
                        vehDirty = true;
                    case 'airDensity'
                        Vehicle.Chassis.Aero.rho_air.Value = double(val);
                        vehDirty = true;
                    case 'brakeMaxBar_F'
                        Vehicle.Brakes.Axle1.Caliper.pMax.Value = double(val);
                        vehDirty = true;
                    case 'brakeMaxBar_R'
                        Vehicle.Brakes.Axle2.Caliper.pMax.Value = double(val);
                        vehDirty = true;
                    case 'windForceN'
                        wVec = batch_sim.Tweaks.normalizeWindForce(val);
                        windBlk = batch_sim.Tweaks.findWindCarBlock(mdl);
                        if isempty(windBlk)
                            error('sm_car_batch_sim:MissingWindBlock', ...
                                'Could not find "Input fWindCar" block in %s.', mdl);
                        end
                        if any(abs(wVec) > 0)
                            set_param(windBlk, ...
                                'fWind', sprintf('[%.6g %.6g %.6g]', wVec(1), wVec(2), wVec(3)), ...
                                'dWind', '0', ...
                                'tWind', '10000');
                        else
                            set_param(windBlk, 'fWind', '[0 0 0]', 'dWind', '30000');
                        end
                    case 'vGain'
                        if evalin('base', 'exist(''Maneuver'', ''var'')')
                            Maneuver = evalin('base', 'Maneuver');
                            if isstruct(Maneuver) && isfield(Maneuver, 'vGain')
                                Maneuver.vGain.Value = double(val);
                                assignin('base', 'Maneuver', Maneuver);
                            end
                        end
                    otherwise
                        error('sm_car_batch_sim:UnknownSetupParam', ...
                            'Unknown setupParams field "%s".', fn);
                end
                appliedNames{end+1} = fn; %#ok<AGROW>
            end

            if vehDirty
                assignin('base', 'Vehicle', Vehicle);
            end
            if ~isempty(appliedNames)
                desc = sprintf('setup(%s)', strjoin(appliedNames, ','));
            end
        end

        function resetTunableSetupParams(mdl, baseline)
            % Restores only runtime-tunable setup fields without clobbering active Tire class/.tir.
            if evalin('base', 'exist(''Vehicle'', ''var'')') && isfield(baseline, 'Vehicle')
                Vehicle = evalin('base', 'Vehicle');
                bV = baseline.Vehicle;
                try Vehicle.Chassis.Spring.Axle1.K.Value          = bV.Chassis.Spring.Axle1.K.Value;          catch, end
                try Vehicle.Chassis.Spring.Axle2.K.Value          = bV.Chassis.Spring.Axle2.K.Value;          catch, end
                try Vehicle.Chassis.Spring.Axle1.xPreload.Value   = bV.Chassis.Spring.Axle1.xPreload.Value;   catch, end
                try Vehicle.Chassis.Spring.Axle2.xPreload.Value   = bV.Chassis.Spring.Axle2.xPreload.Value;   catch, end
                try Vehicle.Chassis.SuspA1.AntiRollBar.k.Value    = bV.Chassis.SuspA1.AntiRollBar.k.Value;    catch, end
                try Vehicle.Chassis.SuspA2.AntiRollBar.k.Value    = bV.Chassis.SuspA2.AntiRollBar.k.Value;    catch, end
                try Vehicle.Chassis.Aero.CL.Value                 = bV.Chassis.Aero.CL.Value;                 catch, end
                try Vehicle.Chassis.Aero.CD.Value                 = bV.Chassis.Aero.CD.Value;                 catch, end
                try Vehicle.Chassis.Aero.rho_air.Value            = bV.Chassis.Aero.rho_air.Value;            catch, end
                try Vehicle.Brakes.Axle1.Caliper.pMax.Value       = bV.Brakes.Axle1.Caliper.pMax.Value;       catch, end
                try Vehicle.Brakes.Axle2.Caliper.pMax.Value       = bV.Brakes.Axle2.Caliper.pMax.Value;       catch, end
                assignin('base', 'Vehicle', Vehicle);
            end
            windBlk = batch_sim.Tweaks.findWindCarBlock(mdl);
            if ~isempty(windBlk) && isfield(baseline, 'windCar') && isstruct(baseline.windCar)
                batch_sim.Tweaks.restoreWindCar(windBlk, baseline.windCar);
            end
            if evalin('base', 'exist(''Maneuver'', ''var'')') && isfield(baseline, 'MDatabase')
                Maneuver = evalin('base', 'Maneuver');
                if isstruct(Maneuver) && isfield(Maneuver, 'Type') && isfield(Maneuver, 'Instance') && ...
                        isfield(Maneuver, 'vGain')
                    try
                        Maneuver.vGain.Value = baseline.MDatabase.(Maneuver.Type).(Maneuver.Instance).vGain.Value;
                        assignin('base', 'Maneuver', Maneuver);
                    catch
                    end
                end
            end
        end

        function wVec = normalizeWindForce(rawWind)
            wVec = double(rawWind(:)');
            if numel(wVec) == 2
                wVec = [wVec(1), wVec(2), 0];
            elseif numel(wVec) ~= 3
                error('sm_car_batch_sim:InvalidWindForce', ...
                    'windForceN must be a 2-element [Fx Fy] or 3-element [Fx Fy Fz] vector in Newtons.');
            end
            if any(~isfinite(wVec))
                error('sm_car_batch_sim:InvalidWindForce', ...
                    'windForceN values must be finite.');
            end
        end

        function windBlk = findWindCarBlock(mdl)
            windBlk = '';
            if ~bdIsLoaded(mdl)
                return;
            end
            f = Simulink.FindOptions('LookUnderMasks', 'all');
            h = Simulink.findBlocks(mdl, 'Name', 'Input fWindCar', f);
            if ~isempty(h)
                windBlk = getfullname(h(1));
            end
        end

        function restoreWindCar(windBlk, baseWind)
            set_param(windBlk, ...
                'fWind', char(baseWind.fWind), ...
                'dWind', char(baseWind.dWind), ...
                'tWind', char(baseWind.tWind));
        end

        function muBlk = findMuScalingBlock(mdl)
            f = Simulink.FindOptions('LookUnderMasks', 'all');
            h = Simulink.findBlocks(mdl, 'Name', 'Mu Scaling by Position', f);
            if isempty(h)
                muBlk = '';
            else
                muBlk = getfullname(h(1));
            end
        end

        function applyMuScaling(muBlk, muVec)
            fl = num2str(muVec(1), '%.6g');
            fr = num2str(muVec(2), '%.6g');
            rl = num2str(muVec(3), '%.6g');
            rr = num2str(muVec(4), '%.6g');
            set_param(muBlk, ...
                'muFL_in',  fl, 'muFR_in',  fr, 'muRL_in',  rl, 'muRR_in',  rr, ...
                'muFL_out', fl, 'muFR_out', fr, 'muRL_out', rl, 'muRR_out', rr);
        end

        function restoreMuScaling(muBlk, baseMu)
            if numel(baseMu) >= 8
                set_param(muBlk, ...
                    'muFL_in',  baseMu{1}, 'muFR_in',  baseMu{2}, ...
                    'muRL_in',  baseMu{3}, 'muRR_in',  baseMu{4}, ...
                    'muFL_out', baseMu{5}, 'muFR_out', baseMu{6}, ...
                    'muRL_out', baseMu{7}, 'muRR_out', baseMu{8});
            else
                set_param(muBlk, ...
                    'muFL_in',  baseMu{1}, 'muFR_in',  baseMu{2}, ...
                    'muRL_in',  baseMu{3}, 'muRR_in',  baseMu{4}, ...
                    'muFL_out', baseMu{1}, 'muFR_out', baseMu{2}, ...
                    'muRL_out', baseMu{3}, 'muRR_out', baseMu{4});
            end
        end
    end
end

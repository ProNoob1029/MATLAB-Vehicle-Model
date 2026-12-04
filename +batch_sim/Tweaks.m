classdef Tweaks
%BATCH_SIM.TWEAKS Per-run parameter-tweak hooks (muScale, mass, TV/controller, custom hooks).

    methods (Static)
        function desc = applyAll(mdl, runSpec, baseline)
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
                muBlk = batch_sim.Tweaks.findMuScalingBlock(mdl);
                if isempty(muBlk)
                    error('sm_car_batch_sim:MissingMuBlock', ...
                        'Could not find "Mu Scaling by Position" block in %s.', mdl);
                end
                % Set both mu*_in (inside Ice Patch box) and mu*_out (rest of track)
                % so muScale applies uniformly across the entire maneuver.
                batch_sim.Tweaks.applyMuScaling(muBlk, muVec);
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
                    muVec = double(runSpec.muScale);
                    if isscalar(muVec)
                        muVec = repmat(muVec, 1, 4);
                    elseif numel(muVec) ~= 4
                        error('sm_car_batch_sim:InvalidMuScale', ...
                            'muScale must be a scalar or 4-element [FL FR RL RR] vector.');
                    end
                    batch_sim.Tweaks.applyMuScaling(muBlk, muVec);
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

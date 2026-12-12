classdef Params
%BATCH_SIM.PARAMS Single source of truth for v2 tunable parameters, validation,
%   in-memory bp_* Rapid Accelerator binding, RTP patching, and Normal-mode overrides.

    methods (Static)
        function tbl = specs()
            %SPECS Return parameter definitions: {name, len, minVal, maxVal, runtime, units}.
            %   len == 0 indicates scalar or 4-element [FL FR RL RR] vector (muScale).
            tbl = { ...
                'mass',            1,    50,    2000, true,  'kg'; ...
                'inertia',         3,     1,   10000, true,  'kg*m^2'; ...
                'cgPos',           3,    -5,       5, true,  'm'; ...
                'copPos',          3,    -5,       5, true,  'm'; ...
                'aeroCL',          1,   -10,       5, true,  '-'; ...
                'aeroCD',          1,     0,       5, true,  '-'; ...
                'airDensity',      1,   0.5,     2.0, true,  'kg/m^3'; ...
                'springK_F',       1,  1000,    5e5,  true,  'N/m'; ...
                'springK_R',       1,  1000,    5e5,  true,  'N/m'; ...
                'springPreload_F', 1,  -0.2,     0.2, true,  'm'; ...
                'springPreload_R', 1,  -0.2,     0.2, true,  'm'; ...
                'arbK_F',          1,     0,    5000, true,  'N*m/deg'; ...
                'arbK_R',          1,     0,    5000, true,  'N*m/deg'; ...
                'camber_F',        1,   -10,      10, true,  'deg'; ...
                'camber_R',        1,   -10,      10, true,  'deg'; ...
                'toe_F',           1,    -5,       5, true,  'deg'; ...
                'toe_R',           1,    -5,       5, true,  'deg'; ...
                'brakeMaxBar_F',   1,     1,     300, true,  'bar'; ...
                'brakeMaxBar_R',   1,     1,     300, true,  'bar'; ...
                'muScale',         0,  0.05,     3.0, true,  '-'; ...
                'windForceN',      3, -5000,    5000, true,  'N'; ...
                'windDelay',       1,     0,     1e6, true,  's'; ...
                'windDuration',    1,     0,     1e6, true,  's'; ...
                'vGain',           1,   0.1,     2.0, true,  '-'; ...
                'finalLap',        1,     0,    1000, true,  'laps'; ...
                'damperScale_F',   1,   0.1,     5.0, false, '-'; ...
                'damperScale_R',   1,   0.1,     5.0, false, '-' ...
            };
        end

        function tf = isKnown(name)
            tbl = batch_sim.Params.specs();
            tf  = any(strcmp(tbl(:, 1), char(name)));
        end

        function pOut = validateStruct(pIn)
            %VALIDATESTRUCT Validate and normalize a run params struct.
            pOut = struct();
            if isempty(pIn) || ~isstruct(pIn)
                return;
            end
            tbl = batch_sim.Params.specs();
            names = tbl(:, 1);
            fns = fieldnames(pIn);
            for k = 1:numel(fns)
                fn  = fns{k};
                val = pIn.(fn);
                if isempty(val), continue; end
                idx = find(strcmp(names, fn), 1);
                if isempty(idx)
                    error('batch_sim:UnknownParam', 'Unknown parameter "%s".', fn);
                end
                if ~isnumeric(val) || any(~isfinite(val(:)))
                    error('batch_sim:InvalidParamValue', 'Parameter "%s" must be finite numeric.', fn);
                end
                v = double(val(:)');
                reqLen = tbl{idx, 2};
                lo     = tbl{idx, 3};
                hi     = tbl{idx, 4};
                if reqLen == 0
                    if ~(isscalar(v) || numel(v) == 4)
                        error('batch_sim:InvalidParamSize', ...
                            'Parameter "%s" must be scalar or 1x4 [FL FR RL RR].', fn);
                    end
                elseif numel(v) ~= reqLen
                    error('batch_sim:InvalidParamSize', ...
                        'Parameter "%s" must have length %d (got %d).', fn, reqLen, numel(v));
                end
                if any(v < lo) || any(v > hi)
                    error('batch_sim:ParamOutOfBounds', ...
                        'Parameter "%s" out of bounds [%g, %g].', fn, lo, hi);
                end
                pOut.(fn) = v;
            end
        end

        function st = structuralParams(pStruct)
            %STRUCTURALPARAMS Extract compile-time structural parameters (affect target hash).
            st = struct('damperScale_F', 1.0, 'damperScale_R', 1.0);
            if isstruct(pStruct)
                if isfield(pStruct, 'damperScale_F') && ~isempty(pStruct.damperScale_F)
                    st.damperScale_F = double(pStruct.damperScale_F);
                end
                if isfield(pStruct, 'damperScale_R') && ~isempty(pStruct.damperScale_R)
                    st.damperScale_R = double(pStruct.damperScale_R);
                end
            end
        end

        function applyStructural(st, baseVehicle)
            %APPLYSTRUCTURAL Scale compile-time damper force tables in base workspace Vehicle.
            Vehicle = evalin('base', 'Vehicle');
            dF = 1.0; dR = 1.0;
            if isstruct(st)
                if isfield(st, 'damperScale_F'), dF = double(st.damperScale_F); end
                if isfield(st, 'damperScale_R'), dR = double(st.damperScale_R); end
            end
            baseA1 = baseVehicle.Chassis.Damper.Axle1.Damping.Value;
            baseA2 = baseVehicle.Chassis.Damper.Axle2.Damping.Value;
            Vehicle.Chassis.Damper.Axle1.Damping.Value = [baseA1(:, 1), baseA1(:, 2) * dF];
            Vehicle.Chassis.Damper.Axle2.Damping.Value = [baseA2(:, 1), baseA2(:, 2) * dR];
            assignin('base', 'Vehicle', Vehicle);
        end

        function info = bindToModel(mdl)
            %BINDTOMODEL Seed scalar/vector double bp_* base vars and rebind block masks in memory.
            %   Never saves the model; call right before buildRapidAcceleratorTarget.
            V = evalin('base', 'Vehicle');
            defs = struct();
            defs.bp_mass            = double(V.Chassis.Body.m.Value);
            defs.bp_inertia         = double(V.Chassis.Body.J.Value(:)');
            defs.bp_cgPos           = double(V.Chassis.Body.sCG.Value(:)');
            defs.bp_copPos          = double(V.Chassis.Aero.sPressureCentre.Value(:)');
            defs.bp_aeroCL          = double(V.Chassis.Aero.CL.Value);
            defs.bp_aeroCD          = double(V.Chassis.Aero.CD.Value);
            defs.bp_airDensity      = double(V.Chassis.Aero.rho_air.Value);
            defs.bp_springK_F       = double(V.Chassis.Spring.Axle1.K.Value);
            defs.bp_springK_R       = double(V.Chassis.Spring.Axle2.K.Value);
            defs.bp_springPreload_F = double(V.Chassis.Spring.Axle1.xPreload.Value);
            defs.bp_springPreload_R = double(V.Chassis.Spring.Axle2.xPreload.Value);
            defs.bp_arbK_F          = double(V.Chassis.SuspA1.AntiRollBar.k.Value);
            defs.bp_arbK_R          = double(V.Chassis.SuspA2.AntiRollBar.k.Value);
            cF = double(V.Chassis.SuspA1.Linkage.Upright.aCamber.Value);
            cR = double(V.Chassis.SuspA2.Linkage.Upright.aCamber.Value);
            tF = double(V.Chassis.SuspA1.Linkage.Upright.aToe.Value);
            tR = double(V.Chassis.SuspA2.Linkage.Upright.aToe.Value);
            defs.bp_alignL1         = [ tF, -cF, 0];
            defs.bp_alignR1         = [-tF,  cF, 0];
            defs.bp_alignL2         = [ tR, -cR, 0];
            defs.bp_alignR2         = [-tR,  cR, 0];
            defs.bp_brakeMaxBar_F   = double(V.Brakes.Axle1.Caliper.pMax.Value);
            defs.bp_brakeMaxBar_R   = double(V.Brakes.Axle2.Caliper.pMax.Value);
            defs.bp_muFL            = 1.0;
            defs.bp_muFR            = 1.0;
            defs.bp_muRL            = 1.0;
            defs.bp_muRR            = 1.0;
            defs.bp_windForceN      = [0, 0, 0];
            defs.bp_windDelay       = 30000.0;
            defs.bp_windDuration    = 2.0;
            defs.bp_vGain           = 1.0;
            if evalin('base', 'exist(''Maneuver'', ''var'')')
                M = evalin('base', 'Maneuver');
                if isstruct(M) && isfield(M, 'vGain') && isfield(M.vGain, 'Value')
                    defs.bp_vGain = double(M.vGain.Value);
                end
            end
            defs.bp_finalLap        = str2double(get_param([mdl '/Check'], 'Final_lap'));
            defs.bp_timeLapFinal    = str2double(get_param([mdl '/Check'], 'Time_Lap_Final'));
            if isnan(defs.bp_finalLap),     defs.bp_finalLap     = 1.0;     end
            if isnan(defs.bp_timeLapFinal), defs.bp_timeLapFinal = 10000.0; end
            defs.bp_batchCtrlEnable = 0.0;

            % Seed all bp_* variables into base workspace
            vNames = fieldnames(defs);
            for k = 1:numel(vNames)
                assignin('base', vNames{k}, defs.(vNames{k}));
            end

            % Rebind block masks in memory (suppress only link-override chatter)
            wIds = {'Simulink:Commands:SetParamLinkChangeWarn', ...
                    'Simulink:Blocks:ParamOverrideInsideLibLink'};
            wPrev = cellfun(@(id) warning('off', id), wIds, 'UniformOutput', false);
            cWarn = onCleanup(@() cellfun(@warning, wPrev));
            bindings = batch_sim.Params.maskBindings(mdl);
            boundVars = {};
            for k = 1:size(bindings, 1)
                blk   = bindings{k, 1};
                mPar  = bindings{k, 2};
                bpVar = bindings{k, 3};
                if getSimulinkBlockHandle(blk) ~= -1
                    set_param(blk, mPar, bpVar);
                    if ~any(strcmp(boundVars, bpVar))
                        boundVars{end+1} = bpVar; %#ok<AGROW>
                    end
                end
            end
            clear cWarn;

            info = struct('baseDefaults', defs, 'boundVars', {boundVars});
        end

        function rtpOut = applyToRtp(rtp, runParams, targetMeta, batchCtrlEnable)
            %APPLYTORTP Patch a Rapid Accelerator RTP struct with run bp_* overrides.
            if nargin < 4, batchCtrlEnable = 1; end
            overrides = batch_sim.Params.toBpMap(runParams, targetMeta.baseDefaults, batchCtrlEnable);
            availVars = batch_sim.Params.rtpVarNames(rtp);

            nvArgs = {};
            ovNames = fieldnames(overrides);
            for k = 1:numel(ovNames)
                vn = ovNames{k};
                if isempty(availVars) || any(strcmp(availVars, vn))
                    nvArgs{end+1} = vn; %#ok<AGROW>
                    nvArgs{end+1} = double(overrides.(vn)); %#ok<AGROW>
                elseif ~strcmp(vn, 'bp_batchCtrlEnable')
                    warning('batch_sim:UnusedRtpParam', ...
                        'Parameter variable "%s" is not tunable in compiled target "%s" (skipped).', ...
                        vn, targetMeta.maneuver);
                end
            end

            if isempty(nvArgs)
                rtpOut = rtp;
            else
                rtpOut = Simulink.BlockDiagram.modifyTunableParameters(rtp, nvArgs{:});
            end
        end

        function applyNormal(mdl, runParams, baseline, batchCtrlEnable)
            %APPLYNORMAL Apply all run parameters directly to base workspace & block masks.
            if nargin < 4, batchCtrlEnable = 1; end
            V = baseline.Vehicle;
            p = runParams;
            if isempty(p) || ~isstruct(p), p = struct(); end

            if isfield(p, 'mass'),            V.Chassis.Body.m.Value                            = p.mass; end
            if isfield(p, 'inertia'),         V.Chassis.Body.J.Value                            = p.inertia; end
            if isfield(p, 'cgPos'),           V.Chassis.Body.sCG.Value                          = p.cgPos; end
            if isfield(p, 'copPos'),          V.Chassis.Aero.sPressureCentre.Value              = p.copPos; end
            if isfield(p, 'aeroCL'),          V.Chassis.Aero.CL.Value                           = p.aeroCL; end
            if isfield(p, 'aeroCD'),          V.Chassis.Aero.CD.Value                           = p.aeroCD; end
            if isfield(p, 'airDensity'),      V.Chassis.Aero.rho_air.Value                      = p.airDensity; end
            if isfield(p, 'springK_F'),       V.Chassis.Spring.Axle1.K.Value                    = p.springK_F; end
            if isfield(p, 'springK_R'),       V.Chassis.Spring.Axle2.K.Value                    = p.springK_R; end
            if isfield(p, 'springPreload_F'), V.Chassis.Spring.Axle1.xPreload.Value             = p.springPreload_F; end
            if isfield(p, 'springPreload_R'), V.Chassis.Spring.Axle2.xPreload.Value             = p.springPreload_R; end
            if isfield(p, 'arbK_F'),          V.Chassis.SuspA1.AntiRollBar.k.Value              = p.arbK_F; end
            if isfield(p, 'arbK_R'),          V.Chassis.SuspA2.AntiRollBar.k.Value              = p.arbK_R; end
            if isfield(p, 'camber_F'),        V.Chassis.SuspA1.Linkage.Upright.aCamber.Value    = p.camber_F; end
            if isfield(p, 'camber_R'),        V.Chassis.SuspA2.Linkage.Upright.aCamber.Value    = p.camber_R; end
            if isfield(p, 'toe_F'),           V.Chassis.SuspA1.Linkage.Upright.aToe.Value       = p.toe_F; end
            if isfield(p, 'toe_R'),           V.Chassis.SuspA2.Linkage.Upright.aToe.Value       = p.toe_R; end
            if isfield(p, 'brakeMaxBar_F'),   V.Brakes.Axle1.Caliper.pMax.Value                 = p.brakeMaxBar_F; end
            if isfield(p, 'brakeMaxBar_R'),   V.Brakes.Axle2.Caliper.pMax.Value                 = p.brakeMaxBar_R; end
            assignin('base', 'Vehicle', V);

            st = batch_sim.Params.structuralParams(p);
            batch_sim.Params.applyStructural(st, baseline.Vehicle);

            % Driver speed gain
            if isfield(p, 'vGain') && evalin('base', 'exist(''Maneuver'', ''var'')')
                M = evalin('base', 'Maneuver');
                if isstruct(M) && isfield(M, 'vGain') && isfield(M.vGain, 'Value')
                    M.vGain.Value = p.vGain;
                    assignin('base', 'Maneuver', M);
                end
            end

            % Friction scaling (both MFEval & MFMbody via RdBus.TyreScaling)
            muVec = [1, 1, 1, 1];
            if isfield(p, 'muScale')
                muVec = batch_sim.Params.normalizeMu(p.muScale);
            end
            muBlk = [mdl '/Road/Mu Scaling by Position'];
            if getSimulinkBlockHandle(muBlk) ~= -1
                set_param(muBlk, ...
                    'muFL_in',  num2str(muVec(1), 8), 'muFL_out', num2str(muVec(1), 8), ...
                    'muFR_in',  num2str(muVec(2), 8), 'muFR_out', num2str(muVec(2), 8), ...
                    'muRL_in',  num2str(muVec(3), 8), 'muRL_out', num2str(muVec(3), 8), ...
                    'muRR_in',  num2str(muVec(4), 8), 'muRR_out', num2str(muVec(4), 8));
            end

            % Wind force
            windBlk = [mdl '/Road/Input fWindCar'];
            if getSimulinkBlockHandle(windBlk) ~= -1
                [wF, wD, wT] = batch_sim.Params.resolveWind(p);
                set_param(windBlk, ...
                    'fWind', sprintf('[%.8g %.8g %.8g]', wF(1), wF(2), wF(3)), ...
                    'dWind', num2str(wD, 8), ...
                    'tWind', num2str(wT, 8));
            end

            % Check block: Final_lap + batchCtrlEnable
            chkBlk = [mdl '/Check'];
            if getSimulinkBlockHandle(chkBlk) ~= -1
                if isfield(p, 'finalLap')
                    [fLap, tLap] = batch_sim.Params.resolveFinalLap(p.finalLap);
                    set_param(chkBlk, 'Final_lap', num2str(fLap), 'Time_Lap_Final', num2str(tLap));
                end
                set_param(chkBlk, 'batchCtrlEnable', num2str(double(logical(batchCtrlEnable))));
            end
        end

        function names = rtpVarNames(rtp)
            %RTPVARNAMES Return cellstr of tunable variable identifiers present in an RTP struct.
            names = {};
            if ~isstruct(rtp) || ~isfield(rtp, 'parameters') || isempty(rtp.parameters)
                return;
            end
            for i = 1:numel(rtp.parameters)
                pItem = rtp.parameters(i);
                if isfield(pItem, 'map') && isstruct(pItem.map)
                    for j = 1:numel(pItem.map)
                        if isfield(pItem.map(j), 'Identifier') && ~isempty(pItem.map(j).Identifier)
                            names{end+1} = char(pItem.map(j).Identifier); %#ok<AGROW>
                        end
                    end
                end
            end
            names = unique(names);
        end

        function muVec = normalizeMu(rawMu)
            v = double(rawMu(:)');
            if isscalar(v)
                muVec = repmat(v, 1, 4);
            else
                muVec = v(1:4);
            end
        end
    end

    methods (Static, Access = private)
        function bindings = maskBindings(mdl)
            %MASKBINDINGS Active-variant-aware block path -> mask parameter -> bp_* mapping.
            v  = [mdl '/Vehicle/Vehicle'];
            c  = [v '/Chassis'];
            sp = [c '/Spring/Independent'];
            a1 = [c '/SuspA1/Linkage'];
            a2 = [c '/SuspA2/Linkage'];
            mu = [mdl '/Road/Mu Scaling by Position'];
            wd = [mdl '/Road/Input fWindCar'];
            ck = [mdl '/Check'];

            spL1 = batch_sim.Params.activeChild(sp, 'Spring L1', 'Linear');
            spR1 = batch_sim.Params.activeChild(sp, 'Spring R1', 'Linear');
            spL2 = batch_sim.Params.activeChild(sp, 'Spring L2', 'Linear');
            spR2 = batch_sim.Params.activeChild(sp, 'Spring R2', 'Linear');
            arb1 = batch_sim.Params.activeChild(a1, 'Anti Roll Bar', 'Droplink Rod');
            arb2 = batch_sim.Params.activeChild(a2, 'Anti Roll Bar', 'Droplink Rod Rear');
            brk  = batch_sim.Params.activeChild(v,  'Brakes', 'PedalAbstract DiscDisc');
            sens = batch_sim.Params.findChildByName([a2 '/Steer'], 'Body Sensor', [a2 '/Steer/None/Body Sensor']);

            lnkL1 = batch_sim.Params.activeChild(a1, 'Linkage L', 'DoubleWishbone Pushrod');
            lnkR1 = batch_sim.Params.activeChild(a1, 'Linkage R', 'DoubleWishbone Pushrod');
            lnkL2 = batch_sim.Params.activeChild(a2, 'Linkage L', 'DoubleWishbone Pushrod NoSteer');
            lnkR2 = batch_sim.Params.activeChild(a2, 'Linkage R', 'DoubleWishbone Pushrod NoSteer');
            tcL1  = batch_sim.Params.findChildByName(lnkL1, 'Transform Toe Camber', [lnkL1 '/Upright/LA to Bearing/Transform Toe Camber']);
            tcR1  = batch_sim.Params.findChildByName(lnkR1, 'Transform Toe Camber', [lnkR1 '/Upright/LA to Bearing/Transform Toe Camber']);
            tcL2  = batch_sim.Params.findChildByName(lnkL2, 'Transform Toe Camber', [lnkL2 '/Upright/LA to Bearing/Transform Toe Camber']);
            tcR2  = batch_sim.Params.findChildByName(lnkR2, 'Transform Toe Camber', [lnkR2 '/Upright/LA to Bearing/Transform Toe Camber']);

            bindings = { ...
                [c '/Body'],                                             'chassis_mass',           'bp_mass'; ...
                [c '/Body'],                                             'chassis_inertia',        'bp_inertia'; ...
                [c '/Body'],                                             'hp_chassis_cg',          'bp_cgPos'; ...
                sens,                                                    'offset_body_sensor',     'bp_cgPos'; ...
                [c '/Aero'],                                             'sCentreOfPressure',      'bp_copPos'; ...
                [c '/Aero'],                                             'CL',                     'bp_aeroCL'; ...
                [c '/Aero'],                                             'CD',                     'bp_aeroCD'; ...
                [c '/Aero'],                                             'rho',                    'bp_airDensity'; ...
                spL1,                                                    'spr_k',                  'bp_springK_F'; ...
                spR1,                                                    'spr_k',                  'bp_springK_F'; ...
                spL2,                                                    'spr_k',                  'bp_springK_R'; ...
                spR2,                                                    'spr_k',                  'bp_springK_R'; ...
                spL1,                                                    'spr_def0',               'bp_springPreload_F'; ...
                spR1,                                                    'spr_def0',               'bp_springPreload_F'; ...
                spL2,                                                    'spr_def0',               'bp_springPreload_R'; ...
                spR2,                                                    'spr_def0',               'bp_springPreload_R'; ...
                arb1,                                                    'k',                      'bp_arbK_F'; ...
                arb2,                                                    'k',                      'bp_arbK_R'; ...
                tcL1,                                                    'RotationSequenceAngles', 'bp_alignL1'; ...
                tcR1,                                                    'RotationSequenceAngles', 'bp_alignR1'; ...
                tcL2,                                                    'RotationSequenceAngles', 'bp_alignL2'; ...
                tcR2,                                                    'RotationSequenceAngles', 'bp_alignR2'; ...
                brk,                                                     'brk_max_p_a1',           'bp_brakeMaxBar_F'; ...
                brk,                                                     'brk_max_p_a2',           'bp_brakeMaxBar_R'; ...
                mu,                                                      'muFL_in',                'bp_muFL'; ...
                mu,                                                      'muFL_out',               'bp_muFL'; ...
                mu,                                                      'muFR_in',                'bp_muFR'; ...
                mu,                                                      'muFR_out',               'bp_muFR'; ...
                mu,                                                      'muRL_in',                'bp_muRL'; ...
                mu,                                                      'muRL_out',               'bp_muRL'; ...
                mu,                                                      'muRR_in',                'bp_muRR'; ...
                mu,                                                      'muRR_out',               'bp_muRR'; ...
                wd,                                                      'fWind',                  'bp_windForceN'; ...
                wd,                                                      'dWind',                  'bp_windDelay'; ...
                wd,                                                      'tWind',                  'bp_windDuration'; ...
                [mdl '/Driver/Closed Loop/Maneuver/Target Speed Gain'],  'Value',                  'bp_vGain'; ...
                ck,                                                      'Final_lap',              'bp_finalLap'; ...
                ck,                                                      'Time_Lap_Final',         'bp_timeLapFinal'; ...
                ck,                                                      'batchCtrlEnable',        'bp_batchCtrlEnable' ...
            };
        end

        function childPath = activeChild(parentSys, subName, fallbackChoice)
            %ACTIVECHILD Resolve the active variant choice inside a Variant Subsystem.
            varBlk    = [parentSys '/' subName];
            childPath = [varBlk '/' fallbackChoice];
            if getSimulinkBlockHandle(varBlk) == -1
                return;
            end
            try
                choice = strtrim(get_param(varBlk, 'LabelModeActiveChoice'));
                if isempty(choice)
                    choice = strtrim(get_param(varBlk, 'ActiveVariant'));
                end
                if ~isempty(choice)
                    cand = [varBlk '/' choice];
                    if getSimulinkBlockHandle(cand) ~= -1
                        childPath = cand;
                    end
                end
            catch
            end
        end

        function hit = findChildByName(rootBlk, blockName, fallbackPath)
            %FINDCHILDBYNAME Locate a descendant block by Name (handles newlines in block names).
            hit = fallbackPath;
            if getSimulinkBlockHandle(fallbackPath) ~= -1
                return;
            end
            if getSimulinkBlockHandle(rootBlk) == -1
                return;
            end
            try
                pat = regexprep(blockName, '\s+', '\\s+');
                opts = Simulink.FindOptions('LookUnderMasks', 'all', 'FollowLinks', true, 'RegExp', true);
                blks = Simulink.findBlocks(rootBlk, 'Name', ['^' pat '$'], opts);
                if ~isempty(blks)
                    hit = getfullname(blks(1));
                end
            catch
            end
        end

        function ov = toBpMap(runParams, baseDefaults, batchCtrlEnable)
            ov = struct('bp_batchCtrlEnable', double(logical(batchCtrlEnable)));
            if isempty(runParams) || ~isstruct(runParams)
                return;
            end
            direct = { ...
                'mass','inertia','cgPos','copPos','aeroCL','aeroCD','airDensity', ...
                'springK_F','springK_R','springPreload_F','springPreload_R', ...
                'arbK_F','arbK_R','brakeMaxBar_F','brakeMaxBar_R','vGain'};
            for k = 1:numel(direct)
                fn = direct{k};
                if isfield(runParams, fn)
                    ov.(['bp_' fn]) = double(runParams.(fn));
                end
            end
            if isfield(runParams, 'camber_F') || isfield(runParams, 'toe_F')
                tF = baseDefaults.bp_alignL1(1);
                cF = -baseDefaults.bp_alignL1(2);
                if isfield(runParams, 'toe_F'),    tF = double(runParams.toe_F);    end
                if isfield(runParams, 'camber_F'), cF = double(runParams.camber_F); end
                ov.bp_alignL1 = [ tF, -cF, 0];
                ov.bp_alignR1 = [-tF,  cF, 0];
            end
            if isfield(runParams, 'camber_R') || isfield(runParams, 'toe_R')
                tR = baseDefaults.bp_alignL2(1);
                cR = -baseDefaults.bp_alignL2(2);
                if isfield(runParams, 'toe_R'),    tR = double(runParams.toe_R);    end
                if isfield(runParams, 'camber_R'), cR = double(runParams.camber_R); end
                ov.bp_alignL2 = [ tR, -cR, 0];
                ov.bp_alignR2 = [-tR,  cR, 0];
            end
            if isfield(runParams, 'muScale')
                m = batch_sim.Params.normalizeMu(runParams.muScale);
                ov.bp_muFL = m(1); ov.bp_muFR = m(2); ov.bp_muRL = m(3); ov.bp_muRR = m(4);
            end
            if isfield(runParams, 'windForceN') || isfield(runParams, 'windDelay') || isfield(runParams, 'windDuration')
                [wF, wD, wT] = batch_sim.Params.resolveWind(runParams);
                ov.bp_windForceN   = wF;
                ov.bp_windDelay    = wD;
                ov.bp_windDuration = wT;
            end
            if isfield(runParams, 'finalLap')
                [fLap, tLap] = batch_sim.Params.resolveFinalLap(runParams.finalLap);
                ov.bp_finalLap     = fLap;
                ov.bp_timeLapFinal = tLap;
            elseif isfield(baseDefaults, 'bp_finalLap')
                % Leave target baseline untouched
            end
        end

        function [wF, wD, wT] = resolveWind(p)
            wF = [0, 0, 0];
            if isfield(p, 'windForceN'), wF = double(p.windForceN(:)'); end
            hasWind = any(abs(wF) > 0);
            if isfield(p, 'windDelay')
                wD = double(p.windDelay);
            elseif hasWind
                wD = 0.0;
            else
                wD = 30000.0;
            end
            if isfield(p, 'windDuration')
                wT = double(p.windDuration);
            elseif hasWind
                wT = 10000.0;
            else
                wT = 2.0;
            end
        end

        function [fLap, tLap] = resolveFinalLap(rawVal)
            v = round(double(rawVal));
            if v <= 0
                fLap = 9999.0;
                tLap = 1e6;
            else
                fLap = v;
                tLap = 5.0;
            end
        end
    end
end

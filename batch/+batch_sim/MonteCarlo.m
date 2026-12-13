classdef MonteCarlo
%BATCH_SIM.MONTECARLO Constrained Maximin Latin Hypercube Monte Carlo generator.
%
%   info = batch_sim.MonteCarlo.generate('CRG Balkans', 'nSamples', 200, 'outputMode', 'metrics')
%   res  = sm_car_batch(info.configPath)
%
%   Samples across all 3 runtime-tunable parameter groups (zero rebuilds):
%     1. 'chassis'    : mass, cgPos, copPos, aeroCL, aeroCD, brakeMaxBar_F/R
%     2. 'suspension' : springK_F/R, springPreload_F/R, arbK_F/R, camber_F/R, toe_F/R
%     3. 'env'        : muScale, airDensity, windForceN, vGain
%
%   Outputs a v2 JSON config and an ML-ready design.csv with derived physics features.

    methods (Static)
        function info = generate(maneuver, varargin)
            %GENERATE Build constrained Maximin LHS v2 config JSON and design.csv.
            if nargin < 1 || isempty(maneuver)
                maneuver = 'CRG Balkans';
            end
            maneuver = strtrim(char(maneuver));
            opts = batch_sim.MonteCarlo.parseOptions(maneuver, varargin{:});

            prevRng = rng(opts.seed, 'twister');
            cRng    = onCleanup(@() rng(prevRng));

            base    = batch_sim.MonteCarlo.defaultBaseline();
            specMap = batch_sim.MonteCarlo.specsBoundsMap();
            nTotal  = opts.nSamples;
            nLhs    = nTotal - double(opts.includeBaseline);

            samples = batch_sim.MonteCarlo.sampleConstrainedLhs(nLhs, base, opts.groups, opts.ranges, specMap);

            % Build run list and design rows
            cfg = batch_sim.Config.new(maneuver, ...
                'outputDir',       opts.outputDir, ...
                'workers',         opts.workers, ...
                'mode',            opts.mode, ...
                'rebuild',         opts.rebuild, ...
                'resume',          opts.resume, ...
                'outputMode',      opts.outputMode, ...
                'signals',         opts.signals, ...
                'zipOutput',       opts.zipOutput, ...
                'continueOnError', opts.continueOnError, ...
                'stallTimeoutS',   opts.stallTimeoutS, ...
                'runTimeoutS',     opts.runTimeoutS, ...
                'stopTime',        opts.stopTime, ...
                'params',          opts.defaultParams);

            rows   = cell(nTotal, 1);
            tagFmt = sprintf('mc%%0%dd_%%s', max(2, numel(num2str(nTotal))));
            rIdx   = 1;
            if opts.includeBaseline
                pBase = batch_sim.MonteCarlo.extractGroupParams(base, opts.groups);
                tag   = sprintf(tagFmt, rIdx, 'baseline');
                cfg   = batch_sim.Config.addRun(cfg, tag, pBase);
                rows{rIdx} = batch_sim.MonteCarlo.makeDesignRow(rIdx, tag, true, base, base);
                rIdx = rIdx + 1;
            end
            for k = 1:nLhs
                sp   = samples{k};
                pRun = batch_sim.MonteCarlo.extractGroupParams(sp, opts.groups);
                tag  = sprintf(tagFmt, rIdx, batch_sim.MonteCarlo.classifyTag(sp, base, opts.groups));
                cfg  = batch_sim.Config.addRun(cfg, tag, pRun);
                rows{rIdx} = batch_sim.MonteCarlo.makeDesignRow(rIdx, tag, false, sp, base);
                rIdx = rIdx + 1;
            end

            % Validate generated config against v2 Config + Params rules
            cfgValid = batch_sim.Config.load(cfg);

            % Determine output file paths
            if ~isempty(opts.outPrefix)
                configPath = [opts.outPrefix '_config.json'];
                designPath = [opts.outPrefix '_design.csv'];
            else
                configPath = fullfile(cfgValid.outputDir, 'mc_config.json');
                designPath = fullfile(cfgValid.outputDir, 'design.csv');
            end
            for pDir = {fileparts(configPath), fileparts(designPath)}
                if ~isempty(pDir{1}) && ~isfolder(pDir{1}), mkdir(pDir{1}); end
            end

            cfgSave = cfg;
            cfgSave.outputDir = cfgValid.outputDir;
            batch_sim.Config.save(cfgSave, configPath);

            designTable = batch_sim.MonteCarlo.buildDesignTable(rows);
            writetable(designTable, designPath);

            info = struct( ...
                'configPath',  configPath, ...
                'designPath',  designPath, ...
                'outputDir',   cfgValid.outputDir, ...
                'config',      cfgValid, ...
                'designTable', designTable);
        end

        function base = defaultBaseline()
            %DEFAULTBASELINE Return Achilles FSAE runtime baseline (reads base Vehicle if loaded).
            base = struct( ...
                'mass',            255.07, ...
                'cgPos',           [-0.8232, 0.0, 0.3583], ...
                'copPos',          [-0.7070, 0.0, 0.6280], ...
                'aeroCL',          -2.48, ...
                'aeroCD',          1.08, ...
                'airDensity',      1.225, ...
                'springK_F',       78807.07, ...
                'springK_R',       56916.22, ...
                'springPreload_F', 0.008, ...
                'springPreload_R', 0.015, ...
                'arbK_F',          4.5626, ...
                'arbK_R',          3.9580, ...
                'camber_F',        -1.0, ...
                'camber_R',        -0.4, ...
                'toe_F',           -0.3, ...
                'toe_R',           0.1, ...
                'brakeMaxBar_F',   60.0, ...
                'brakeMaxBar_R',   60.0, ...
                'muScale',         1.0, ...
                'windForceN',      [0.0, 0.0, 0.0], ...
                'vGain',           0.90);

            if evalin('base', 'exist(''Vehicle'', ''var'')')
                try
                    V = evalin('base', 'Vehicle');
                    base.mass            = double(V.Chassis.Body.m.Value);
                    base.cgPos           = double(V.Chassis.Body.sCG.Value(:)');
                    base.copPos          = double(V.Chassis.Aero.sPressureCentre.Value(:)');
                    base.aeroCL          = double(V.Chassis.Aero.CL.Value);
                    base.aeroCD          = double(V.Chassis.Aero.CD.Value);
                    base.airDensity      = double(V.Chassis.Aero.rho_air.Value);
                    base.springK_F       = double(V.Chassis.Spring.Axle1.K.Value);
                    base.springK_R       = double(V.Chassis.Spring.Axle2.K.Value);
                    base.springPreload_F = double(V.Chassis.Spring.Axle1.xPreload.Value);
                    base.springPreload_R = double(V.Chassis.Spring.Axle2.xPreload.Value);
                    base.arbK_F          = double(V.Chassis.SuspA1.AntiRollBar.k.Value);
                    base.arbK_R          = double(V.Chassis.SuspA2.AntiRollBar.k.Value);
                    base.camber_F        = double(V.Chassis.SuspA1.Linkage.Upright.aCamber.Value);
                    base.camber_R        = double(V.Chassis.SuspA2.Linkage.Upright.aCamber.Value);
                    base.toe_F           = double(V.Chassis.SuspA1.Linkage.Upright.aToe.Value);
                    base.toe_R           = double(V.Chassis.SuspA2.Linkage.Upright.aToe.Value);
                    base.brakeMaxBar_F   = double(V.Brakes.Axle1.Caliper.pMax.Value);
                    base.brakeMaxBar_R   = double(V.Brakes.Axle2.Caliper.pMax.Value);
                catch
                end
            end
        end
    end

    methods (Static, Access = private)
        function opts = parseOptions(maneuver, varargin)
            if isscalar(varargin) && isstruct(varargin{1})
                s = varargin{1};
                fns = fieldnames(s);
                nv = cell(1, 2 * numel(fns));
                for k = 1:numel(fns)
                    nv{2*k - 1} = fns{k};
                    nv{2*k}     = s.(fns{k});
                end
                varargin = nv;
            elseif mod(numel(varargin), 2) ~= 0
                error('batch_sim:InvalidArgs', 'MonteCarlo.generate requires Name-Value pairs or a struct.');
            end

            opts = struct( ...
                'nSamples',        20, ...
                'seed',            42, ...
                'includeBaseline', true, ...
                'groups',          {{'chassis', 'suspension', 'env'}}, ...
                'ranges',          struct(), ...
                'outPrefix',       '', ...
                'outputDir',       '', ...
                'workers',         batch_sim.Config.defaultWorkers(), ...
                'mode',            'compiled', ...
                'rebuild',         false, ...
                'resume',          false, ...
                'outputMode',      'metrics', ...
                'signals',         {{}}, ...
                'zipOutput',       false, ...
                'continueOnError', true, ...
                'stallTimeoutS',   300, ...
                'runTimeoutS',     0, ...
                'stopTime',        [], ...
                'finalLap',        [], ...
                'params',          struct());

            allowed = fieldnames(opts);
            for k = 1:2:numel(varargin)
                nm = char(varargin{k});
                if ~any(strcmp(allowed, nm))
                    error('batch_sim:UnknownOption', 'Unknown MonteCarlo option "%s".', nm);
                end
                opts.(nm) = varargin{k+1};
            end

            opts.nSamples        = max(1, round(double(opts.nSamples)));
            opts.seed            = round(double(opts.seed));
            opts.includeBaseline = logical(opts.includeBaseline);
            opts.groups          = batch_sim.MonteCarlo.normalizeGroups(opts.groups);
            if ~isstruct(opts.ranges), opts.ranges = struct(); end
            opts.outPrefix       = strtrim(char(string(opts.outPrefix)));
            opts.outputDir       = strtrim(char(string(opts.outputDir)));

            opts.defaultParams = opts.params;
            if ~isstruct(opts.defaultParams), opts.defaultParams = struct(); end
            if ~isempty(opts.finalLap)
                opts.defaultParams.finalLap = double(opts.finalLap);
            end

            if isempty(opts.outputDir)
                ts = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
                opts.outputDir = fullfile('work', 'runs', sprintf('%s_mc_%s_%dr', ...
                    ts, batch_sim.Config.slug(maneuver, 'batch'), opts.nSamples));
            end
        end

        function grp = normalizeGroups(raw)
            valid = {'chassis', 'suspension', 'env'};
            if ischar(raw) || (isstring(raw) && isscalar(raw))
                s = lower(strtrim(char(raw)));
                if strcmp(s, 'all')
                    grp = valid;
                    return;
                end
                raw = {s};
            elseif isstring(raw)
                raw = cellstr(raw(:)');
            end
            if ~iscell(raw) || isempty(raw)
                error('batch_sim:InvalidGroups', 'groups must be ''all'' or a subset of {''chassis'',''suspension'',''env''}.');
            end
            grp = {};
            for k = 1:numel(raw)
                g = lower(strtrim(char(string(raw{k}))));
                if strcmp(g, 'all')
                    grp = valid;
                    return;
                end
                if ~any(strcmp(valid, g))
                    error('batch_sim:InvalidGroups', 'Unknown parameter group "%s".', g);
                end
                if ~any(strcmp(grp, g)), grp{end+1} = g; end %#ok<AGROW>
            end
        end

        function specMap = specsBoundsMap()
            tbl = batch_sim.Params.specs();
            specMap = struct();
            for i = 1:size(tbl, 1)
                specMap.(tbl{i, 1}) = [double(tbl{i, 3}), double(tbl{i, 4})];
            end
        end

        function samples = sampleConstrainedLhs(nLhs, base, groups, ranges, specMap)
            if nLhs <= 0
                samples = {};
                return;
            end
            nDim  = 23;
            nPool = max(300, 50 * nLhs);
            U     = batch_sim.MonteCarlo.latinHypercube(nPool, nDim);

            cands = cell(nPool, 1);
            candU = zeros(nPool, nDim);
            nOk   = 0;
            for i = 1:nPool
                u  = U(i, :);
                sp = batch_sim.MonteCarlo.decodeSample(u, base, groups, ranges, specMap);
                if batch_sim.MonteCarlo.isFeasible(sp, base, groups)
                    nOk = nOk + 1;
                    cands{nOk}     = sp;
                    candU(nOk, :)  = u;
                end
            end
            if nOk < nLhs
                error('batch_sim:InsufficientFeasibleSamples', ...
                    'Only %d feasible setups found out of %d LHS candidates (need %d).', nOk, nPool, nLhs);
            end
            cands = cands(1:nOk);
            candU = candU(1:nOk, :);

            % Greedy Maximin subset selection across multiple starts
            bestMin = -1;
            bestSel = 1:nLhs;
            nTrials = min(40, nOk);
            for t = 1:nTrials
                sel    = zeros(1, nLhs);
                sel(1) = t;
                dMin   = inf(nOk, 1);
                for s = 2:nLhs
                    diffM = candU - candU(sel(s-1), :);
                    dMin  = min(dMin, sqrt(sum(diffM .^ 2, 2)));
                    dMin(sel(1:(s-1))) = -1;
                    [~, sel(s)] = max(dMin);
                end
                pairMin = batch_sim.MonteCarlo.minPairwiseDist(candU(sel, :));
                if pairMin > bestMin
                    bestMin = pairMin;
                    bestSel = sel;
                end
            end
            samples = cands(bestSel);
        end

        function U = latinHypercube(n, d)
            U = zeros(n, d);
            for j = 1:d
                U(:, j) = (randperm(n)' - rand(n, 1)) / n;
            end
        end

        function dMin = minPairwiseDist(X)
            m = size(X, 1);
            if m < 2, dMin = inf; return; end
            dMin = inf;
            for a = 1:(m - 1)
                diffM = X((a+1):m, :) - X(a, :);
                dMin  = min(dMin, min(sqrt(sum(diffM .^ 2, 2))));
            end
        end

        function sp = decodeSample(u, base, groups, ranges, specMap)
            sp = base;
            lerp  = @(x, lo, hi) lo + x * (hi - lo);
            clamp = @(nm, v) min(specMap.(nm)(2), max(specMap.(nm)(1), v));
            ovRng = @(nm, defLo, defHi) batch_sim.MonteCarlo.resolveRange(ranges, nm, defLo, defHi);

            if any(strcmp(groups, 'chassis'))
                [lo, hi] = ovRng('mass', base.mass * 0.92, base.mass * 1.18);
                sp.mass  = round(clamp('mass', lerp(u(1), lo, hi)), 2);

                dxCg = lerp(u(2), -0.04,  0.04);
                dzCg = lerp(u(3), -0.025, 0.030);
                sp.cgPos = round(clamp('cgPos', base.cgPos + [dxCg, 0, dzCg]), 4);

                dxCop = lerp(u(4), -0.08, 0.08);
                sp.copPos = round(clamp('copPos', base.copPos + [dxCop, 0, 0]), 4);

                [clLo, clHi] = ovRng('aeroCL', -2.95, -1.85);
                clVal = clamp('aeroCL', lerp(u(5), clLo, clHi));
                cdJit = lerp(u(6), 0.95, 1.05);
                cdVal = (0.55 + 0.08617 * (clVal ^ 2)) * cdJit;
                if isfield(ranges, 'aeroCD')
                    [cdLo, cdHi] = ovRng('aeroCD', 0.6, 1.8);
                    cdVal = lerp(u(6), cdLo, cdHi);
                end
                sp.aeroCL = round(clVal, 4);
                sp.aeroCD = round(clamp('aeroCD', cdVal), 4);

                brkBias = lerp(u(7), 0.52, 0.65);
                brkCap  = lerp(u(8), 0.90, 1.12);
                brkTot  = (base.brakeMaxBar_F + base.brakeMaxBar_R) * brkCap;
                sp.brakeMaxBar_F = round(clamp('brakeMaxBar_F', brkTot * brkBias), 2);
                sp.brakeMaxBar_R = round(clamp('brakeMaxBar_R', brkTot * (1 - brkBias)), 2);
            end

            if any(strcmp(groups, 'suspension'))
                sK     = lerp(u(9),  0.78, 1.28);
                rK     = lerp(u(10), 0.88, 1.14);
                dpMean = lerp(u(11), -0.004, 0.004);
                dpRake = lerp(u(12), -0.003, 0.003);
                sArb   = lerp(u(13), 0.55, 1.75);
                arbShF = lerp(u(14), 0.44, 0.62);

                sp.springK_F = round(clamp('springK_F', min(105000, max(55000, base.springK_F * sK * sqrt(rK)))), 2);
                sp.springK_R = round(clamp('springK_R', min(80000,  max(42000, base.springK_R * sK / sqrt(rK)))), 2);
                sp.springPreload_F = round(clamp('springPreload_F', min(0.014, max(0.003, base.springPreload_F + dpMean + 0.5*dpRake))), 5);
                sp.springPreload_R = round(clamp('springPreload_R', min(0.021, max(0.010, base.springPreload_R + dpMean - 0.5*dpRake))), 5);

                arbTot    = (base.arbK_F + base.arbK_R) * sArb;
                sp.arbK_F = round(clamp('arbK_F', min(8.5, max(2.0, arbTot * arbShF))), 4);
                sp.arbK_R = round(clamp('arbK_R', min(7.5, max(1.8, arbTot * (1 - arbShF)))), 4);

                [cFLo, cFHi] = ovRng('camber_F', -3.0, -0.5);
                [cRLo, cRHi] = ovRng('camber_R', -2.5, -0.2);
                [tFLo, tFHi] = ovRng('toe_F',    -0.8,  0.4);
                [tRLo, tRHi] = ovRng('toe_R',    -0.2,  0.6);
                sp.camber_F = round(clamp('camber_F', lerp(u(15), cFLo, cFHi)), 3);
                sp.camber_R = round(clamp('camber_R', lerp(u(16), cRLo, cRHi)), 3);
                sp.toe_F    = round(clamp('toe_F',    lerp(u(17), tFLo, tFHi)), 3);
                sp.toe_R    = round(clamp('toe_R',    lerp(u(18), tRLo, tRHi)), 3);
            end

            if any(strcmp(groups, 'env'))
                [muLo, muHi]   = ovRng('muScale',    0.65, 1.10);
                [rhoLo, rhoHi] = ovRng('airDensity', 1.08, 1.26);
                [vgLo, vgHi]   = ovRng('vGain',      0.78, 0.96);

                sp.muScale    = round(clamp('muScale',    lerp(u(19), muLo,  muHi)),  4);
                sp.airDensity = round(clamp('airDensity', lerp(u(20), rhoLo, rhoHi)), 4);
                wMag = lerp(u(21), 0.0, 75.0);
                wAz  = lerp(u(22), 0.0, 360.0);
                sp.windForceN = round(clamp('windForceN', [wMag * cosd(wAz), wMag * sind(wAz), 0.0]), 2);
                sp.vGain      = round(clamp('vGain',      lerp(u(23), vgLo, vgHi)), 4);
            end
        end

        function [lo, hi] = resolveRange(ranges, name, defLo, defHi)
            if isfield(ranges, name) && isnumeric(ranges.(name)) && numel(ranges.(name)) == 2
                r  = sort(double(ranges.(name)(:)'));
                lo = r(1);
                hi = r(2);
            else
                lo = defLo;
                hi = defHi;
            end
        end

        function ok = isFeasible(sp, base, groups)
            m = batch_sim.MonteCarlo.derivedMetrics(sp, base);
            ok = true;
            if any(strcmp(groups, 'suspension'))
                if m.frontRollShare < 0.46 || m.frontRollShare > 0.64 || ...
                        m.arbRatio_FR < 0.60 || m.arbRatio_FR > 1.80 || ...
                        m.estBumpMarginF_mm < 8.0 || m.estBumpMarginR_mm < 8.0
                    ok = false;
                    return;
                end
            end
            if any(strcmp(groups, 'chassis'))
                if m.brakeBias_F < 0.52 || m.brakeBias_F > 0.66 || ...
                        sp.brakeMaxBar_F > 95 || sp.brakeMaxBar_R < 30
                    ok = false;
                    return;
                end
            end
            if any(strcmp(groups, 'env'))
                if sp.muScale < 0.72 && sp.vGain > 0.92
                    ok = false;
                    return;
                end
                if abs(sp.aeroCL) < 2.05 && abs(sp.windForceN(2)) > 50 && sp.vGain > 0.92
                    ok = false;
                    return;
                end
            end
        end

        function m = derivedMetrics(sp, base)
            spShF = sp.springK_F / (sp.springK_F + sp.springK_R);
            arShF = sp.arbK_F / (sp.arbK_F + sp.arbK_R);
            m = struct();
            m.springRatio_FR = sp.springK_F / sp.springK_R;
            m.arbRatio_FR    = sp.arbK_F / sp.arbK_R;
            m.frontRollShare = 0.55 * spShF + 0.45 * arShF;
            m.L_over_D       = abs(sp.aeroCL) / max(sp.aeroCD, 1e-6);
            m.brakeBias_F    = sp.brakeMaxBar_F / (sp.brakeMaxBar_F + sp.brakeMaxBar_R);
            m.windMag_N      = hypot(sp.windForceN(1), sp.windForceN(2));
            if m.windMag_N > 1e-6
                m.windAz_deg = mod(atan2d(sp.windForceN(2), sp.windForceN(1)), 360);
            else
                m.windAz_deg = 0;
            end
            fAero   = 0.5 * sp.airDensity * 1.2 * abs(sp.aeroCL) * (21.0 ^ 2);
            dzAeroF = (0.551 * fAero) / (2 * sp.springK_F);
            dzAeroR = (0.449 * fAero) / (2 * sp.springK_R);
            dPreF   = max(0, base.springPreload_F - sp.springPreload_F);
            dPreR   = max(0, base.springPreload_R - sp.springPreload_R);
            m.estBumpMarginF_mm = (0.028 - dzAeroF - dPreF) * 1000;
            m.estBumpMarginR_mm = (0.028 - dzAeroR - dPreR) * 1000;
        end

        function p = extractGroupParams(sp, groups)
            p = struct();
            grpFields = struct( ...
                'chassis',    {{'mass','cgPos','copPos','aeroCL','aeroCD','brakeMaxBar_F','brakeMaxBar_R'}}, ...
                'suspension', {{'springK_F','springK_R','springPreload_F','springPreload_R', ...
                                'arbK_F','arbK_R','camber_F','camber_R','toe_F','toe_R'}}, ...
                'env',        {{'muScale','airDensity','windForceN','vGain'}});
            for g = 1:numel(groups)
                fns = grpFields.(groups{g});
                for k = 1:numel(fns)
                    p.(fns{k}) = sp.(fns{k});
                end
            end
        end

        function lbl = classifyTag(sp, base, groups)
            parts = {};
            if any(strcmp(groups, 'suspension'))
                tot = sp.springK_F + sp.springK_R;
                bTot = base.springK_F + base.springK_R;
                if tot >= 1.12 * bTot, parts{end+1} = 'stiff';
                elseif tot <= 0.88 * bTot, parts{end+1} = 'soft';
                else, parts{end+1} = 'med';
                end
            end
            if any(strcmp(groups, 'chassis'))
                if abs(sp.aeroCL) >= 2.65, parts{end+1} = 'hiDF';
                elseif abs(sp.aeroCL) <= 2.15, parts{end+1} = 'loDF';
                else, parts{end+1} = 'midDF';
                end
            end
            if any(strcmp(groups, 'env'))
                if sp.muScale <= 0.80, parts{end+1} = 'wet';
                elseif sp.muScale >= 1.02, parts{end+1} = 'hiMu';
                else, parts{end+1} = 'dry';
                end
            end
            if isempty(parts), lbl = 'sample'; else, lbl = strjoin(parts, '_'); end
        end

        function row = makeDesignRow(idx, tag, isBase, sp, base)
            m = batch_sim.MonteCarlo.derivedMetrics(sp, base);
            row = struct( ...
                'runIndex',          idx, ...
                'tag',               string(tag), ...
                'isBaseline',        logical(isBase), ...
                'mass',              sp.mass, ...
                'cgPos_x',           sp.cgPos(1), ...
                'cgPos_y',           sp.cgPos(2), ...
                'cgPos_z',           sp.cgPos(3), ...
                'copPos_x',          sp.copPos(1), ...
                'copPos_y',          sp.copPos(2), ...
                'copPos_z',          sp.copPos(3), ...
                'aeroCL',            sp.aeroCL, ...
                'aeroCD',            sp.aeroCD, ...
                'airDensity',        sp.airDensity, ...
                'springK_F',         sp.springK_F, ...
                'springK_R',         sp.springK_R, ...
                'springPreload_F',   sp.springPreload_F, ...
                'springPreload_R',   sp.springPreload_R, ...
                'arbK_F',            sp.arbK_F, ...
                'arbK_R',            sp.arbK_R, ...
                'camber_F',          sp.camber_F, ...
                'camber_R',          sp.camber_R, ...
                'toe_F',             sp.toe_F, ...
                'toe_R',             sp.toe_R, ...
                'brakeMaxBar_F',     sp.brakeMaxBar_F, ...
                'brakeMaxBar_R',     sp.brakeMaxBar_R, ...
                'muScale',           sp.muScale, ...
                'windForceN_x',      sp.windForceN(1), ...
                'windForceN_y',      sp.windForceN(2), ...
                'windForceN_z',      sp.windForceN(3), ...
                'vGain',             sp.vGain, ...
                'frontRollShare',    round(m.frontRollShare, 4), ...
                'springRatio_FR',    round(m.springRatio_FR, 4), ...
                'arbRatio_FR',       round(m.arbRatio_FR, 4), ...
                'L_over_D',          round(m.L_over_D, 4), ...
                'brakeBias_F',       round(m.brakeBias_F, 4), ...
                'windMag_N',         round(m.windMag_N, 2), ...
                'windAz_deg',        round(m.windAz_deg, 1), ...
                'estBumpMarginF_mm', round(m.estBumpMarginF_mm, 2), ...
                'estBumpMarginR_mm', round(m.estBumpMarginR_mm, 2));
        end

        function tbl = buildDesignTable(rows)
            tbl = struct2table([rows{:}], 'AsArray', true);
        end
    end
end

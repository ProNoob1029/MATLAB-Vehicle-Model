classdef MonteCarlo
%BATCH_SIM.MONTECARLO Constrained Latin Hypercube Monte Carlo batch generators.
%
%   Usage:
%     info = batch_sim.MonteCarlo.generateBalkans()
%     info = batch_sim.MonteCarlo.generateBalkans(opts)
%
%   Generates space-filling, physically constrained Monte Carlo batch configs
%   varying runtime-tunable (zero-rebuild Rapid Accelerator) setup and
%   track/environment parameters around CRG Balkans, while filtering out
%   atrocious / undriveable combinations.

    methods (Static)
        function info = generateBalkans(opts)
            %GENERATEBALKANS Constrained Maximin LHS Monte Carlo generator for CRG Balkans.
            %   Varies all 13 runtime-tunable setupParams:
            %     - Suspension springs:  springK_F, springK_R, springPreload_F, springPreload_R
            %     - Anti-roll bars:      arbK_F, arbK_R
            %     - Aerodynamics:        aeroCL, aeroCD (coupled polar + efficiency jitter)
            %     - Brakes:              brakeMaxBar_F, brakeMaxBar_R (front bias >= 52%)
            %     - Environment / Track: airDensity, windForceN ([Fx Fy 0]), vGain (driver pace)
            %
            %   Outputs:
            %     <outPrefix>_config.json  - Ready for sm_car_batch_sim() or run_batch_headless.bat
            %     <outPrefix>_design.csv   - ML feature matrix (inputs + derived physics metrics)

            if nargin < 1 || isempty(opts)
                opts = struct();
            end

            projectRoot = fileparts(fileparts(mfilename('fullpath')));
            cfg = batch_sim.MonteCarlo.mergeDefaults(opts, projectRoot);

            rng(cfg.seed, 'twister');

            % Exact Achilles_DWishbone + CRG_Balkans_F baseline anchor
            base = struct( ...
                'springK_F',       78807.07, ...
                'springK_R',       56916.22, ...
                'springPreload_F', 0.008, ...
                'springPreload_R', 0.015, ...
                'arbK_F',          4.5626, ...
                'arbK_R',          3.9580, ...
                'aeroCL',          -2.48, ...
                'aeroCD',          1.08, ...
                'airDensity',      1.225, ...
                'brakeMaxBar_F',   60.0, ...
                'brakeMaxBar_R',   60.0, ...
                'windForceN',      [0, 0, 0], ...
                'vGain',           0.90);

            nTotal   = max(1, round(double(cfg.nRuns)));
            nSamples = nTotal - double(cfg.includeBaseline);

            samples = batch_sim.MonteCarlo.generateConstrainedLhs(nSamples, base);

            allRows = cell(nTotal, 1);
            idx = 1;
            if cfg.includeBaseline
                allRows{idx} = batch_sim.MonteCarlo.makeRowRecord(1, 'mc01_baseline', base, true);
                idx = idx + 1;
            end
            for k = 1:nSamples
                tag = sprintf('mc%02d_%s', idx, batch_sim.MonteCarlo.classifySampleLabel(samples{k}, base));
                allRows{idx} = batch_sim.MonteCarlo.makeRowRecord(idx, tag, samples{k}, false);
                idx = idx + 1;
            end

            runsCell = cell(nTotal, 1);
            for i = 1:nTotal
                row = allRows{i};
                r = struct();
                r.maneuver = 'CRG Balkans';
                r.tag      = row.tag;
                if ~isempty(cfg.controllerMode)
                    r.controllerMode = char(cfg.controllerMode);
                end
                if ~isempty(cfg.stopTime)
                    r.stopTime = double(cfg.stopTime);
                end
                if ~row.isBaseline
                    r.setupParams = struct( ...
                        'springK_F',       round(row.springK_F, 2), ...
                        'springK_R',       round(row.springK_R, 2), ...
                        'springPreload_F', round(row.springPreload_F, 5), ...
                        'springPreload_R', round(row.springPreload_R, 5), ...
                        'arbK_F',          round(row.arbK_F, 4), ...
                        'arbK_R',          round(row.arbK_R, 4), ...
                        'aeroCL',          round(row.aeroCL, 4), ...
                        'aeroCD',          round(row.aeroCD, 4), ...
                        'airDensity',      round(row.airDensity, 4), ...
                        'brakeMaxBar_F',   round(row.brakeMaxBar_F, 2), ...
                        'brakeMaxBar_R',   round(row.brakeMaxBar_R, 2), ...
                        'windForceN',      round(row.windForceN, 2), ...
                        'vGain',           round(row.vGain, 4));
                end
                runsCell{i} = r;
            end

            batchCfg = struct();
            batchCfg.simulationMode        = char(cfg.simulationMode);
            batchCfg.numWorkers            = round(double(cfg.numWorkers));
            batchCfg.createZip             = logical(cfg.createZip);
            batchCfg.useFastRestart        = true;
            batchCfg.enableBatchLog        = true;
            batchCfg.persistentWorkerCache = true;
            batchCfg.continueOnError       = true;
            if ~isempty(cfg.outputDir)
                batchCfg.outputDir = char(cfg.outputDir);
            end
            if ~isempty(cfg.logBuses)
                batchCfg.logBuses = cfg.logBuses;
            end
            batchCfg.runs = runsCell;

            outDir = fileparts(cfg.outPrefix);
            if ~isempty(outDir) && exist(outDir, 'dir') ~= 7
                mkdir(outDir);
            end

            configPath = [char(cfg.outPrefix) '_config.json'];
            designPath = [char(cfg.outPrefix) '_design.csv'];

            batch_sim.Util.writeJsonSafe(configPath, batchCfg);
            designTable = batch_sim.MonteCarlo.buildDesignTable(allRows);
            writetable(designTable, designPath);

            fprintf('[mc_balkans] Generated %d runs (%dw, %s, ctrl=%s, seed=%d)\n', ...
                nTotal, batchCfg.numWorkers, batchCfg.simulationMode, char(cfg.controllerMode), cfg.seed);
            fprintf('[mc_balkans] Config JSON : %s\n', configPath);
            fprintf('[mc_balkans] Design CSV  : %s\n', designPath);

            info = struct();
            info.configPath  = configPath;
            info.designPath  = designPath;
            info.batchCfg    = batchCfg;
            info.designTable = designTable;
        end
    end

    methods (Static, Access = private)
        function cfg = mergeDefaults(opts, projectRoot)
            cfg = struct( ...
                'nRuns',           6, ...
                'numWorkers',      3, ...
                'simulationMode',  'rapid-accelerator', ...
                'controllerMode',  'FLC_DYC_V3', ...
                'stopTime',        [], ...
                'seed',            42, ...
                'includeBaseline', true, ...
                'outputDir',       '', ...
                'outPrefix',       fullfile(projectRoot, 'work', 'mc_balkans_6r'), ...
                'createZip',       true, ...
                'logBuses',        {{}});
            fns = fieldnames(opts);
            for k = 1:numel(fns)
                fn = fns{k};
                if isfield(cfg, fn)
                    cfg.(fn) = opts.(fn);
                end
            end
        end

        function samples = generateConstrainedLhs(nSamples, base)
            if nSamples <= 0
                samples = {};
                return;
            end

            nDim  = 14;
            nPool = max(200, 40 * nSamples);
            U = batch_sim.MonteCarlo.latinHypercube(nPool, nDim);

            candSamples = {};
            candU       = [];
            for i = 1:nPool
                u  = U(i, :);
                sp = batch_sim.MonteCarlo.decodeLatentSample(u, base);
                if batch_sim.MonteCarlo.isFeasibleSetup(sp, base)
                    candSamples{end+1} = sp; %#ok<AGROW>
                    candU(end+1, :)    = u;  %#ok<AGROW>
                end
            end

            if numel(candSamples) < nSamples
                error('sm_car_batch_sim:InsufficientFeasibleMc', ...
                    'Only %d feasible setups found out of %d candidates (need %d).', ...
                    numel(candSamples), nPool, nSamples);
            end

            bestMinDist = -1;
            bestIdxList = 1:nSamples;
            nTrials = min(60, numel(candSamples));
            for t = 1:nTrials
                sel = zeros(1, nSamples);
                sel(1) = t;
                for s = 2:nSamples
                    dMin = inf(numel(candSamples), 1);
                    for j = 1:(s - 1)
                        diffM = candU - candU(sel(j), :);
                        d = sqrt(sum(diffM .^ 2, 2));
                        dMin = min(dMin, d);
                    end
                    dMin(sel(1:(s-1))) = -1;
                    [~, nextIdx] = max(dMin);
                    sel(s) = nextIdx;
                end
                pairMin = inf;
                for a = 1:nSamples
                    for b = (a+1):nSamples
                        d = norm(candU(sel(a), :) - candU(sel(b), :));
                        if d < pairMin
                            pairMin = d;
                        end
                    end
                end
                if pairMin > bestMinDist
                    bestMinDist = pairMin;
                    bestIdxList = sel;
                end
            end

            samples = candSamples(bestIdxList);
        end

        function U = latinHypercube(n, d)
            U = zeros(n, d);
            for j = 1:d
                perm = randperm(n)';
                U(:, j) = (perm - rand(n, 1)) / n;
            end
        end

        function sp = decodeLatentSample(u, base)
            lerp = @(x, lo, hi) lo + x * (hi - lo);

            sK      = lerp(u(1),  0.78,   1.28);
            rK      = lerp(u(2),  0.88,   1.14);
            dpMean  = lerp(u(3), -0.0045, 0.0045);
            dpRake  = lerp(u(4), -0.0030, 0.0030);
            sArb    = lerp(u(5),  0.55,   1.75);
            arbShF  = lerp(u(6),  0.44,   0.62);
            clVal   = lerp(u(7), -2.95,  -1.85);
            cdJit   = lerp(u(8),  0.95,   1.05);
            brkBias = lerp(u(9),  0.52,   0.65);
            brkCap  = lerp(u(10), 0.92,   1.10);
            rhoVal  = lerp(u(11), 1.08,   1.26);
            wMag    = lerp(u(12), 0.0,   75.0);
            wAz     = lerp(u(13), 0.0,  360.0);
            vGain   = lerp(u(14), 0.83,   0.95);

            kF = min(105000, max(55000, base.springK_F * sK * sqrt(rK)));
            kR = min(80000,  max(42000, base.springK_R * sK / sqrt(rK)));

            pF = min(0.014, max(0.003, base.springPreload_F + dpMean + 0.5 * dpRake));
            pR = min(0.021, max(0.010, base.springPreload_R + dpMean - 0.5 * dpRake));

            arbTot = (base.arbK_F + base.arbK_R) * sArb;
            arbF   = min(8.5, max(2.0, arbTot * arbShF));
            arbR   = min(7.5, max(1.8, arbTot * (1 - arbShF)));

            cdNom = 0.55 + 0.08617 * (clVal ^ 2);
            cdVal = cdNom * cdJit;

            brkTot = (base.brakeMaxBar_F + base.brakeMaxBar_R) * brkCap;
            brkF   = brkTot * brkBias;
            brkR   = brkTot * (1 - brkBias);

            wVec = [wMag * cosd(wAz), wMag * sind(wAz), 0.0];

            sp = struct( ...
                'springK_F',       kF, ...
                'springK_R',       kR, ...
                'springPreload_F', pF, ...
                'springPreload_R', pR, ...
                'arbK_F',          arbF, ...
                'arbK_R',          arbR, ...
                'aeroCL',          clVal, ...
                'aeroCD',          cdVal, ...
                'airDensity',      rhoVal, ...
                'brakeMaxBar_F',   brkF, ...
                'brakeMaxBar_R',   brkR, ...
                'windForceN',      wVec, ...
                'vGain',           vGain);
        end

        function ok = isFeasibleSetup(sp, base)
            m = batch_sim.MonteCarlo.computeDerivedMetrics(sp, base);

            if m.frontRollShare < 0.49 || m.frontRollShare > 0.62
                ok = false;
                return;
            end
            if m.arbRatio_FR < 0.65 || m.arbRatio_FR > 1.75
                ok = false;
                return;
            end
            if m.estBumpMarginF_mm < 10.0 || m.estBumpMarginR_mm < 10.0
                ok = false;
                return;
            end
            if m.brakeBias_F < 0.52 || m.brakeBias_F > 0.66
                ok = false;
                return;
            end
            if sp.brakeMaxBar_F > 90 || sp.brakeMaxBar_R < 35
                ok = false;
                return;
            end
            if abs(sp.aeroCL) < 2.05 && abs(sp.windForceN(2)) > 50 && sp.vGain > 0.92
                ok = false;
                return;
            end

            ok = true;
        end

        function m = computeDerivedMetrics(sp, base)
            springShareF = sp.springK_F / (sp.springK_F + sp.springK_R);
            arbShareF    = sp.arbK_F / (sp.arbK_F + sp.arbK_R);

            m = struct();
            m.springRatio_FR = sp.springK_F / sp.springK_R;
            m.arbRatio_FR    = sp.arbK_F / sp.arbK_R;
            m.frontRollShare = 0.55 * springShareF + 0.45 * arbShareF;
            m.L_over_D       = abs(sp.aeroCL) / sp.aeroCD;
            m.brakeBias_F    = sp.brakeMaxBar_F / (sp.brakeMaxBar_F + sp.brakeMaxBar_R);
            m.windMag_N      = hypot(sp.windForceN(1), sp.windForceN(2));
            if m.windMag_N > 1e-6
                m.windAz_deg = mod(atan2d(sp.windForceN(2), sp.windForceN(1)), 360);
            else
                m.windAz_deg = 0;
            end

            vMax = 21.0;
            fAero = 0.5 * sp.airDensity * 1.2 * abs(sp.aeroCL) * vMax^2;
            dzAeroF = (0.551 * fAero) / (2 * sp.springK_F);
            dzAeroR = (0.449 * fAero) / (2 * sp.springK_R);
            dPreF = max(0, base.springPreload_F - sp.springPreload_F);
            dPreR = max(0, base.springPreload_R - sp.springPreload_R);
            m.estBumpMarginF_mm = (0.028 - dzAeroF - dPreF) * 1000;
            m.estBumpMarginR_mm = (0.028 - dzAeroR - dPreR) * 1000;
        end

        function lbl = classifySampleLabel(sp, base)
            parts = {};
            if sp.springK_F + sp.springK_R >= 1.12 * (base.springK_F + base.springK_R)
                parts{end+1} = 'stiff';
            elseif sp.springK_F + sp.springK_R <= 0.88 * (base.springK_F + base.springK_R)
                parts{end+1} = 'soft';
            else
                parts{end+1} = 'med';
            end
            if abs(sp.aeroCL) >= 2.65
                parts{end+1} = 'hiDF';
            elseif abs(sp.aeroCL) <= 2.20
                parts{end+1} = 'loDF';
            else
                parts{end+1} = 'midDF';
            end
            lbl = strjoin(parts, '_');
        end

        function row = makeRowRecord(idx, tag, sp, isBaseline)
            base = struct('springPreload_F', 0.008, 'springPreload_R', 0.015);
            m = batch_sim.MonteCarlo.computeDerivedMetrics(sp, base);
            row = sp;
            row.index             = idx;
            row.tag               = tag;
            row.isBaseline        = isBaseline;
            row.springRatio_FR    = m.springRatio_FR;
            row.arbRatio_FR       = m.arbRatio_FR;
            row.frontRollShare    = m.frontRollShare;
            row.L_over_D          = m.L_over_D;
            row.brakeBias_F       = m.brakeBias_F;
            row.windMag_N         = m.windMag_N;
            row.windAz_deg        = m.windAz_deg;
            row.estBumpMarginF_mm = m.estBumpMarginF_mm;
            row.estBumpMarginR_mm = m.estBumpMarginR_mm;
        end

        function T = buildDesignTable(rows)
            n = numel(rows);
            index             = zeros(n, 1);
            tag               = cell(n, 1);
            isBaseline        = false(n, 1);
            springK_F         = zeros(n, 1);
            springK_R         = zeros(n, 1);
            springPreload_F   = zeros(n, 1);
            springPreload_R   = zeros(n, 1);
            arbK_F            = zeros(n, 1);
            arbK_R            = zeros(n, 1);
            aeroCL            = zeros(n, 1);
            aeroCD            = zeros(n, 1);
            airDensity        = zeros(n, 1);
            brakeMaxBar_F     = zeros(n, 1);
            brakeMaxBar_R     = zeros(n, 1);
            windFx_N          = zeros(n, 1);
            windFy_N          = zeros(n, 1);
            vGain             = zeros(n, 1);
            springRatio_FR    = zeros(n, 1);
            arbRatio_FR       = zeros(n, 1);
            frontRollShare    = zeros(n, 1);
            L_over_D          = zeros(n, 1);
            brakeBias_F       = zeros(n, 1);
            windMag_N         = zeros(n, 1);
            windAz_deg        = zeros(n, 1);
            estBumpMarginF_mm = zeros(n, 1);
            estBumpMarginR_mm = zeros(n, 1);

            for i = 1:n
                r = rows{i};
                index(i)             = r.index;
                tag{i}               = r.tag;
                isBaseline(i)        = r.isBaseline;
                springK_F(i)         = round(r.springK_F, 2);
                springK_R(i)         = round(r.springK_R, 2);
                springPreload_F(i)   = round(r.springPreload_F, 5);
                springPreload_R(i)   = round(r.springPreload_R, 5);
                arbK_F(i)            = round(r.arbK_F, 4);
                arbK_R(i)            = round(r.arbK_R, 4);
                aeroCL(i)            = round(r.aeroCL, 4);
                aeroCD(i)            = round(r.aeroCD, 4);
                airDensity(i)        = round(r.airDensity, 4);
                brakeMaxBar_F(i)     = round(r.brakeMaxBar_F, 2);
                brakeMaxBar_R(i)     = round(r.brakeMaxBar_R, 2);
                windFx_N(i)          = round(r.windForceN(1), 2);
                windFy_N(i)          = round(r.windForceN(2), 2);
                vGain(i)             = round(r.vGain, 4);
                springRatio_FR(i)    = round(r.springRatio_FR, 3);
                arbRatio_FR(i)       = round(r.arbRatio_FR, 3);
                frontRollShare(i)    = round(r.frontRollShare, 4);
                L_over_D(i)          = round(r.L_over_D, 3);
                brakeBias_F(i)       = round(r.brakeBias_F, 4);
                windMag_N(i)         = round(r.windMag_N, 2);
                windAz_deg(i)        = round(r.windAz_deg, 1);
                estBumpMarginF_mm(i) = round(r.estBumpMarginF_mm, 2);
                estBumpMarginR_mm(i) = round(r.estBumpMarginR_mm, 2);
            end

            T = table(index, tag, isBaseline, ...
                springK_F, springK_R, springPreload_F, springPreload_R, ...
                arbK_F, arbK_R, aeroCL, aeroCD, airDensity, ...
                brakeMaxBar_F, brakeMaxBar_R, windFx_N, windFy_N, vGain, ...
                springRatio_FR, arbRatio_FR, frontRollShare, L_over_D, ...
                brakeBias_F, windMag_N, windAz_deg, estBumpMarginF_mm, estBumpMarginR_mm);
        end
    end
end

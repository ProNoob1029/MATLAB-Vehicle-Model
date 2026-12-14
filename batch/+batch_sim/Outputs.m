classdef Outputs
%BATCH_SIM.OUTPUTS OutBus extraction, scalar KPI metrics, signal filtering,
%   SDI-compatible .mat export, metrics.csv writing, and optional ZIP archiving.

    methods (Static)
        function ds = extractDataset(simOut)
            %EXTRACTDATASET Extract the OutBus SimulationData.Dataset from SimulationOutput.
            if isa(simOut, 'Simulink.SimulationData.Dataset')
                ds = simOut;
                return;
            end
            outNames = who(simOut);
            if any(strcmp(outNames, 'yout'))
                cand = simOut.get('yout');
                if isa(cand, 'Simulink.SimulationData.Dataset') && cand.numElements > 0
                    ds = cand;
                    return;
                end
            end
            if any(strcmp(outNames, 'logsout_sm_car'))
                cand = simOut.get('logsout_sm_car');
                if isa(cand, 'Simulink.SimulationData.Dataset') && cand.numElements > 0
                    ds = cand;
                    return;
                end
            end
            error('batch_sim:MissingOutput', ...
                'SimulationOutput missing non-empty yout/logsout_sm_car (found: %s).', ...
                strjoin(outNames, ', '));
        end

        function [kpi, matFile, matBytes] = processRunOutput(simOut, runSpec, cfg, meta)
            %PROCESSRUNOUTPUT Compute KPIs and optionally write filtered SDI .mat file.
            rawDs = batch_sim.Outputs.extractDataset(simOut);
            kpi   = batch_sim.Outputs.computeMetrics(rawDs, runSpec, meta);
            matFile  = '';
            matBytes = 0;

            if strcmp(cfg.outputMode, 'full')
                dsOut = batch_sim.Outputs.filterDataset(rawDs, cfg.signals);
                baseName = sprintf('%03d_%s__%s.mat', runSpec.index, ...
                    batch_sim.Config.slug(runSpec.maneuver, 'man'), ...
                    batch_sim.Config.slug(runSpec.tag, 'run'));
                matFile = fullfile(cfg.outputDir, baseName);
                batch_sim.Outputs.saveMat(matFile, dsOut);
                d = dir(matFile);
                if ~isempty(d), matBytes = d(1).bytes; end
            end
        end

        function kpi = computeMetrics(ds, runSpec, meta)
            %COMPUTEMETRICS Compute standard scalar KPIs directly from OutBus Dataset.
            bus = batch_sim.Outputs.extractBusStruct(ds);

            [tVx, vx] = batch_sim.Outputs.readTs(bus, {'VehBus.Chassis.Body.CG.vx', 'VehBus.World.vx'});
            [~,   vy] = batch_sim.Outputs.readTs(bus, {'VehBus.Chassis.Body.CG.vy', 'VehBus.World.vy'});
            [~,   gx] = batch_sim.Outputs.readTs(bus, {'VehBus.Chassis.Body.CG.gx', 'VehBus.World.gx'});
            [~,   gy] = batch_sim.Outputs.readTs(bus, {'VehBus.Chassis.Body.CG.gy', 'VehBus.World.gy'});
            [~, roll] = batch_sim.Outputs.readTs(bus, {'VehBus.Chassis.Body.CG.aRoll', 'VehBus.World.aRoll'});
            [~, ptch] = batch_sim.Outputs.readTs(bus, {'VehBus.Chassis.Body.CG.aPitch', 'VehBus.World.aPitch'});
            [~, slip] = batch_sim.Outputs.readTs(bus, {'VehBus.Chassis.Body.CG.aSideSlip'});
            [~, dist] = batch_sim.Outputs.readTs(bus, {'DrvBus.Reference.dist'});
            [tLp, lp] = batch_sim.Outputs.readTs(bus, {'DrvBus.Reference.nLap'});
            [tPw, pw] = batch_sim.Outputs.readTs(bus, {'VehBus.Power.Battery.Power'});

            kpi = batch_sim.Outputs.emptyMetrics();

            if ~isempty(tVx)
                kpi.endTime = double(tVx(end));
                vxFin = vx(isfinite(vx));
                if ~isempty(vxFin), kpi.maxVx = max(vxFin); end
            end
            if ~isempty(gx)
                gxFin = gx(isfinite(gx));
                if ~isempty(gxFin)
                    kpi.maxAx = max(gxFin);
                    kpi.minAx = min(gxFin);
                end
            end
            if ~isempty(gy)
                gyFin = gy(isfinite(gy));
                if ~isempty(gyFin), kpi.maxAbsGy = max(abs(gyFin)); end
            end
            maxRollDeg = 0;
            if ~isempty(roll)
                rFin = roll(isfinite(roll));
                if ~isempty(rFin)
                    rDeg = rFin * (180/pi);
                    kpi.rmsRoll = sqrt(mean(rDeg.^2));
                    maxRollDeg  = max(abs(rDeg));
                end
            end
            if ~isempty(ptch)
                pFin = ptch(isfinite(ptch));
                if ~isempty(pFin)
                    kpi.rmsPitch = sqrt(mean((pFin * (180/pi)).^2));
                end
            end
            if ~isempty(slip)
                if ~isempty(vx) && numel(vx) == numel(slip)
                    moving = isfinite(vx) & isfinite(slip) & (abs(vx) > 1.0);
                    if any(moving)
                        kpi.maxSlipAngle = max(abs(slip(moving))) * (180/pi);
                    else
                        kpi.maxSlipAngle = 0;
                    end
                else
                    sFin = slip(isfinite(slip));
                    if ~isempty(sFin), kpi.maxSlipAngle = max(abs(sFin)) * (180/pi); end
                end
            elseif ~isempty(vx) && ~isempty(vy) && numel(vx) == numel(vy)
                moving = isfinite(vx) & isfinite(vy) & (abs(vx) > 1.0);
                if any(moving)
                    kpi.maxSlipAngle = max(abs(atan2d(vy(moving), abs(vx(moving)))));
                else
                    kpi.maxSlipAngle = 0;
                end
            end

            % Distance: prefer DrvBus.Reference.dist (ignoring open-loop 10000 sentinel);
            % fall back to integrated x-y path length
            validDist = [];
            if ~isempty(dist)
                validDist = dist(isfinite(dist) & dist < 9999);
            end
            if ~isempty(validDist) && max(abs(validDist)) > 1e-3
                kpi.distance = double(validDist(end));
            else
                [~, wx] = batch_sim.Outputs.readTs(bus, {'VehBus.World.x', 'VehBus.Chassis.Body.CG.x'});
                [~, wy] = batch_sim.Outputs.readTs(bus, {'VehBus.World.y', 'VehBus.Chassis.Body.CG.y'});
                if numel(wx) > 1 && numel(wx) == numel(wy)
                    finXY = isfinite(wx) & isfinite(wy);
                    if nnz(finXY) > 1
                        kpi.distance = sum(hypot(diff(wx(finXY)), diff(wy(finXY))));
                    else
                        kpi.distance = 0;
                    end
                else
                    kpi.distance = 0;
                end
            end

            % Lap count and completed lap time (ignore open-loop 10000 sentinel and <5s start-line crossings)
            if ~isempty(lp)
                finLp = isfinite(lp) & isfinite(tLp);
                lpV   = lp(finLp);
                tLpV  = tLp(finLp);
                lpFloor = floor(lpV + 1e-6);
                if isempty(lpFloor) || (min(lpFloor) >= 9999 && max(lpFloor) >= 9999)
                    kpi.nLap = 0;
                else
                    idxInc = find(diff(lpFloor) >= 1);
                    tCross = [];
                    if ~isempty(idxInc)
                        tAll   = tLpV(idxInc + 1);
                        early  = (tAll - tLpV(1)) < 5.0;
                        tLap0  = tLpV(1);
                        if any(early)
                            tLap0 = tAll(find(early, 1, 'last'));
                        end
                        tCross = tAll(~early);
                        if numel(tCross) >= 2
                            kpi.lapTime = min(diff([tLap0; tCross]));
                        elseif isscalar(tCross)
                            kpi.lapTime = double(tCross(1) - tLap0);
                        end
                    end
                    kpi.nLap = numel(tCross);
                end
            else
                kpi.nLap = 0;
            end

            % Battery energy (Wh)
            if ~isempty(pw) && numel(tPw) > 1
                finP = isfinite(tPw) & isfinite(pw);
                if nnz(finP) > 1
                    kpi.energyWh = trapz(tPw(finP), pw(finP)) / 3600.0;
                end
            else
                [tV, bv] = batch_sim.Outputs.readTs(bus, {'VehBus.Power.Battery.v'});
                [~,  bi] = batch_sim.Outputs.readTs(bus, {'VehBus.Power.Battery.i'});
                if numel(tV) > 1 && numel(bv) == numel(bi)
                    finB = isfinite(tV) & isfinite(bv) & isfinite(bi);
                    if nnz(finB) > 1
                        kpi.energyWh = trapz(tV(finB), bv(finB) .* bi(finB)) / 3600.0;
                    end
                end
            end

            % FSAE setup & stability KPIs (lateral deviation, understeer gradient, wheel lift, tire usage)
            [~, ldev] = batch_sim.Outputs.readTs(bus, {'DrvBus.Reference.latdev'});
            if ~isempty(ldev) && ~(min(abs(ldev)) >= 9999 && max(abs(ldev)) >= 9999)
                validLd = ldev(isfinite(ldev) & abs(ldev) < 9999);
                if ~isempty(validLd)
                    kpi.maxLatDev = max(abs(validLd));
                    kpi.rmsLatDev = sqrt(mean(validLd.^2));
                end
            end

            [~, ug] = batch_sim.Outputs.readTs(bus, {'PostBus.Understeer_Gradient__deg_g_'});
            if ~isempty(ug)
                mask = isfinite(ug);
                if numel(gy) == numel(ug) && any(mask & abs(gy) > 2.0)
                    mask = mask & (abs(gy) > 2.0);
                end
                if any(mask)
                    kpi.meanUndersteerGrad = mean(ug(mask));
                end
            end

            % Minimum wheel vertical load Fz (N) for t >= 0.2 s (0.001 N indicates MFMbody wheel-lift floor)
            minFz = inf;
            for wName = {'WhlL1', 'WhlR1', 'WhlL2', 'WhlR2'}
                [tFz, fz] = batch_sim.Outputs.readTs(bus, {['VehBus.Chassis.' wName{1} '.Fz']});
                if ~isempty(fz)
                    settled = (tFz >= 0.2);
                    if any(settled), fz = fz(settled); end
                    fzFin = fz(isfinite(fz));
                    if ~isempty(fzFin), minFz = min(minFz, min(fzFin)); end
                end
            end
            if isfinite(minFz)
                kpi.minWheelFz = minFz;
            end

            % Peak combined tire utilization (%) in native PostBus.TireUsage_Comb scale (0-100+%)
            maxTu = -inf;
            for tuName = {'FL_Fcomb_', 'FR_Fcomb_', 'RL_Fcomb_', 'RR_Fcomb_'}
                [~, tu] = batch_sim.Outputs.readTs(bus, {['PostBus.TireUsage_Comb.' tuName{1}]});
                if ~isempty(tu)
                    tuFin = tu(isfinite(tu));
                    if ~isempty(tuFin), maxTu = max(maxTu, max(tuFin)); end
                end
            end
            if isfinite(maxTu)
                kpi.maxTireUsage = maxTu;
            end

            % Classify stop reason & completion
            targetStop = NaN;
            if isstruct(meta) && isfield(meta, 'stopTime') && ~isempty(meta.stopTime)
                targetStop = double(meta.stopTime);
            elseif isstruct(runSpec) && isfield(runSpec, 'stopTime') && ~isempty(runSpec.stopTime)
                targetStop = double(runSpec.stopTime);
            end
            hadStopNow = isstruct(meta) && isfield(meta, 'stopNowDetected') && logical(meta.stopNowDetected);
            hadStopLap = isstruct(meta) && isfield(meta, 'stopLapDetected') && logical(meta.stopLapDetected);
            reachedStopTime = isfinite(targetStop) && isfinite(kpi.endTime) && ...
                (kpi.endTime >= targetStop - max(0.05, 1e-3 * targetStop));

            hasReqFinalLap = isstruct(runSpec) && isfield(runSpec, 'params') && isfield(runSpec.params, 'finalLap');
            reqFinalLap = 0;
            if hasReqFinalLap
                reqFinalLap = round(double(runSpec.params.finalLap));
            end

            if hadStopNow && ~reachedStopTime
                kpi.stopReason = 'stop_now';
                kpi.completed  = false;
            elseif hadStopLap && ~reachedStopTime
                kpi.stopReason = 'stop_lap';
                kpi.completed  = true;
            elseif reachedStopTime
                kpi.stopReason = 'stopTime';
                kpi.completed  = true;
            elseif (reqFinalLap > 0 && kpi.nLap >= reqFinalLap) || (~hasReqFinalLap && kpi.nLap >= 1)
                kpi.stopReason = 'finalLap';
                kpi.completed  = true;
            else
                kpi.stopReason = 'checkStop';
                isOffTrack = isfinite(kpi.maxLatDev) && kpi.maxLatDev >= 3.8;
                isRollover = maxRollDeg >= 45.0;
                kpi.completed  = ~(isOffTrack || isRollover);
            end
        end

        function kpi = emptyMetrics()
            kpi = struct( ...
                'lapTime',            NaN, ...
                'endTime',            NaN, ...
                'distance',           NaN, ...
                'nLap',               NaN, ...
                'maxVx',              NaN, ...
                'maxAx',              NaN, ...
                'minAx',              NaN, ...
                'maxAbsGy',           NaN, ...
                'rmsRoll',            NaN, ...
                'rmsPitch',           NaN, ...
                'maxSlipAngle',       NaN, ...
                'energyWh',           NaN, ...
                'maxLatDev',          NaN, ...
                'rmsLatDev',          NaN, ...
                'meanUndersteerGrad', NaN, ...
                'minWheelFz',         NaN, ...
                'maxTireUsage',       NaN, ...
                'completed',          false, ...
                'stopReason',         'error');
        end

        function dsOut = filterDataset(rawDs, signals)
            %FILTERDATASET Prune OutBus leaf signals using wildcard dot paths.
            if isempty(signals)
                dsOut = rawDs;
                return;
            end
            regexList = cell(1, numel(signals));
            for i = 1:numel(signals)
                pat = regexprep(strtrim(char(signals{i})), '^OutBus\.', '', 'ignorecase');
                esc = regexptranslate('wildcard', pat);
                regexList{i} = ['^' esc '$'];
            end

            bus = batch_sim.Outputs.extractBusStruct(rawDs);
            pruned = batch_sim.Outputs.pruneStruct(bus, '', regexList);
            if isempty(pruned) || ~isstruct(pruned) || isempty(fieldnames(pruned))
                warning('batch_sim:EmptySignalFilter', ...
                    'No OutBus signals matched filter (%s); keeping full dataset.', ...
                    strjoin(signals, ', '));
                dsOut = rawDs;
                return;
            end

            dsOut = Simulink.SimulationData.Dataset;
            dsOut.Name = rawDs.Name;
            sig = Simulink.SimulationData.Signal;
            sig.Name   = 'OutBus';
            sig.Values = pruned;
            dsOut = dsOut.addElement(sig, 'OutBus');
        end

        function saveMat(matPath, data)
            %SAVEMAT Atomically save variable `data` (SDI-compatible), auto-upgrading to -v7.3 > 2 GB.
            tmpPath = [matPath '.tmp.mat'];
            cTmp = onCleanup(@() batch_sim.WorkerPool.safeDelete(tmpPath));
            wState = warning('off', 'MATLAB:save:sizeTooBigForMATFile');
            cWarn = onCleanup(@() warning(wState));
            lastwarn('');
            try
                save(tmpPath, 'data', '-v7');
                [~, wId] = lastwarn;
                if strcmp(wId, 'MATLAB:save:sizeTooBigForMATFile')
                    save(tmpPath, 'data', '-v7.3');
                end
            catch
                save(tmpPath, 'data', '-v7.3');
            end
            movefile(tmpPath, matPath, 'f');
            clear cWarn cTmp;
        end

        function tbl = writeMetricsCsv(csvPath, records, runs)
            %WRITEMETRICSCSV Write joined metrics + run parameters to metrics.csv.
            n = numel(records);
            if n == 0
                tbl = table();
                return;
            end

            % Collect union of all flattened parameter column names across runs
            pCols = {};
            flatList = cell(n, 1);
            for i = 1:n
                pS = struct();
                if i <= numel(runs) && isstruct(runs(i).params)
                    pS = runs(i).params;
                end
                flatList{i} = batch_sim.Outputs.flattenParams(pS);
                fns = fieldnames(flatList{i});
                for k = 1:numel(fns)
                    if ~any(strcmp(pCols, fns{k}))
                        pCols{end+1} = fns{k}; %#ok<AGROW>
                    end
                end
            end

            kpiFields = setdiff(fieldnames(batch_sim.Outputs.emptyMetrics()), ...
                {'completed', 'stopReason'}, 'stable')';

            runIndex  = zeros(n, 1);
            tag       = strings(n, 1);
            maneuver  = strings(n, 1);
            status    = strings(n, 1);
            wallTimeS = nan(n, 1);
            completed = false(n, 1);
            stopReason = strings(n, 1);
            kpiMat    = nan(n, numel(kpiFields));

            for i = 1:n
                r = records(i);
                runIndex(i)  = r.runIndex;
                tag(i)       = string(r.tag);
                maneuver(i)  = string(r.maneuver);
                status(i)    = string(r.status);
                wallTimeS(i) = r.wallTimeS;
                if isstruct(r.metrics)
                    for j = 1:numel(kpiFields)
                        if isfield(r.metrics, kpiFields{j})
                            kpiMat(i, j) = double(r.metrics.(kpiFields{j}));
                        end
                    end
                    if isfield(r.metrics, 'completed'),  completed(i)  = logical(r.metrics.completed); end
                    if isfield(r.metrics, 'stopReason'), stopReason(i) = string(r.metrics.stopReason); end
                end
            end

            tbl = table(runIndex, tag, maneuver, status, wallTimeS);
            for j = 1:numel(kpiFields)
                tbl.(kpiFields{j}) = kpiMat(:, j);
            end
            tbl.completed  = completed;
            tbl.stopReason = stopReason;

            for j = 1:numel(pCols)
                col = nan(n, 1);
                cn = pCols{j};
                for i = 1:n
                    if isfield(flatList{i}, cn)
                        col(i) = double(flatList{i}.(cn));
                    end
                end
                tbl.(cn) = col;
            end

            writetable(tbl, csvPath);
        end

        function zipPath = createZip(outputDir, records)
            %CREATEZIP Compress exported .mat files and batch metadata into a ZIP archive.
            files = {};
            for i = 1:numel(records)
                if ~isempty(records(i).matFile) && isfile(records(i).matFile)
                    files{end+1} = records(i).matFile; %#ok<AGROW>
                end
            end
            extras = {'metrics.csv', 'manifest.csv', 'batch.log', 'config_snapshot.json'};
            for k = 1:numel(extras)
                p = fullfile(outputDir, extras{k});
                if isfile(p), files{end+1} = p; end %#ok<AGROW>
            end
            zipPath = '';
            if isempty(files), return; end
            cleanDir = regexprep(char(outputDir), '[/\\]+$', '');
            [~, leaf] = fileparts(cleanDir);
            if isempty(leaf), leaf = 'batch_output'; end
            zipPath = fullfile(cleanDir, [leaf '.zip']);
            zip(zipPath, files);
        end
    end

    methods (Static, Access = private)
        function bus = extractBusStruct(ds)
            names = string(ds.getElementNames);
            if any(names == "OutBus")
                bus = ds.get('OutBus').Values;
                return;
            end
            bus = struct();
            for i = 1:ds.numElements
                el = ds.getElement(i);
                nm = char(el.Name);
                if isempty(nm), nm = sprintf('Elem%d', i); end
                bus.(matlab.lang.makeValidName(nm)) = el.Values;
            end
        end

        function [t, y] = readTs(bus, candidatePaths)
            t = []; y = [];
            for k = 1:numel(candidatePaths)
                parts = strsplit(candidatePaths{k}, '.');
                cur = bus;
                ok = true;
                for j = 1:numel(parts)
                    if isstruct(cur) && isfield(cur, parts{j})
                        cur = cur.(parts{j});
                    else
                        ok = false;
                        break;
                    end
                end
                if ok && isa(cur, 'timeseries') && ~isempty(cur.Data)
                    t = double(cur.Time(:));
                    y = double(squeeze(cur.Data));
                    y = y(:);
                    return;
                end
            end
        end

        function out = pruneStruct(node, prefix, regexList)
            if isa(node, 'timeseries')
                keep = false;
                for k = 1:numel(regexList)
                    if ~isempty(regexpi(prefix, regexList{k}, 'once'))
                        keep = true;
                        break;
                    end
                end
                if keep, out = node; else, out = []; end
                return;
            end
            if ~isstruct(node) || ~isscalar(node)
                out = [];
                return;
            end
            out = struct();
            fns = fieldnames(node);
            for k = 1:numel(fns)
                fn = fns{k};
                if isempty(prefix)
                    childPath = fn;
                else
                    childPath = [prefix '.' fn];
                end
                sub = batch_sim.Outputs.pruneStruct(node.(fn), childPath, regexList);
                if ~isempty(sub) && (~isstruct(sub) || ~isempty(fieldnames(sub)))
                    out.(fn) = sub;
                end
            end
            if isempty(fieldnames(out))
                out = [];
            end
        end

        function flat = flattenParams(pStruct)
            flat = struct();
            if isempty(pStruct) || ~isstruct(pStruct), return; end
            fns = fieldnames(pStruct);
            for k = 1:numel(fns)
                fn = fns{k};
                v = double(pStruct.(fn)(:)');
                if isscalar(v)
                    flat.(fn) = v;
                elseif strcmp(fn, 'muScale') && numel(v) == 4
                    suffixes = {'FL','FR','RL','RR'};
                    for j = 1:4, flat.(sprintf('muScale_%s', suffixes{j})) = v(j); end
                elseif any(strcmp(fn, {'cgPos','copPos','windForceN'})) && numel(v) == 3
                    axesNames = {'x','y','z'};
                    for j = 1:3, flat.(sprintf('%s_%s', fn, axesNames{j})) = v(j); end
                else
                    for j = 1:numel(v)
                        flat.(sprintf('%s_%d', fn, j)) = v(j);
                    end
                end
            end
        end
    end
end

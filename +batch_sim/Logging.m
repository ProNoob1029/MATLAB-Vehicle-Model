classdef Logging
%BATCH_SIM.LOGGING OutBus/yout & legacy logsout extraction, bus toggles, filtering, and timing.

    methods (Static)
        function tf = isSignalLoggingEnabled(mdl)
            tf = false;
            try
                tf = bdIsLoaded(mdl) && strcmpi(get_param(mdl, 'SignalLogging'), 'on');
            catch
            end
        end

        function [rawData, outSource] = extractDataset(out)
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

        function applyBusSelection(mdl, logBuses)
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
                    if any(strcmpi(logBuses, bName))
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

        function dsOut = filterDataset(dsIn, logBuses, logElements, logSignalPaths, outSource)
            if nargin < 5
                outSource = '';
            end

            % Pre-step for OutBus (`out.yout`): apply `logBuses` by pruning top-level
            % bus fields inside OutBus.Values while preserving the OutBus Dataset wrapper
            % (so sm_car_plot_data(data) continues to work when VehBus is retained).
            dsWork = dsIn;
            outBusElem = batch_sim.Logging.findDatasetElement(dsWork, 'OutBus');
            hasOutBusStruct = ~isempty(outBusElem) && isprop(outBusElem, 'Values') && isstruct(outBusElem.Values);
            if hasOutBusStruct && ~isempty(logBuses) && ~strcmp(outSource, 'logsout_sm_car')
                dsWork = batch_sim.Logging.pruneOutBusFields(dsWork, logBuses, true);
                outBusElem = batch_sim.Logging.findDatasetElement(dsWork, 'OutBus');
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
                    elem = batch_sim.Logging.findDatasetElement(dsWork, elemName);
                    rootVal = [];
                    rootElemForMeta = elem;
                    if ~isempty(elem)
                        rootVal = elem.Values;
                    elseif hasOutBusStruct
                        subField = batch_sim.Logging.matchStructField(outBusElem.Values, elemName);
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
                        matches = batch_sim.Logging.resolveStructPath(rootVal, tokens(2:end), elemName);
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
                    dsPruned = batch_sim.Logging.pruneOutBusFields(dsWork, logElements, false);
                    prunedElem = batch_sim.Logging.findDatasetElement(dsPruned, 'OutBus');
                    if ~isempty(prunedElem)
                        dsOut = dsOut.addElement(prunedElem, 'OutBus');
                    end
                end
                return;
            end

            % Mode 3: Default — export full dataset (or logBuses-pruned OutBus) unchanged
            dsOut = dsWork;
        end

        function tEnd = extractEndTime(out, data)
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
                outBus = batch_sim.Logging.findDatasetElement(data, 'OutBus');
                if ~isempty(outBus) && isstruct(outBus.Values) && isfield(outBus.Values, 'VehBus') && ...
                        isfield(outBus.Values.VehBus, 'World') && isfield(outBus.Values.VehBus.World, 'vx')
                    tEnd = outBus.Values.VehBus.World.vx.Time(end);
                    return;
                end
            catch
            end
            try
                vehElem = batch_sim.Logging.findDatasetElement(data, 'VehBus');
                if ~isempty(vehElem) && isfield(vehElem.Values, 'World') && isfield(vehElem.Values.World, 'vx')
                    tEnd = vehElem.Values.World.vx.Time(end);
                    return;
                end
            catch
            end
            try
                if data.numElements > 0
                    tEnd = batch_sim.Logging.findFirstTimeseriesEnd(data.getElement(1).Values);
                end
            catch
            end
        end
    end

    methods (Static, Access = private)
        function dsOut = pruneOutBusFields(dsIn, keepNames, ignoreCase)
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

        function fieldName = matchStructField(s, target)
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

        function elem = findDatasetElement(ds, elemName)
            elem = [];
            for k = 1:ds.numElements
                e = ds.getElement(k);
                if strcmp(char(e.Name), elemName)
                    elem = e;
                    return;
                end
            end
        end

        function matches = resolveStructPath(node, tokens, prefix)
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
                sub = batch_sim.Logging.resolveStructPath(node.(fn), tokens(2:end), [prefix '.' fn]);
                matches = [matches, sub]; %#ok<AGROW>
            end
        end

        function tEnd = findFirstTimeseriesEnd(node)
            tEnd = NaN;
            if isa(node, 'timeseries') && ~isempty(node.Time)
                tEnd = node.Time(end);
                return;
            end
            if isstruct(node) && isscalar(node)
                fns = fieldnames(node);
                for k = 1:numel(fns)
                    tEnd = batch_sim.Logging.findFirstTimeseriesEnd(node.(fns{k}));
                    if ~isnan(tEnd)
                        return;
                    end
                end
            end
        end
    end
end

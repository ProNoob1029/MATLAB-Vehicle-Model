classdef Config
%BATCH_SIM.CONFIG Minimal v2 batch configuration schema, builders, and JSON I/O.

    methods (Static)
        function cfg = new(maneuver, varargin)
            %NEW Create a minimal v2 batch configuration struct.
            if nargin < 1 || isempty(maneuver)
                maneuver = 'CRG Balkans';
            end
            cfg = batch_sim.Config.defaultOptions();
            cfg.outputDir = '';
            cfg.defaults  = struct('maneuver', char(maneuver), 'stopTime', [], 'params', struct());
            cfg.runs      = {};
            cfg = batch_sim.Config.applyOverrides(cfg, varargin{:});
        end

        function cfg = addRun(cfg, tag, params, varargin)
            %ADDRUN Append a single run specification to a v2 config struct.
            if nargin < 3 || isempty(params), params = struct(); end
            r = struct('tag', char(tag), 'params', params);
            for k = 1:2:numel(varargin)
                r.(char(varargin{k})) = varargin{k+1};
            end
            if ~isfield(cfg, 'runs') || isempty(cfg.runs)
                cfg.runs = {r};
            elseif iscell(cfg.runs)
                cfg.runs{end+1} = r;
            else
                cfg.runs = [num2cell(cfg.runs(:)); {r}];
            end
        end

        function cfg = addSweep(cfg, varargin)
            %ADDSWEEP Append Cartesian-product runs over (paramName, values, ...) pairs.
            %   Optional non-parameter pairs: 'tagPrefix', 'maneuver', 'stopTime'.
            if mod(numel(varargin), 2) ~= 0
                error('batch_sim:InvalidSweep', 'addSweep requires Name-Value pairs.');
            end
            pNames = {};
            pVals  = {};
            extra  = struct('tagPrefix', '', 'maneuver', '', 'stopTime', []);
            for k = 1:2:numel(varargin)
                nm = char(varargin{k});
                vl = varargin{k+1};
                if any(strcmp(nm, {'tagPrefix', 'maneuver', 'stopTime'}))
                    extra.(nm) = vl;
                else
                    if isnumeric(vl)
                        if isvector(vl)
                            vl = num2cell(vl(:)');
                        else
                            vl = num2cell(vl, 2)';
                        end
                    elseif ~iscell(vl)
                        vl = {vl};
                    end
                    pNames{end+1} = nm; %#ok<AGROW>
                    pVals{end+1}  = vl; %#ok<AGROW>
                end
            end
            if isempty(pNames)
                error('batch_sim:EmptySweep', 'addSweep requires at least one parameter pair.');
            end

            counts  = cellfun(@numel, pVals);
            idxVecs = arrayfun(@(n) 1:n, counts, 'UniformOutput', false);
            grids   = cell(1, numel(pNames));
            [grids{:}] = ndgrid(idxVecs{:});
            nCombos = numel(grids{1});

            for i = 1:nCombos
                pStruct = struct();
                tagParts = {};
                if ~isempty(extra.tagPrefix)
                    tagParts{end+1} = char(extra.tagPrefix); %#ok<AGROW>
                end
                for j = 1:numel(pNames)
                    v = pVals{j}{grids{j}(i)};
                    pStruct.(pNames{j}) = v;
                    tagParts{end+1} = sprintf('%s_%s', pNames{j}, batch_sim.Config.valSlug(v)); %#ok<AGROW>
                end
                optArgs = {};
                if ~isempty(extra.maneuver), optArgs = [optArgs, {'maneuver', extra.maneuver}]; end %#ok<AGROW>
                if ~isempty(extra.stopTime), optArgs = [optArgs, {'stopTime', extra.stopTime}]; end %#ok<AGROW>
                cfg = batch_sim.Config.addRun(cfg, strjoin(tagParts, '__'), pStruct, optArgs{:});
            end
        end

        function cfg = fromTable(tbl, varargin)
            %FROMTABLE Convert a MATLAB table of runs into a v2 config struct.
            if ~istable(tbl) || height(tbl) == 0
                error('batch_sim:InvalidTable', 'Input must be a non-empty MATLAB table.');
            end
            vars = tbl.Properties.VariableNames;
            defMan = 'CRG Balkans';
            if any(strcmp(vars, 'maneuver'))
                defMan = char(string(tbl.maneuver(1)));
            end
            cfg = batch_sim.Config.new(defMan, varargin{:});
            for i = 1:height(tbl)
                if any(strcmp(vars, 'tag'))
                    tag = char(string(tbl.tag(i)));
                else
                    tag = sprintf('run_%02d', i);
                end
                p = struct();
                optArgs = {};
                for j = 1:numel(vars)
                    vn = vars{j};
                    val = tbl{i, j};
                    if iscell(val) && isscalar(val), val = val{1}; end
                    if strcmp(vn, 'tag')
                        continue;
                    elseif strcmp(vn, 'maneuver')
                        optArgs = [optArgs, {'maneuver', char(string(val))}]; %#ok<AGROW>
                    elseif strcmp(vn, 'stopTime')
                        if ~isempty(val) && ~isnan(val)
                            optArgs = [optArgs, {'stopTime', double(val)}]; %#ok<AGROW>
                        end
                    elseif batch_sim.Params.isKnown(vn)
                        if ~isempty(val) && (~isnumeric(val) || all(~isnan(val(:))))
                            p.(vn) = val;
                        end
                    else
                        error('batch_sim:UnknownTableColumn', 'Unknown table column "%s".', vn);
                    end
                end
                cfg = batch_sim.Config.addRun(cfg, tag, p, optArgs{:});
            end
        end

        function cfg = load(src, varargin)
            %LOAD Load, normalize, and validate a v2 config from struct, JSON file, or table.
            if istable(src)
                raw = batch_sim.Config.fromTable(src);
            elseif ischar(src) || (isstring(src) && isscalar(src))
                p = char(src);
                if ~isfile(p)
                    error('batch_sim:ConfigNotFound', 'Config file not found: %s', p);
                end
                raw = jsondecode(fileread(p));
            elseif isstruct(src) && isscalar(src)
                raw = src;
            else
                error('batch_sim:InvalidConfig', 'Config must be a struct, JSON file path, or table.');
            end

            raw = batch_sim.Config.applyOverrides(raw, varargin{:});

            d = batch_sim.Config.defaultOptions();
            allowedTop = [fieldnames(d); {'outputDir'; 'defaults'; 'runs'}];
            rawFields  = fieldnames(raw);
            badTop     = rawFields(~ismember(rawFields, allowedTop));
            if ~isempty(badTop)
                error('batch_sim:UnknownOption', 'Unknown config field "%s".', badTop{1});
            end

            cfg = struct();
            cfg.workers         = max(1, round(double(batch_sim.Config.getField(raw, 'workers', d.workers))));
            cfg.mode            = lower(strtrim(char(batch_sim.Config.getField(raw, 'mode', d.mode))));
            cfg.rebuild         = logical(batch_sim.Config.getField(raw, 'rebuild', d.rebuild));
            cfg.resume          = logical(batch_sim.Config.getField(raw, 'resume', d.resume));
            cfg.outputMode      = lower(strtrim(char(batch_sim.Config.getField(raw, 'outputMode', d.outputMode))));
            cfg.signals         = batch_sim.Config.toCellStr(batch_sim.Config.getField(raw, 'signals', d.signals));
            cfg.zipOutput       = logical(batch_sim.Config.getField(raw, 'zipOutput', d.zipOutput));
            cfg.continueOnError = logical(batch_sim.Config.getField(raw, 'continueOnError', d.continueOnError));
            cfg.stallTimeoutS   = max(0, double(batch_sim.Config.getField(raw, 'stallTimeoutS', d.stallTimeoutS)));
            cfg.runTimeoutS     = max(0, double(batch_sim.Config.getField(raw, 'runTimeoutS', d.runTimeoutS)));

            if ~any(strcmp(cfg.mode, {'compiled', 'normal'}))
                error('batch_sim:InvalidMode', 'mode must be ''compiled'' or ''normal'' (got ''%s'').', cfg.mode);
            end
            if ~any(strcmp(cfg.outputMode, {'full', 'metrics'}))
                error('batch_sim:InvalidOutputMode', 'outputMode must be ''full'' or ''metrics'' (got ''%s'').', cfg.outputMode);
            end

            rawDef = batch_sim.Config.getField(raw, 'defaults', struct());
            if ~isstruct(rawDef), rawDef = struct(); end
            defMan   = batch_sim.Engine.canonicalizeManeuver(batch_sim.Config.getField(rawDef, 'maneuver', 'CRG Balkans'));
            defStop  = batch_sim.Config.getField(rawDef, 'stopTime', []);
            if ~isempty(defStop), defStop = double(defStop); end
            defPar   = batch_sim.Config.getField(rawDef, 'params', struct());
            if ~isstruct(defPar), defPar = struct(); end
            defPar   = batch_sim.Params.validateStruct(defPar);
            cfg.defaults = struct('maneuver', defMan, 'stopTime', defStop, 'params', defPar);

            % Normalize runs array (struct array or cell array from jsondecode)
            rawRuns = batch_sim.Config.getField(raw, 'runs', {});
            if isempty(rawRuns)
                rawRunsCell = {};
            elseif iscell(rawRuns)
                rawRunsCell = rawRuns(:);
            elseif isstruct(rawRuns)
                rawRunsCell = num2cell(rawRuns(:));
            else
                error('batch_sim:InvalidRuns', 'runs must be a struct array or cell array of structs.');
            end
            if isempty(rawRunsCell)
                error('batch_sim:NoRuns', 'Config contains zero runs.');
            end

            normRuns = repmat(struct('index', 0, 'tag', '', 'maneuver', '', ...
                'stopTime', [], 'params', struct(), 'preSimHook', []), numel(rawRunsCell), 1);
            allowedRun = {'index', 'tag', 'maneuver', 'stopTime', 'params', 'preSimHook'};
            usedTags = {};
            for i = 1:numel(rawRunsCell)
                r = rawRunsCell{i};
                if ~isstruct(r)
                    error('batch_sim:InvalidRun', 'Run #%d must be a struct.', i);
                end
                rFields = fieldnames(r);
                badRun  = rFields(~ismember(rFields, allowedRun));
                if ~isempty(badRun)
                    error('batch_sim:UnknownRunField', 'Run #%d has unknown field "%s".', i, badRun{1});
                end
                man = batch_sim.Engine.canonicalizeManeuver(batch_sim.Config.getField(r, 'maneuver', cfg.defaults.maneuver));
                if isempty(man)
                    error('batch_sim:MissingManeuver', 'Run #%d has no maneuver and defaults.maneuver is empty.', i);
                end
                st = batch_sim.Config.getField(r, 'stopTime', cfg.defaults.stopTime);
                if ~isempty(st)
                    st = double(st);
                    if ~isscalar(st) || ~isfinite(st) || st <= 0
                        error('batch_sim:InvalidStopTime', 'Run #%d stopTime must be a positive finite scalar.', i);
                    end
                end
                rp = batch_sim.Config.getField(r, 'params', struct());
                if ~isstruct(rp), rp = struct(); end
                merged = batch_sim.Config.mergeStructs(cfg.defaults.params, rp);
                merged = batch_sim.Params.validateStruct(merged);

                tag = strtrim(char(batch_sim.Config.getField(r, 'tag', sprintf('run_%02d', i))));
                if isempty(tag), tag = sprintf('run_%02d', i); end
                baseTag = tag;
                suffix  = i;
                while any(strcmp(usedTags, tag))
                    tag    = sprintf('%s_%02d', baseTag, suffix);
                    suffix = suffix + 1;
                end
                usedTags{end+1} = tag; %#ok<AGROW>

                hook = batch_sim.Config.getField(r, 'preSimHook', []);
                normRuns(i).index      = i;
                normRuns(i).tag        = tag;
                normRuns(i).maneuver   = man;
                normRuns(i).stopTime   = st;
                normRuns(i).params     = merged;
                normRuns(i).preSimHook = hook;
            end
            cfg.runs = normRuns;

            % Resolve outputDir (relative paths anchor to project root)
            rootDir = batch_sim.Config.projectRoot();
            rawOut  = strtrim(char(batch_sim.Config.getField(raw, 'outputDir', '')));
            if isempty(rawOut)
                ts = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
                rawOut = fullfile(rootDir, 'work', 'runs', ...
                    sprintf('%s_%s', ts, batch_sim.Config.slug(cfg.runs(1).maneuver, 'batch')));
            elseif ~batch_sim.Config.isAbsolutePath(rawOut)
                rawOut = fullfile(rootDir, rawOut);
            end
            cfg.outputDir = rawOut;
        end

        function save(cfg, jsonPath)
            %SAVE Write a v2 config struct to pretty-printed JSON.
            out = cfg;
            if isfield(out, 'runs') && isstruct(out.runs)
                runsCell = cell(numel(out.runs), 1);
                for i = 1:numel(out.runs)
                    r = out.runs(i);
                    if isfield(r, 'preSimHook') && isa(r.preSimHook, 'function_handle')
                        r.preSimHook = func2str(r.preSimHook);
                    elseif isfield(r, 'preSimHook') && isempty(r.preSimHook)
                        r = rmfield(r, 'preSimHook');
                    end
                    runsCell{i} = r;
                end
                out.runs = runsCell;
            end
            parentDir = fileparts(jsonPath);
            if ~isempty(parentDir) && ~isfolder(parentDir), mkdir(parentDir); end
            fid = fopen(jsonPath, 'w');
            if fid == -1
                error('batch_sim:WriteFailed', 'Cannot write config JSON: %s', jsonPath);
            end
            c = onCleanup(@() fclose(fid));
            fprintf(fid, '%s\n', jsonencode(out, 'PrettyPrint', true));
        end

        function root = projectRoot()
            %PROJECTROOT Return the repository root directory.
            root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
        end

        function ensureProjectLoaded()
            %ENSUREPROJECTLOADED Open SSVT_FSAE.prj if sm_car path or Vehicle workspace is missing.
            rootDir = batch_sim.Config.projectRoot();
            if isempty(which('sm_car_outbus.sldd')) || isempty(which('sm_car_config_maneuver')) || ...
                    ~evalin('base', 'exist(''Vehicle'', ''var'')')
                prjPath = fullfile(rootDir, 'SSVT_FSAE.prj');
                if ~isfile(prjPath)
                    error('batch_sim:MissingProject', 'Could not locate SSVT_FSAE.prj at %s.', prjPath);
                end
                openProject(prjPath);
            end
        end

        function n = defaultWorkers()
            %DEFAULTWORKERS Return core- and RAM-bounded worker count (leaves 1 core & OS/coordinator headroom).
            nCores = 1;
            try
                nCores = max(1, feature('numcores') - 1);
            catch
            end
            nRam = nCores;
            try
                ramBytes = NaN;
                if ispc
                    [~, sys] = memory;
                    ramBytes = double(sys.PhysicalMemory.Total);
                elseif usejava('jvm')
                    osBean = java.lang.management.ManagementFactory.getOperatingSystemMXBean();
                    ramBytes = double(osBean.getTotalPhysicalMemorySize());
                end
                if isfinite(ramBytes) && ramBytes > 0
                    ramGB = ramBytes / (1024^3);
                    % Reserve ~6 GB for OS + coordinator MATLAB, ~3.5 GB per worker + sim host
                    nRam  = max(1, floor((ramGB - 6.0) / 3.5));
                end
            catch
            end
            n = max(1, min(nCores, nRam));
        end

        function s = slug(txt, fallback)
            %SLUG Sanitize arbitrary text into a portable filename-safe token.
            if nargin < 2, fallback = 'item'; end
            s = regexprep(strtrim(char(string(txt))), '[^A-Za-z0-9._-]+', '_');
            s = regexprep(s, '^_+|_+$', '');
            if isempty(s), s = fallback; end
        end
    end

    methods (Static, Access = private)
        function d = defaultOptions()
            d = struct( ...
                'workers',         batch_sim.Config.defaultWorkers(), ...
                'mode',            'compiled', ...
                'rebuild',         false, ...
                'resume',          false, ...
                'outputMode',      'full', ...
                'signals',         {{}}, ...
                'zipOutput',       false, ...
                'continueOnError', true, ...
                'stallTimeoutS',   300, ...
                'runTimeoutS',     0);
        end

        function s = applyOverrides(s, varargin)
            if mod(numel(varargin), 2) ~= 0
                error('batch_sim:InvalidArgs', 'Overrides must be Name-Value pairs.');
            end
            defFields  = {'maneuver', 'stopTime', 'params'};
            allowedTop = [fieldnames(batch_sim.Config.defaultOptions()); {'outputDir'; 'defaults'; 'runs'}];
            for k = 1:2:numel(varargin)
                nm = char(varargin{k});
                vl = varargin{k+1};
                if any(strcmp(nm, defFields))
                    if ~isfield(s, 'defaults') || ~isstruct(s.defaults), s.defaults = struct(); end
                    s.defaults.(nm) = vl;
                elseif any(strcmp(nm, allowedTop))
                    s.(nm) = vl;
                else
                    error('batch_sim:UnknownOption', 'Unknown config option "%s".', nm);
                end
            end
        end

        function v = getField(s, name, defaultVal)
            if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
                v = s.(name);
            else
                v = defaultVal;
            end
        end

        function c = toCellStr(v)
            if isempty(v)
                c = {};
            elseif ischar(v)
                c = {strtrim(v)};
            elseif isstring(v)
                c = cellstr(v(:)');
            elseif iscell(v)
                c = cellfun(@(x) strtrim(char(string(x))), v(:)', 'UniformOutput', false);
            else
                error('batch_sim:InvalidSignals', 'signals must be a cell array of strings.');
            end
            c = c(~cellfun(@isempty, c));
        end

        function out = mergeStructs(baseS, overS)
            out = baseS;
            fns = fieldnames(overS);
            for k = 1:numel(fns)
                out.(fns{k}) = overS.(fns{k});
            end
        end

        function tf = isAbsolutePath(p)
            tf = startsWith(p, '/') || startsWith(p, '\') || ~isempty(regexp(p, '^[A-Za-z]:[/\\]', 'once'));
        end

        function s = valSlug(v)
            if isnumeric(v)
                if isscalar(v)
                    s = sprintf('%.4g', double(v));
                else
                    s = strjoin(arrayfun(@(x) sprintf('%.3g', double(x)), v(:)', 'UniformOutput', false), '_');
                end
                s = strrep(strrep(s, '.', 'p'), '-', 'm');
            else
                s = batch_sim.Config.slug(v, 'v');
            end
        end
    end
end

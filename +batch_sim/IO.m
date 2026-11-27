classdef IO
%BATCH_SIM.IO MAT export, filename slugging, manifest/ZIP output, and SDI cleanup.

    methods (Static)
        function saveDatasetMat(matPath, data, matVersion) %#ok<INUSD>
            % Save variable named `data` (matching Simulation Data Inspector MAT export).
            % Auto-upgrades to -v7.3 if -v7 hits the 2 GB MAT-file limit.
            if isempty(matVersion) || strcmpi(matVersion, '-v7')
                wState = warning('off', 'MATLAB:save:sizeTooBigForMATFile');
                lastwarn('');
                try
                    save(matPath, 'data', '-v7');
                    [~, warnId] = lastwarn;
                    if strcmp(warnId, 'MATLAB:save:sizeTooBigForMATFile')
                        fprintf('  [save] Dataset > 2 GB; re-saving with -v7.3...\n');
                        save(matPath, 'data', '-v7.3');
                    end
                catch
                    warning(wState);
                    save(matPath, 'data', '-v7.3');
                    return;
                end
                warning(wState);
            else
                save(matPath, 'data', matVersion);
            end
        end

        function baseName = buildFilename(idx, runSpec)
            manSlug  = batch_sim.IO.sanitizeSlug(runSpec.maneuver);
            tagSlug  = batch_sim.IO.sanitizeSlug(runSpec.tag);
            baseName = sprintf('%02d_%s__%s', idx, manSlug, tagSlug);
        end

        function [manifestTable, manifestPath, zipPath] = writeManifestAndZip(results, cfg)
            exportedFiles = {};
            for iRun = 1:numel(results)
                if strcmp(results(iRun).status, 'OK') && ~isempty(results(iRun).matFile)
                    exportedFiles{end+1} = results(iRun).matFile; %#ok<AGROW>
                end
            end

            manifestTable = struct2table(results, 'AsArray', true);
            manifestPath  = fullfile(cfg.outputDir, 'batch_manifest.csv');
            writetable(manifestTable, manifestPath);

            zipPath = '';
            if cfg.createZip && ~isempty(exportedFiles)
                if isempty(cfg.zipFileName)
                    [~, folderLeaf] = fileparts(cfg.outputDir);
                    zipName = [folderLeaf '.zip'];
                else
                    zipName = cfg.zipFileName;
                    if ~endsWith(lower(zipName), '.zip')
                        zipName = [zipName '.zip'];
                    end
                end
                zipPath = fullfile(cfg.outputDir, zipName);
                filesToZip = [exportedFiles, {manifestPath}];
                extraLogs = { ...
                    fullfile(cfg.outputDir, 'batch.log'), ...
                    fullfile(cfg.outputDir, 'batch_events.jsonl'), ...
                    fullfile(cfg.outputDir, 'batch_config_snapshot.json')};
                for k = 1:numel(extraLogs)
                    if exist(extraLogs{k}, 'file') == 2
                        filesToZip{end+1} = extraLogs{k}; %#ok<AGROW>
                    end
                end
                fprintf('\n[zip] Compressing %d file(s) -> %s\n', numel(filesToZip), zipPath);
                zip(zipPath, filesToZip);
                zInfo = dir(zipPath);
                fprintf('[zip] Archive created (%.2f MB).\n', zInfo.bytes / (1024^2));
            end
        end

        function ids = safeSdiRunIds()
            ids = [];
            try
                ids = Simulink.sdi.getAllRunIDs;
            catch
            end
        end

        function cleanupNewSdiRuns(idsBefore, doClear)
            if ~doClear
                return;
            end
            try
                idsAfter = Simulink.sdi.getAllRunIDs;
                newIds = setdiff(idsAfter, idsBefore);
                for k = reshape(newIds, 1, [])
                    Simulink.sdi.deleteRun(k);
                end
            catch
            end
        end
    end

    methods (Static, Access = private)
        function s = sanitizeSlug(str)
            s = regexprep(char(str), '[^a-zA-Z0-9]+', '_');
            s = regexprep(s, '^_+|_+$', '');
            if isempty(s)
                s = 'unnamed';
            end
        end
    end
end

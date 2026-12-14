function report = apply_model_patches(opts)
%APPLY_MODEL_PATCHES Idempotently apply (or verify) all Phase 1 .slx patches.
%
%   report = apply_model_patches()
%   report = apply_model_patches(struct('save', true, 'cleanBackups', true))
%   report = apply_model_patches(struct('verifyOnly', true))
%
%   Use this script after pulling updated upstream .slx files from upstream/main
%   instead of manually 3-way merging Simulink binaries:
%       git checkout upstream/main -- sm_car.slx \
%           Libraries/Vehicle/Utilities/Body_Utilities.slx \
%           Libraries/Vehicle/Tire/MFMbody/MFMbody/Tire_MFMbody.slx
%       apply_model_patches()
%
%   Patches applied (all strictly behavior-preserving for normal Desktop runs):
%     1C  sm_car.slx & Body_Utilities.slx
%           - Expose Body mass, inertia, CG offset, and Aero CoP as Simscape
%             Run-time parameters (0% solver overhead; damper table kept
%             compile-time because runtime TLU costs +17.6% solver wall time).
%     1D  Libraries/Vehicle/Tire/MFMbody/MFMbody/Tire_MFMbody.slx
%           - Normalize TYRESIDE case ('RIGHT'/'LEFT' -> 'Right'/'Left') in
%             MFMbody mask init.
%           - Wire RdBus.TyreScaling [muX, muY] * [tire_lmux, tire_lmuy] into
%             Magic Formula Tire Force and Torque LMUX/LMUY PS inputs.
%     1E  sm_car.slx (sm_car/Check)
%           - Add opt-in Batch Control subsystem (mask param batchCtrlEnable,
%             default 0) writing progress.json every 0.5 s and honoring
%             stop_now.flag / stop_lap.flag in cwd or parent dir.
%     1F  Libraries/Vehicle/Tire/MFMbody/MFMbody/Tire_MFMbody.slx
%           - Align MFMbody OutBus elements with Tire_MFEval / sm_car_outbus.sldd
%             (r_eff, r_l; disable unused FreeRadius & RadialDeflection).

    if isempty(which('batch_sim.Config')), addpath(fileparts(mfilename('fullpath'))); end
    batch_sim.Config.ensureProjectLoaded();

    if nargin < 1 || isempty(opts)
        opts = struct();
    end
    verifyOnly   = get_opt(opts, 'verifyOnly',   false);
    doSave       = get_opt(opts, 'save',         ~verifyOnly);
    cleanBackups = get_opt(opts, 'cleanBackups', true);

    tStart = now - 5/86400; %#ok<TNOW1>
    report = struct('ok', true, 'changes', {{}}, 'notes', {{}});

    if verifyOnly
        report = verify_all(report);
        return;
    end

    % Patch 1C (Body_Utilities.slx + sm_car.slx)
    report = patch_1c_body_utilities(report, doSave);
    report = patch_1c_sm_car(report, false);

    % Patch 1E (sm_car/Check Batch Control) — saved together with 1C in sm_car.slx
    report = patch_1e_batch_control(report, doSave);

    % Patch 1D + 1F (Tire_MFMbody.slx)
    report = patch_1d_1f_mfmbody(report, doSave);

    if cleanBackups && doSave
        cleanup_slx_backups(tStart);
    end

    fprintf('\n=== apply_model_patches complete (%d changes) ===\n', numel(report.changes));
    for i = 1:numel(report.changes)
        fprintf('  * %s\n', report.changes{i});
    end
end

%% ========================================================================
%% Patch 1C: Body_Utilities.slx
%% ========================================================================
function report = patch_1c_body_utilities(report, doSave)
    load_system('Body_Utilities');
    txBlk = 'Body_Utilities/Body Sensor/Transform Sensor Offset';
    changed = false;
    if ~strcmp(get_param(txBlk, 'TranslationCartesianOffset_conf'), 'runtime')
        set_param('Body_Utilities', 'Lock', 'off');
        set_param(txBlk, 'TranslationCartesianOffset_conf', 'runtime');
        set_param('Body_Utilities', 'Lock', 'on');
        report.changes{end+1} = '[1C] Body_Utilities: Transform Sensor Offset -> runtime';
        changed = true;
    end
    if changed && doSave
        save_system('Body_Utilities');
    end
end

%% ========================================================================
%% Patch 1C: sm_car.slx (Body mass/inertia/CG + Aero CoP)
%% ========================================================================
function report = patch_1c_sm_car(report, doSave)
    load_system('sm_car');
    changed = false;

    bodyBlk    = 'sm_car/Vehicle/Vehicle/Chassis/Body';
    massBlk    = [bodyBlk '/Body Mass and Inertia'];
    inertiaBlk = [bodyBlk '/Chassis Inertia'];

    % Un-promote chassis_mass & chassis_inertia on Body mask first (so Body Mass
    % and Inertia becomes a zero-mass CG graphic and mass/inertia live on
    % sm_lib/Body Elements/Inertia where both Mass & MOI have Tunable='on').
    mo = Simulink.Mask.get(bodyBlk);
    pCg = mo.getParameter('hp_chassis_cg');
    if ~strcmp(pCg.Tunable, 'on')
        pCg.Tunable = 'on';
        report.changes{end+1} = '[1C] sm_car: Body mask hp_chassis_cg Tunable=on';
        changed = true;
    end
    for pName = {'chassis_mass', 'chassis_inertia'}
        pm = mo.getParameter(pName{1});
        if strcmp(pm.Type, 'promote')
            oldVal    = pm.Value;
            oldPrompt = pm.Prompt;
            pm.Type     = 'edit';
            pm.Value    = oldVal;
            pm.Prompt   = oldPrompt;
            pm.Evaluate = 'on';
            pm.Tunable  = 'on';
            report.changes{end+1} = sprintf('[1C] sm_car: Body mask %s promote->edit (Tunable=on)', pName{1});
            changed = true;
        elseif ~strcmp(pm.Tunable, 'on')
            pm.Tunable = 'on';
            report.changes{end+1} = sprintf('[1C] sm_car: Body mask %s Tunable=on', pName{1});
            changed = true;
        end
    end

    % Keep Spherical Solid as zero-mass CG visual graphic; move mass & inertia
    % to sm_lib/Body Elements/Inertia (the only Body Element whose Mass mask
    % parameter has Tunable='on' when Mass_conf='runtime' in R2026b).
    if ~strcmp(get_param(massBlk, 'Mass'), '0') || ...
       ~strcmp(get_param(massBlk, 'MomentsOfInertia'), '[0 0 0]') || ...
       ~strcmp(get_param(massBlk, 'Mass_conf'), 'compiletime')
        set_param(massBlk, ...
            'InertiaType', 'Custom', ...
            'BasedOnType', 'Mass', ...
            'Mass_conf', 'compiletime', ...
            'MomentsOfInertia_conf', 'compiletime', ...
            'Mass', '0', ...
            'MomentsOfInertia', '[0 0 0]', ...
            'ProductsOfInertia', '[0 0 0]');
        report.changes{end+1} = '[1C] sm_car: Body Mass and Inertia -> zero-mass CG visual graphic';
        changed = true;
    end

    if getSimulinkBlockHandle(inertiaBlk) == -1
        load_system('sm_lib');
        mPos = get_param(massBlk, 'Position');
        add_block('sm_lib/Body Elements/Inertia', inertiaBlk, ...
            'Position', [mPos(1), mPos(4) + 25, mPos(3), mPos(4) + 65], ...
            'Mass', 'chassis_mass', ...
            'MassUnits', 'kg', ...
            'Mass_conf', 'runtime', ...
            'CenterOfMass', '[0 0 0]', ...
            'MomentsOfInertia', 'chassis_inertia', ...
            'MomentsOfInertiaUnits', 'kg*m^2', ...
            'MomentsOfInertia_conf', 'runtime', ...
            'ProductsOfInertia', '[0 0 0]');
        cgPh  = get_param([bodyBlk '/Transform Body CG'], 'PortHandles');
        inPh  = get_param(inertiaBlk, 'PortHandles');
        inPort = [inPh.LConn, inPh.RConn];
        add_line(bodyBlk, cgPh.RConn(1), inPort(1), 'autorouting', 'on');
        report.changes{end+1} = '[1C] sm_car: added Chassis Inertia (sm_lib/Inertia) with runtime Mass & MOI';
        changed = true;
    elseif ~strcmp(get_param(inertiaBlk, 'Mass_conf'), 'runtime') || ...
           ~strcmp(get_param(inertiaBlk, 'MomentsOfInertia_conf'), 'runtime')
        set_param(inertiaBlk, 'Mass_conf', 'runtime', 'MomentsOfInertia_conf', 'runtime');
        report.changes{end+1} = '[1C] sm_car: Chassis Inertia Mass/MOI -> runtime';
        changed = true;
    end

    cgTx = [bodyBlk '/Transform Body CG'];
    if ~strcmp(get_param(cgTx, 'TranslationCartesianOffset_conf'), 'runtime')
        set_param(cgTx, 'TranslationCartesianOffset_conf', 'runtime');
        report.changes{end+1} = '[1C] sm_car: Transform Body CG -> runtime';
        changed = true;
    end

    sensTx = [bodyBlk '/Body Sensor/Transform Sensor Offset'];
    if ~strcmp(get_param(sensTx, 'TranslationCartesianOffset_conf'), 'runtime')
        set_param(sensTx, 'TranslationCartesianOffset_conf', 'runtime');
        report.changes{end+1} = '[1C] sm_car: Body Sensor/Transform Sensor Offset -> runtime';
        changed = true;
    end

    aeroTx = 'sm_car/Vehicle/Vehicle/Chassis/Aero/Transform Center of Pressure';
    if ~strcmp(get_param(aeroTx, 'TranslationCartesianOffset_conf'), 'runtime')
        set_param(aeroTx, 'TranslationCartesianOffset_conf', 'runtime');
        report.changes{end+1} = '[1C] sm_car: Aero Transform Center of Pressure -> runtime';
        changed = true;
    end

    if changed && doSave
        save_system('sm_car');
    end
end

%% ========================================================================
%% Patch 1E: sm_car/Check opt-in Batch Control hook
%% ========================================================================
function report = patch_1e_batch_control(report, doSave)
    load_system('sm_car');
    chk     = 'sm_car/Check';
    sumBlk  = [chk '/Sum'];
    bcSub   = [chk '/Batch Control'];
    bcConst = [chk '/Batch Control Enable'];
    changed = false;

    mo = Simulink.Mask.get(chk);
    if isempty(mo.getParameter('batchCtrlEnable'))
        mo.addParameter('Type', 'edit', ...
            'Name', 'batchCtrlEnable', ...
            'Prompt', 'Batch Control Enable (0=off, 1=on)', ...
            'Value', '0', ...
            'Evaluate', 'on', ...
            'Tunable', 'on');
        report.changes{end+1} = '[1E] sm_car/Check: added mask parameter batchCtrlEnable=0';
        changed = true;
    end

    if numel(get_param(sumBlk, 'Inputs')) < 9
        set_param(sumBlk, 'Inputs', '+++++++++');
        report.changes{end+1} = '[1E] sm_car/Check/Sum: expanded Inputs to 9';
        changed = true;
    end

    needBuildBc = getSimulinkBlockHandle(bcSub) == -1 || getSimulinkBlockHandle(bcConst) == -1;
    if ~needBuildBc
        phBc = get_param(bcSub, 'PortHandles');
        if numel(phBc.Inport) < 4
            needBuildBc = true;
        end
    end

    if needBuildBc
        del_blk_and_lines(bcSub);
        del_blk_and_lines(bcConst);

        sumPos = get_param(sumBlk, 'Position');
        yBase  = sumPos(4) + 50;

        add_block('simulink/Sources/Constant', bcConst, ...
            'Value', 'batchCtrlEnable', ...
            'SampleTime', '0.5', ...
            'OutDataTypeStr', 'double', ...
            'Position', [sumPos(1)-320, yBase+40, sumPos(1)-250, yBase+70]);

        add_block('simulink/Ports & Subsystems/Subsystem', bcSub, ...
            'Position', [sumPos(1)-200, yBase, sumPos(1)-70, yBase+100]);
        Simulink.SubSystem.deleteContents(bcSub);

        add_block('simulink/Sources/In1', [bcSub '/dist'],     'Port', '1', 'Position', [30, 30, 60, 44]);
        add_block('simulink/Sources/In1', [bcSub '/nLap'],     'Port', '2', 'Position', [30, 90, 60, 104]);
        add_block('simulink/Sources/In1', [bcSub '/enable'],   'Port', '3', 'Position', [30, 150, 60, 164]);
        add_block('simulink/Sources/In1', [bcSub '/finalLap'], 'Port', '4', 'Position', [30, 210, 60, 224]);
        add_block('simulink/Sources/Digital Clock', [bcSub '/Clock'], ...
            'SampleTime', '0.5', 'Position', [100, 260, 160, 290]);
        add_block('simulink/Discrete/Zero-Order Hold', [bcSub '/ZOH dist'], ...
            'SampleTime', '0.5', 'Position', [110, 22, 150, 52]);
        add_block('simulink/Discrete/Zero-Order Hold', [bcSub '/ZOH nLap'], ...
            'SampleTime', '0.5', 'Position', [110, 82, 150, 112]);
        add_block('simulink/Discrete/Zero-Order Hold', [bcSub '/ZOH finalLap'], ...
            'SampleTime', '0.5', 'Position', [110, 202, 150, 232]);

        fcnBlk = [bcSub '/BatchControlFcn'];
        add_block('simulink/User-Defined Functions/MATLAB Function', fcnBlk, ...
            'Position', [220, 30, 390, 240]);
        add_block('simulink/Sinks/Out1', [bcSub '/stopOut'], 'Port', '1', 'Position', [450, 128, 480, 142]);

        sf    = sfroot;
        chart = sf.find('-isa', 'Stateflow.EMChart', 'Path', fcnBlk);
        assert(~isempty(chart), 'Could not locate EMChart for %s', fcnBlk);
        chart.Script = batch_control_script();

        add_line(bcSub, 'Clock/1',           'BatchControlFcn/1', 'autorouting', 'on');
        add_line(bcSub, 'dist/1',            'ZOH dist/1',        'autorouting', 'on');
        add_line(bcSub, 'ZOH dist/1',        'BatchControlFcn/2', 'autorouting', 'on');
        add_line(bcSub, 'nLap/1',            'ZOH nLap/1',        'autorouting', 'on');
        add_line(bcSub, 'ZOH nLap/1',        'BatchControlFcn/3', 'autorouting', 'on');
        add_line(bcSub, 'enable/1',          'BatchControlFcn/4', 'autorouting', 'on');
        add_line(bcSub, 'finalLap/1',        'ZOH finalLap/1',    'autorouting', 'on');
        add_line(bcSub, 'ZOH finalLap/1',    'BatchControlFcn/5', 'autorouting', 'on');
        add_line(bcSub, 'BatchControlFcn/1', 'stopOut/1',         'autorouting', 'on');

        add_line(chk, 'Bus Selector1/2',        'Batch Control/1', 'autorouting', 'on');
        add_line(chk, 'Bus Selector1/3',        'Batch Control/2', 'autorouting', 'on');
        add_line(chk, 'Batch Control Enable/1', 'Batch Control/3', 'autorouting', 'on');
        add_line(chk, 'End Laps/1',             'Batch Control/4', 'autorouting', 'on');
        add_line(chk, 'Batch Control/1',        'Sum/9',           'autorouting', 'on');

        report.changes{end+1} = '[1E] sm_car/Check: created and wired Batch Control subsystem (with >= finalLap)';
        changed = true;
    else
        fcnBlk = [bcSub '/BatchControlFcn'];
        sf    = sfroot;
        chart = sf.find('-isa', 'Stateflow.EMChart', 'Path', fcnBlk);
        desiredScript = batch_control_script();
        if ~isempty(chart) && ~strcmp(chart.Script, desiredScript)
            chart.Script = desiredScript;
            report.changes{end+1} = '[1E] sm_car/Check/BatchControlFcn: updated script';
            changed = true;
        end
    end

    if doSave && (changed || strcmp(get_param('sm_car', 'Dirty'), 'on'))
        save_system('sm_car');
    end
end

%% ========================================================================
%% Patch 1D + 1F: Tire_MFMbody.slx
%% ========================================================================
function report = patch_1d_1f_mfmbody(report, doSave)
    load_system('Tire_MFMbody');
    sys     = 'Tire_MFMbody/MFMbody';
    mfBlk   = [sys '/Magic Formula Tire Force and Torque'];
    changed = false;

    set_param('Tire_MFMbody', 'Lock', 'off');
    cLock = onCleanup(@() set_param('Tire_MFMbody', 'Lock', 'on'));

    % --- 1D-a: Mask init TYRESIDE normalization + tire_lmux / tire_lmuy ---
    mo      = Simulink.Mask.get(sys);
    initStr = mo.Initialization;
    if ~contains(initStr, 'TYRESIDE')
        normCode = sprintf([ ...
            '\nif isfield(tire_param, ''MODEL'') && isfield(tire_param.MODEL, ''TYRESIDE'')\n' ...
            '    if strcmpi(strtrim(char(tire_param.MODEL.TYRESIDE)), ''left'')\n' ...
            '        tire_param.MODEL.TYRESIDE = ''Left'';\n' ...
            '    elseif strcmpi(strtrim(char(tire_param.MODEL.TYRESIDE)), ''right'')\n' ...
            '        tire_param.MODEL.TYRESIDE = ''Right'';\n' ...
            '    end\n' ...
            'end\n']);
        newInit = strrep(initStr, 'tire_param = simscape.multibody.tirread(eval(tir_file));', ...
            ['tire_param = simscape.multibody.tirread(eval(tir_file));' normCode]);
        assert(~strcmp(newInit, initStr), ...
            'Could not find tirread anchor in Tire_MFMbody mask initialization.');
        mo.Initialization = newInit;
        report.changes{end+1} = '[1D] Tire_MFMbody: added case-insensitive TYRESIDE normalization';
        changed = true;
    end

    initStr = mo.Initialization;
    if ~contains(initStr, 'tire_lmux')
        addInit = sprintf([ ...
            '\nif isfield(tire_param, ''SCALING_COEFFICIENTS'') && isfield(tire_param.SCALING_COEFFICIENTS, ''LMUX'')\n' ...
            '    tire_lmux = tire_param.SCALING_COEFFICIENTS.LMUX;\n' ...
            'else\n' ...
            '    tire_lmux = 1;\n' ...
            'end\n' ...
            'if isfield(tire_param, ''SCALING_COEFFICIENTS'') && isfield(tire_param.SCALING_COEFFICIENTS, ''LMUY'')\n' ...
            '    tire_lmuy = tire_param.SCALING_COEFFICIENTS.LMUY;\n' ...
            'else\n' ...
            '    tire_lmuy = 1;\n' ...
            'end\n']);
        mo.Initialization = [initStr addInit];
        report.changes{end+1} = '[1D] Tire_MFMbody: exposed tire_lmux / tire_lmuy in mask init';
        changed = true;
    end

    % --- 1D-b: Wire RdBus.TyreScaling [muX, muY] -> LMUX / LMUY PS inputs ---
    if ~strcmp(get_param(mfBlk, 'ScalingCoefficientLMUXMode'), 'ProvidedByInput') || ...
       ~strcmp(get_param(mfBlk, 'ScalingCoefficientLMUYMode'), 'ProvidedByInput')
        set_param(mfBlk, ...
            'ScalingCoefficientLMUXMode', 'ProvidedByInput', ...
            'ScalingCoefficientLMUYMode', 'ProvidedByInput');

        phAfter = get_param(mfBlk, 'PortHandles');
        unconnL = [];
        for i = 1:numel(phAfter.LConn)
            if get_param(phAfter.LConn(i), 'Line') == -1
                unconnL(end+1) = phAfter.LConn(i); %#ok<AGROW>
            end
        end
        assert(numel(unconnL) == 2, 'Expected 2 unconnected LConn ports (LMUX, LMUY), got %d.', numel(unconnL));
        p1 = get_param(unconnL(1), 'Position');
        p2 = get_param(unconnL(2), 'Position');
        if p1(2) > p2(2), unconnL = fliplr(unconnL); end

        del_blk_and_lines([sys '/Terminator1']);

        selPos = get_param([sys '/Selector'], 'Position');
        x0 = selPos(3) + 40;
        y0 = selPos(2);

        add_block('simulink/Signal Routing/Demux', [sys '/Demux MuScale'], ...
            'Outputs', '2', 'Position', [x0, y0, x0+10, y0+50]);
        add_block('simulink/Math Operations/Gain', [sys '/Gain LMUX'], ...
            'Gain', 'tire_lmux', 'Position', [x0+40, y0-5, x0+95, y0+20]);
        add_block('simulink/Math Operations/Gain', [sys '/Gain LMUY'], ...
            'Gain', 'tire_lmuy', 'Position', [x0+40, y0+30, x0+95, y0+55]);
        spsXBlk = [sys '/Simulink-PS Converter LMUX'];
        spsYBlk = [sys '/Simulink-PS Converter LMUY'];
        add_block('nesl_utility/Simulink-PS Converter', spsXBlk, ...
            'Position', [x0+125, y0-5, x0+155, y0+20]);
        add_block('nesl_utility/Simulink-PS Converter', spsYBlk, ...
            'Position', [x0+125, y0+30, x0+155, y0+55]);

        add_line(sys, 'Selector/1',      'Demux MuScale/1',              'autorouting', 'on');
        add_line(sys, 'Demux MuScale/1', 'Gain LMUX/1',                  'autorouting', 'on');
        add_line(sys, 'Demux MuScale/2', 'Gain LMUY/1',                  'autorouting', 'on');
        add_line(sys, 'Gain LMUX/1',     'Simulink-PS Converter LMUX/1', 'autorouting', 'on');
        add_line(sys, 'Gain LMUY/1',     'Simulink-PS Converter LMUY/1', 'autorouting', 'on');

        spsXPh = get_param(spsXBlk, 'PortHandles');
        spsYPh = get_param(spsYBlk, 'PortHandles');
        add_line(sys, spsXPh.RConn(1), unconnL(1), 'autorouting', 'on');
        add_line(sys, spsYPh.RConn(1), unconnL(2), 'autorouting', 'on');

        report.changes{end+1} = '[1D] Tire_MFMbody: wired RdBus.TyreScaling -> LMUX/LMUY PS inputs';
        changed = true;
    end

    % --- 1F: Align OutBus elements (mLR->r_l, mER->r_eff; drop mFR/mDef) ---
    need1F = strcmp(get_param(mfBlk, 'SenseFreeRadius'), 'on') || ...
             strcmp(get_param(mfBlk, 'SenseRadialDeflection'), 'on') || ...
             getSimulinkBlockHandle([sys '/Out Bus Element15']) ~= -1 || ...
             getSimulinkBlockHandle([sys '/Out Bus Element18']) ~= -1;
    if need1F
        del_blk_and_lines([sys '/Out Bus Element15']);
        del_blk_and_lines([sys '/PS-Simulink Converter5']);
        del_blk_and_lines([sys '/Out Bus Element18']);
        del_blk_and_lines([sys '/PS-Simulink Converter8']);

        for cName = {'PS-Simulink Converter6', 'PS-Simulink Converter7'}
            cPh = get_param([sys '/' cName{1}], 'PortHandles');
            for k = 1:numel(cPh.LConn)
                ln = get_param(cPh.LConn(k), 'Line');
                if ln ~= -1, try delete_line(ln); catch, end; end
            end
        end

        set_param(mfBlk, 'SenseFreeRadius', 'off', 'SenseRadialDeflection', 'off');

        phMf = get_param(mfBlk, 'PortHandles');
        unconnR = [];
        for i = 1:numel(phMf.RConn)
            if get_param(phMf.RConn(i), 'Line') == -1
                unconnR(end+1) = phMf.RConn(i); %#ok<AGROW>
            end
        end
        assert(numel(unconnR) == 2, 'Expected 2 unconnected RConn ports (LoadedRadius, EffRollingRadius), got %d.', numel(unconnR));
        p1 = get_param(unconnR(1), 'Position');
        p2 = get_param(unconnR(2), 'Position');
        if p1(2) > p2(2), unconnR = fliplr(unconnR); end

        c6Ph = get_param([sys '/PS-Simulink Converter6'], 'PortHandles');
        c7Ph = get_param([sys '/PS-Simulink Converter7'], 'PortHandles');
        add_line(sys, unconnR(1), c6Ph.LConn(1), 'autorouting', 'on');
        add_line(sys, unconnR(2), c7Ph.LConn(1), 'autorouting', 'on');

        set_param([sys '/Out Bus Element16'], 'Element', 'r_l');
        set_param([sys '/Out Bus Element17'], 'Element', 'r_eff');

        report.changes{end+1} = '[1F] Tire_MFMbody: aligned OutBus elements (r_eff, r_l) with sm_car_outbus.sldd';
        changed = true;
    else
        if getSimulinkBlockHandle([sys '/Out Bus Element16']) ~= -1 && ...
                ~strcmp(get_param([sys '/Out Bus Element16'], 'Element'), 'r_l')
            set_param([sys '/Out Bus Element16'], 'Element', 'r_l');
            changed = true;
        end
        if getSimulinkBlockHandle([sys '/Out Bus Element17']) ~= -1 && ...
                ~strcmp(get_param([sys '/Out Bus Element17'], 'Element'), 'r_eff')
            set_param([sys '/Out Bus Element17'], 'Element', 'r_eff');
            changed = true;
        end
    end

    clear cLock;
    if changed && doSave
        save_system('Tire_MFMbody');
    end
end

%% ========================================================================
%% Verification helper (read-only)
%% ========================================================================
function report = verify_all(report)
    load_system('Body_Utilities');
    load_system('sm_car');
    load_system('Tire_MFMbody');

    inertiaBlk = 'sm_car/Vehicle/Vehicle/Chassis/Body/Chassis Inertia';
    hasInertia = getSimulinkBlockHandle(inertiaBlk) ~= -1;
    massTunableOk = false;
    if hasInertia
        moI = Simulink.Mask.get(inertiaBlk);
        massTunableOk = strcmp(moI.getParameter('Mass').Tunable, 'on') && ...
                        strcmp(get_param(inertiaBlk, 'Mass_conf'), 'runtime') && ...
                        strcmp(get_param(inertiaBlk, 'MomentsOfInertia_conf'), 'runtime');
    end

    moTire = Simulink.Mask.get('Tire_MFMbody/MFMbody');
    tireInitOk = ~isempty(moTire) && contains(moTire.Initialization, 'TYRESIDE') && ...
                 contains(moTire.Initialization, 'tire_lmux') && contains(moTire.Initialization, 'tire_lmuy');

    moChk = Simulink.Mask.get('sm_car/Check');
    chkMaskOk = ~isempty(moChk) && any(strcmp({moChk.Parameters.Name}, 'batchCtrlEnable')) && ...
                numel(get_param('sm_car/Check/Sum', 'Inputs')) >= 9;

    bcBlkOk = getSimulinkBlockHandle('sm_car/Check/Batch Control') ~= -1;
    if bcBlkOk
        phBcV = get_param('sm_car/Check/Batch Control', 'PortHandles');
        bcBlkOk = numel(phBcV.Inport) >= 4;
    end
    bcScriptOk = false;
    try
        sf = sfroot;
        ch = sf.find('-isa', 'Stateflow.EMChart', 'Path', 'sm_car/Check/Batch Control/BatchControlFcn');
        bcScriptOk = ~isempty(ch) && strcmp(ch.Script, batch_control_script());
    catch
    end

    checks = {
        '1C Body_Utilities sCG runtime',  strcmp(get_param('Body_Utilities/Body Sensor/Transform Sensor Offset', 'TranslationCartesianOffset_conf'), 'runtime')
        '1C sm_car Body Visual Zero-Mass', strcmp(get_param('sm_car/Vehicle/Vehicle/Chassis/Body/Body Mass and Inertia', 'Mass'), '0')
        '1C sm_car Chassis Inertia Mass/MOI runtime+tunable', massTunableOk
        '1C sm_car Body sCG runtime',     strcmp(get_param('sm_car/Vehicle/Vehicle/Chassis/Body/Transform Body CG', 'TranslationCartesianOffset_conf'), 'runtime')
        '1C sm_car Aero CoP runtime',     strcmp(get_param('sm_car/Vehicle/Vehicle/Chassis/Aero/Transform Center of Pressure', 'TranslationCartesianOffset_conf'), 'runtime')
        '1D MFMbody TYRESIDE & lmux/lmuy', tireInitOk
        '1D MFMbody LMUX ProvidedByInput', strcmp(get_param('Tire_MFMbody/MFMbody/Magic Formula Tire Force and Torque', 'ScalingCoefficientLMUXMode'), 'ProvidedByInput')
        '1D MFMbody LMUY ProvidedByInput', strcmp(get_param('Tire_MFMbody/MFMbody/Magic Formula Tire Force and Torque', 'ScalingCoefficientLMUYMode'), 'ProvidedByInput')
        '1E sm_car/Check mask & Sum(9)',  chkMaskOk
        '1E sm_car/Check Batch Control (4 in)', bcBlkOk
        '1E BatchControlFcn script sync', bcScriptOk
        '1F MFMbody r_l element',         strcmp(get_param('Tire_MFMbody/MFMbody/Out Bus Element16', 'Element'), 'r_l')
        '1F MFMbody r_eff element',       strcmp(get_param('Tire_MFMbody/MFMbody/Out Bus Element17', 'Element'), 'r_eff')
    };
    for i = 1:size(checks, 1)
        ok = checks{i, 2};
        tag = 'PASS'; if ~ok, tag = 'FAIL'; report.ok = false; end
        msg = sprintf('[%s] %s', tag, checks{i, 1});
        report.notes{end+1} = msg;
        fprintf('  %s\n', msg);
    end
end

function s = batch_control_script()
    s = strjoin({ ...
        'function stopOut = BatchControlFcn(t, dist, nLap, enable, finalLap)', ...
        '%#codegen', ...
        'persistent lapAtRequest lapBase', ...
        '', ...
        'stopOut = 0;', ...
        'if enable < 0.5', ...
        '    return;', ...
        'end', ...
        '', ...
        'if isempty(lapAtRequest) || t <= 0', ...
        '    lapAtRequest = -1;', ...
        '    lapBase      = -1;', ...
        'end', ...
        '', ...
        'if lapBase < 0 && t >= 5.0', ...
        '    if nLap < 9999', ...
        '        lapBase = nLap;', ...
        '    else', ...
        '        lapBase = 0;', ...
        '    end', ...
        'end', ...
        '', ...
        'fid = fopen(''progress.json'', ''w'');', ...
        'if fid ~= -1', ...
        '    fprintf(fid, ''{"t":%.3f,"dist":%.3f,"nLap":%.0f}\n'', t, dist, nLap);', ...
        '    fclose(fid);', ...
        'end', ...
        '', ...
        'fNow = fopen(''stop_now.flag'', ''r'');', ...
        'if fNow ~= -1', ...
        '    fclose(fNow);', ...
        '    stopOut = 1;', ...
        '    return;', ...
        'end', ...
        'fNowP = fopen(''../stop_now.flag'', ''r'');', ...
        'if fNowP ~= -1', ...
        '    fclose(fNowP);', ...
        '    stopOut = 1;', ...
        '    return;', ...
        'end', ...
        '', ...
        'if lapAtRequest < 0 && t >= 5.0', ...
        '    fLap = fopen(''stop_lap.flag'', ''r'');', ...
        '    if fLap ~= -1', ...
        '        fclose(fLap);', ...
        '        lapAtRequest = nLap;', ...
        '    else', ...
        '        fLapP = fopen(''../stop_lap.flag'', ''r'');', ...
        '        if fLapP ~= -1', ...
        '            fclose(fLapP);', ...
        '            lapAtRequest = nLap;', ...
        '        end', ...
        '    end', ...
        'end', ...
        'if lapAtRequest >= 0 && nLap > lapAtRequest', ...
        '    stopOut = 1;', ...
        '    return;', ...
        'end', ...
        '', ...
        'if lapBase >= 0 && finalLap >= 1 && finalLap < 9999 && nLap < 9999', ...
        '    if (nLap - lapBase) >= finalLap', ...
        '        stopOut = 1;', ...
        '    end', ...
        'end', ...
        'end'}, newline);
end

function del_blk_and_lines(bPath)
    if getSimulinkBlockHandle(bPath) == -1, return; end
    ph = get_param(bPath, 'PortHandles');
    allP = [ph.Inport, ph.Outport, ph.LConn, ph.RConn];
    for k = 1:numel(allP)
        ln = get_param(allP(k), 'Line');
        if ln ~= -1
            try delete_line(ln); catch, end
        end
    end
    delete_block(bPath);
end

function cleanup_slx_backups(tStart)
    targets = { ...
        which('sm_car.slx'), ...
        which('Body_Utilities.slx'), ...
        which('Tire_MFMbody.slx')};
    for i = 1:numel(targets)
        p = targets{i};
        if isempty(p), continue; end
        d = dir([p '.r20*']);
        for k = 1:numel(d)
            % Only remove backup files newly created during this save (never upstream-tracked older backups)
            if d(k).datenum >= tStart
                try delete(fullfile(d(k).folder, d(k).name)); catch, end
            end
        end
    end
end

function val = get_opt(s, name, defaultVal)
    if isstruct(s) && isfield(s, name) && ~isempty(s.(name))
        val = s.(name);
    else
        val = defaultVal;
    end
end

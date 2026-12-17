function results = run_experiments(opts)
%RUN_EXPERIMENTS Unified humanoid locomotion, balance, compliance & scaling suite.
%   results = run_experiments() runs all 6 benchmark experiments in pure-MATLAB
%   reduced-order mode ('Mode','reduced') and saves structured artifacts
%   under results/.
%
%   results = run_experiments('Mode','simulink') executes the exact same
%   experiment suite against models/humanoid_gsc_sim.slx in licensed
%   MATLAB Online.
%
%   Name-Value Arguments:
%     Mode        - "reduced" (default, base MATLAB) | "simulink" (Simscape/Simulink)
%     ModelName   - Simulink model name for 'simulink' mode (default "humanoid_gsc_sim")
%     SaveResults - Save .mat & summary JSON under OutputDir (default true)
%     OutputDir   - Output directory (default <repoRoot>/results)
%     MaxOptEval  - Max evaluations for optimizeGains (default 150)
%     SavePlots   - Generate summary PNG plots if true (default false)

arguments
    opts.Mode (1,1) string {mustBeMember(opts.Mode, ["reduced", "simulink"])} = "reduced"
    opts.ModelName (1,1) string = "humanoid_gsc_sim"
    opts.SaveResults (1,1) logical = true
    opts.OutputDir (1,1) string = ""
    opts.MaxOptEval (1,1) double {mustBePositive, mustBeInteger} = 150
    opts.SimMaxOptEval (1,1) double {mustBePositive, mustBeInteger} = 15
    opts.SimAccel (1,1) logical = true
    opts.SavePlots (1,1) logical = false
end

thisDir  = fileparts(mfilename('fullpath'));
repoRoot = fileparts(thisDir);
addpath(thisDir);
if strlength(opts.OutputDir) == 0
    outDir = fullfile(repoRoot, 'results');
else
    outDir = char(opts.OutputDir);
end
if opts.SaveResults && ~exist(outDir, 'dir')
    mkdir(outDir);
end

if opts.Mode == "simulink"
    mdlDir = fullfile(repoRoot, 'models');
    refDir = fullfile(repoRoot, 'reference_example');
    if exist(mdlDir, 'dir'), addpath(mdlDir); end
    if exist(refDir, 'dir'), addpath(refDir); end
    tmpSimCache = tempname;
    mkdir(tmpSimCache);
    Simulink.fileGenControl('set', 'CacheFolder', tmpSimCache, 'CodeGenFolder', tmpSimCache);
    cacheCleanup = onCleanup(@() cleanupSimCache(tmpSimCache));
    if ~bdIsLoaded(opts.ModelName)
        load_system(opts.ModelName);
    end
    set_param(char(opts.ModelName), 'SimMechanicsOpenEditorOnUpdate', 'off');
    assignin('base', 'cfg', humanoid.RobotConfig());
    [opts.rlW6, opts.rlW10] = loadSimRlWeights(mdlDir);
    if ~isempty(opts.rlW10)
        assignin('base', 'rlWeights', opts.rlW10);
    end
end

tAll = tic;
fprintf('========================================================================\n');
fprintf(' Humanoid GSC 2026 Experiment Suite (Mode = %s)\n', opts.Mode);
fprintf('========================================================================\n');

%% Experiment 1: Task Execution (WALK -> STOPPING -> CROUCH -> RECOVER)
fprintf('\n[Exp 1] Task Execution (WALK -> STOPPING -> CROUCH -> RECOVER)\n');
exp1 = runTaskExecutionExp(opts);

%% Experiment 2: Control Architecture Comparison
fprintf('\n[Exp 2] Control Architecture Comparison (4 Modes x Nominal/Noise/Push)\n');
exp2 = runArchitectureComparisonExp(opts);

%% Experiment 3: Balance & Push-Recovery Margin Sweep (6-DOF vs 10-DOF)
fprintf('\n[Exp 3] Push-Recovery Margin Sweep (6-DOF vs 10-DOF Roll)\n');
exp3 = runPushMarginExp(opts);

%% Experiment 4: Mechanical Compliance & SEA Stiffness Sweep
fprintf('\n[Exp 4] Mechanical Compliance & SEA Stiffness Study\n');
exp4 = runComplianceExp(opts);

%% Experiment 5: Froude Scaling & Foot Geometry Sweep
fprintf('\n[Exp 5] Froude Scaling & Foot Geometry Sweep\n');
exp5 = runScalingAndFootExp(opts);

%% Experiment 6: Gain & SEA Optimization
fprintf('\n[Exp 6] Gain & SEA Stiffness Optimization (%s mode)\n', opts.Mode);
exp6 = runOptimizationExp(opts);

elapsed_s = toc(tAll);
fprintf('\n========================================================================\n');
fprintf(' Completed all 6 experiments in %.2f s (Mode = %s)\n', elapsed_s, opts.Mode);
fprintf('========================================================================\n');

results = struct( ...
    'mode',         opts.Mode, ...
    'timestamp',    string(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), ...
    'elapsed_s',    elapsed_s, ...
    'taskExecution', exp1, ...
    'architectures', exp2, ...
    'pushMargin',    exp3, ...
    'compliance',    exp4, ...
    'scalingFoot',   exp5, ...
    'optimization',  exp6);

if opts.SaveResults
    matFile  = fullfile(outDir, sprintf('experiment_results_%s.mat', opts.Mode));
    jsonFile = fullfile(outDir, sprintf('experiment_summary_%s.json', opts.Mode));
    save(matFile, 'results');
    fid = fopen(jsonFile, 'w');
    if fid ~= -1
        fprintf(fid, '%s\n', jsonencode(results, 'PrettyPrint', true));
        fclose(fid);
    end
    fprintf('Saved results:\n  %s\n  %s\n', matFile, jsonFile);
end

if opts.SavePlots
    generateSummaryPlots(results, outDir);
end

end

%% ========================================================================
function [m, simOut] = evalConfig(cfg, opts)
    if opts.Mode == "reduced"
        simOut = humanoid.simulateReducedOrder(cfg);
    else
        simIn = Simulink.SimulationInput(char(opts.ModelName));
        simIn = simIn.setVariable('cfg', cfg);
        simIn = simIn.setVariable('params', cfg);
        if cfg.dofs.enableRoll > 0.5 && isfield(opts, 'rlW10') && ~isempty(opts.rlW10)
            simIn = simIn.setVariable('rlWeights', opts.rlW10);
        elseif isfield(opts, 'rlW6') && ~isempty(opts.rlW6)
            simIn = simIn.setVariable('rlWeights', opts.rlW6);
        end
        simIn = simIn.setModelParameter('StopTime', num2str(cfg.simulation.Tf), ...
            'SimMechanicsOpenEditorOnUpdate', 'off');
        if opts.SimAccel
            simIn = simIn.setModelParameter('SimulationMode', 'accelerator');
            try
                simOut = sim(simIn);
            catch
                simIn = simIn.setModelParameter('SimulationMode', 'normal');
                simOut = sim(simIn);
            end
        else
            simOut = sim(simIn);
        end
    end
    m = humanoid.computeMetrics(simOut, cfg);
end

%% ========================================================================
function [w6, w10] = loadSimRlWeights(mdlDir)
    w6 = [];
    w10 = [];
    f6 = fullfile(mdlDir, 'rl_actor_weights.mat');
    f10 = fullfile(mdlDir, 'rl_actor_10dof_weights.mat');
    if exist(f6, 'file')
        s6 = load(f6, 'rlWeights');
        if isfield(s6, 'rlWeights')
            w6 = pickRlFields(s6.rlWeights);
        end
    end
    if exist(f10, 'file')
        s10 = load(f10, 'rlWeights');
        if isfield(s10, 'rlWeights')
            w10 = pickRlFields(s10.rlWeights);
        end
    end
end

function w = pickRlFields(src)
    w = struct('W1', src.W1, 'b1', src.b1, ...
               'W2', src.W2, 'b2', src.b2, ...
               'W3', src.W3, 'b3', src.b3);
end

function cleanupSimCache(cacheDir)
    try Simulink.fileGenControl('reset'); catch, end
    try
        if exist(cacheDir, 'dir')
            rmdir(cacheDir, 's');
        end
    catch
    end
end

%% ========================================================================
function exp1 = runTaskExecutionExp(opts)
    actModes = {'Ideal', 'DC_Motor', 'SEA_Compliant'};
    sfFlags  = [false, true];
    rows = [];
    for a = 1:numel(actModes)
        for sf = sfFlags
            cfg = humanoid.RobotConfig( ...
                'archMode', 'Nested_Balance_CPG', ...
                'enableRoll', true, ...
                'actuatorMode', actModes{a}, ...
                'enableStateflowTask', sf, ...
                'Tf', 20.0);
            [m, simOut] = evalConfig(cfg, opts);

            [ts, tTs] = extractSignalTimeAndVec(simOut, 'taskState');
            [dz, tDz] = extractSignalTimeAndVec(simOut, 'verticalDisplacement');
            if ~isempty(dz) && ~isempty(tTs) && numel(dz) ~= numel(ts) && numel(tDz) == numel(dz) && numel(tDz) >= 2
                [tDzU, uniqDz] = unique(tDz(:), 'stable');
                dz = interp1(tDzU, dz(uniqDz), tTs(:), 'linear', 'extrap');
            end
            statesVisited = unique(round(ts(:)).', 'stable');
            if any(round(ts) == 3) && numel(dz) == numel(ts)
                crouchMinDz = min(dz(round(ts) == 3));
            else
                crouchMinDz = NaN;
            end
            if isfield(simOut, 'meta') && isfield(simOut.meta, 'torsoVelocity')
                vy = simOut.meta.torsoVelocity(:, 2);
                tVy = simOut.tout(:);
            else
                [yFwd, tFwd] = extractSignalTimeAndVec(simOut, 'forwardPosition');
                if numel(yFwd) >= 2 && numel(tFwd) == numel(yFwd)
                    if ~isempty(tTs) && numel(tTs) == numel(ts) && numel(tTs) ~= numel(tFwd)
                        [tFwdU, uniqIdx] = unique(tFwd(:), 'stable');
                        yFwdTs = interp1(tFwdU, yFwd(uniqIdx), tTs(:), 'linear', 'extrap');
                        vy  = gradient(yFwdTs(:), tTs(:));
                        tVy = tTs(:);
                    else
                        vy  = gradient(yFwd(:), tFwd(:));
                        tVy = tFwd(:);
                    end
                else
                    vy  = [];
                    tVy = [];
                end
            end
            if ~isempty(vy) && numel(ts) == numel(vy)
                idxStop = find(round(ts) == 2, 1, 'last');
                if isempty(idxStop)
                    stopEndVy = NaN;
                else
                    stopEndVy = vy(idxStop);
                end
                recIdx = (tVy > 14.0);
                if any(recIdx)
                    recoverMeanVy = mean(vy(recIdx));
                else
                    recoverMeanVy = NaN;
                end
            else
                stopEndVy = NaN;
                recoverMeanVy = NaN;
            end

            row = struct( ...
                'actuatorMode',  string(actModes{a}), ...
                'stateflowOn',   sf, ...
                'statesVisited', statesVisited, ...
                'crouchMinDz_m', crouchMinDz, ...
                'stopEndVy_mps', stopEndVy, ...
                'recoverVy_mps', recoverMeanVy, ...
                'metrics',       m);
            rows = [rows; row]; %#ok<AGROW>
            fprintf('  %-14s SF=%d | t=%.2f dist=%.2f mCoT=%.3f eCoT=%.3f minDz=%.3f states=[%s] fell=%d\n', ...
                actModes{a}, sf, m.survivalTime_s, m.distance_m, m.mechCoT, m.elecCoT, ...
                crouchMinDz, num2str(statesVisited), m.fell);
        end
    end
    exp1 = struct('trials', rows);
end

%% ========================================================================
function exp2 = runArchitectureComparisonExp(opts)
    archs = {'CPG_OpenLoop', 'Nested_Balance_CPG', 'RL_Policy', 'Hybrid_RL_Nested'};
    cases = { ...
        struct('label', "Nominal",       'noise', false, 'pushFx', 0.0), ...
        struct('label', "Noisy",         'noise', true,  'pushFx', 0.0), ...
        struct('label', "Noisy_Push150", 'noise', true,  'pushFx', 150.0)};
    rows = [];
    for c = 1:numel(cases)
        cs = cases{c};
        for a = 1:numel(archs)
            cfg = humanoid.RobotConfig( ...
                'archMode', archs{a}, ...
                'enableRoll', true, ...
                'actuatorMode', 'Ideal', ...
                'enableNoise', cs.noise, ...
                'pushFx', cs.pushFx, ...
                'pushTime', 5.0, ...
                'pushDuration', 0.2, ...
                'Tf', 20.0);
            m = evalConfig(cfg, opts);
            row = struct( ...
                'scenario', cs.label, ...
                'archMode', string(archs{a}), ...
                'metrics',  m);
            rows = [rows; row]; %#ok<AGROW>
            fprintf('  %-13s | %-18s | t=%.2f v=%.2f mCoT=%.3f rmsP=%.2f rmsR=%.2f maxLat=%.3f fell=%d (%s)\n', ...
                cs.label, archs{a}, m.survivalTime_s, m.meanSpeed_mps, m.mechCoT, ...
                m.rmsPitch_deg, m.rmsRoll_deg, m.maxLateral_m, m.fell, m.stopReason);
        end
    end
    exp2 = struct('trials', rows);

    % Multi-seed RL_Policy robustness (Noisy & Noisy+Push150) + AdaptiveOscillator CPG check
    rlSeeds = [1, 7, 42, 107, 2026];
    rlSeedRows = [];
    for sd = rlSeeds
        cR = humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, ...
            'actuatorMode', 'Ideal', 'enableNoise', true, 'Tf', 20.0);
        cR.sensors.noiseSeed = sd;
        mNoisy = evalConfig(cR, opts);

        cRP = humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, ...
            'actuatorMode', 'Ideal', 'enableNoise', true, ...
            'pushFx', 150.0, 'pushTime', 5.0, 'pushDuration', 0.2, 'Tf', 20.0);
        cRP.sensors.noiseSeed = sd;
        mPush = evalConfig(cRP, opts);

        rlSeedRows = [rlSeedRows; struct('seed', sd, 'noisyMetrics', mNoisy, 'noisyPushMetrics', mPush)]; %#ok<AGROW>
        fprintf('  RL_MultiSeed=%4d | Noisy t=%.2f fell=%d | Noisy+P150 t=%.2f fell=%d\n', ...
            sd, mNoisy.survivalTime_s, mNoisy.fell, mPush.survivalTime_s, mPush.fell);
    end

    cAdp = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'cpgMode', 'AdaptiveOscillator', ...
        'enableRoll', true, 'actuatorMode', 'Ideal', 'enableNoise', true, ...
        'pushFx', 150.0, 'pushTime', 5.0, 'pushDuration', 0.2, 'Tf', 15.0);
    mAdp = evalConfig(cAdp, opts);
    fprintf('  AdaptiveOscillator| Noisy_Push150 | t=%.2f mCoT=%.3f rmsR=%.2f fell=%d\n', ...
        mAdp.survivalTime_s, mAdp.mechCoT, mAdp.rmsRoll_deg, mAdp.fell);

    exp2.rlMultiSeed = rlSeedRows;
    exp2.adaptiveOscillator = mAdp;
end

%% ========================================================================
function exp3 = runPushMarginExp(opts)
    pushForces = [0, 25, 50, 100, 150, 200, 300, 400, 500, 600, 700, 800];
    pushDur    = 0.2;
    rows6  = [];
    rows10 = [];
    crit6  = 0.0;
    crit10 = 0.0;

    for er = [false, true]
        for fx = pushForces
            cfg = humanoid.RobotConfig( ...
                'archMode', 'Nested_Balance_CPG', ...
                'enableRoll', er, ...
                'actuatorMode', 'Ideal', ...
                'pushFx', fx, ...
                'pushTime', 5.0, ...
                'pushDuration', pushDur, ...
                'Tf', 15.0);
            m = evalConfig(cfg, opts);
            row = struct('enableRoll', er, 'pushFx_N', fx, 'impulse_Ns', fx * pushDur, 'metrics', m);
            if ~er
                rows6 = [rows6; row]; %#ok<AGROW>
                if ~m.fell, crit6 = fx; end
            else
                rows10 = [rows10; row]; %#ok<AGROW>
                if ~m.fell, crit10 = fx; end
            end
            fprintf('  roll=%d Fx=%3d N (J=%5.1f Ns) | t=%.2f maxLat=%.3f rmsR=%.2f fell=%d (%s)\n', ...
                er, fx, fx*pushDur, m.survivalTime_s, m.maxLateral_m, m.rmsRoll_deg, m.fell, m.stopReason);
        end
    end
    fprintf('  Critical surviving lateral push: 6-DOF = %.0f N (%.1f Ns) vs 10-DOF = %.0f N (%.1f Ns)\n', ...
        crit6, crit6 * pushDur, crit10, crit10 * pushDur);

    exp3 = struct( ...
        'pushForces_N',    pushForces, ...
        'pushDuration_s',  pushDur, ...
        'critPush6DOF_N',  crit6, ...
        'critPush10DOF_N', crit10, ...
        'trials6DOF',      rows6, ...
        'trials10DOF',     rows10);
end

%% ========================================================================
function exp4 = runComplianceExp(opts)
    actModes = {'Ideal', 'DC_Motor', 'SEA_Compliant', 'VSA_Compliant', 'Hydraulic', 'Pneumatic_McKibben'};
    actRows  = [];
    for fx = [0, 250, 350]
        for a = 1:numel(actModes)
            % Keep legacy 3-actuator sweep at Fx=[0, 350] plus full 6-actuator sweep at Fx=[0, 250]
            if fx == 350 && a > 3
                continue;
            end
            cfg = humanoid.RobotConfig( ...
                'archMode', 'Nested_Balance_CPG', ...
                'enableRoll', true, ...
                'actuatorMode', actModes{a}, ...
                'pushFx', fx, ...
                'pushTime', 5.0, ...
                'pushDuration', 0.2, ...
                'Tf', 15.0);
            m = evalConfig(cfg, opts);
            row = struct( ...
                'actuatorMode', string(actModes{a}), ...
                'pushFx_N',     fx, ...
                'maxTorque_Nm', m.peakTorque_Nm, ...
                'metrics',      m);
            actRows = [actRows; row]; %#ok<AGROW>
            fprintf('  %-18s Fx=%3d | t=%.2f mCoT=%.3f eCoT=%.3f pkTau=%.1f zmpMin=%.4f fell=%d\n', ...
                actModes{a}, fx, m.survivalTime_s, m.mechCoT, m.elecCoT, m.peakTorque_Nm, m.zmpMarginMin_m, m.fell);
        end
    end

    % Dedicated 6-actuator comparison table (NoPush & Push250)
    allActRows = [];
    for fx = [0, 250]
        for a = 1:numel(actModes)
            mask = arrayfun(@(r) r.actuatorMode == string(actModes{a}) && r.pushFx_N == fx, actRows);
            rMatch = actRows(find(mask, 1));
            allActRows = [allActRows; struct( ...
                'actuatorMode',   string(actModes{a}), ...
                'pushFx_N',       fx, ...
                'survivalTime_s', rMatch.metrics.survivalTime_s, ...
                'mechCoT',        rMatch.metrics.mechCoT, ...
                'elecCoT',        rMatch.metrics.elecCoT, ...
                'zmpMarginMin_m', rMatch.metrics.zmpMarginMin_m, ...
                'maxTorque_Nm',   rMatch.metrics.peakTorque_Nm, ...
                'fell',           rMatch.metrics.fell)]; %#ok<AGROW>
        end
    end

    kScales = [0.20, 0.35, 0.50, 0.75, 1.00, 1.25, 1.50, 2.00, 2.50];
    seaRows = [];
    for ks = kScales
        cfg = humanoid.RobotConfig( ...
            'archMode', 'Nested_Balance_CPG', ...
            'enableRoll', true, ...
            'actuatorMode', 'SEA_Compliant', ...
            'seaStiffness', 350.0 * ks, ...
            'pushFx', 350.0, ...
            'pushTime', 5.0, ...
            'pushDuration', 0.2, ...
            'Tf', 15.0);
        m = evalConfig(cfg, opts);
        row = struct('seaStiffnessScale', ks, 'seaStiffness_NmPerRad', cfg.actuator.seaStiffness, 'metrics', m);
        seaRows = [seaRows; row]; %#ok<AGROW>
        fprintf('  SEA kScale=%.2f (K=%.1f) | t=%.2f mCoT=%.3f eCoT=%.3f rmsR=%.2f pkI=%.1f fell=%d\n', ...
            ks, cfg.actuator.seaStiffness, m.survivalTime_s, m.mechCoT, m.elecCoT, m.rmsRoll_deg, m.peakCurrent_A, m.fell);
    end

    exp4 = struct('actuatorComparison', actRows, 'allActuatorsSummary', allActRows, 'seaStiffnessSweep', seaRows);
end

%% ========================================================================
function exp5 = runScalingAndFootExp(opts)
    scales = [0.50, 0.75, 1.00, 1.25, 1.50];
    scaleRows = [];
    fprintf('  -- Froude Scaling Sweep (Tf=20*sqrt(s), Fx=200*s^3) --\n');
    for s = scales
        cfg = humanoid.RobotConfig( ...
            'scale', s, ...
            'archMode', 'Nested_Balance_CPG', ...
            'enableRoll', true, ...
            'actuatorMode', 'Ideal', ...
            'pushFx', 200.0 * (s^3), ...
            'pushTime', 5.0 * sqrt(s), ...
            'pushDuration', 0.2 * sqrt(s), ...
            'Tf', 20.0 * sqrt(s));
        m = evalConfig(cfg, opts);
        row = struct( ...
            'scale',          s, ...
            'normTime',       m.survivalTime_s / sqrt(s), ...
            'normDistance',   m.distance_m / s, ...
            'froudeSpeed',    m.meanSpeed_mps / sqrt(s), ...
            'normMaxLateral', m.maxLateral_m / s, ...
            'metrics',        m);
        scaleRows = [scaleRows; row]; %#ok<AGROW>
        fprintf('  s=%.2f | t/rt=%.2f dist/s=%.2f v/rt=%.3f mCoT=%.3f maxLat/s=%.3f rmsP=%.2f rmsR=%.2f fell=%d\n', ...
            s, row.normTime, row.normDistance, row.froudeSpeed, m.mechCoT, row.normMaxLateral, m.rmsPitch_deg, m.rmsRoll_deg, m.fell);
    end

    footScales = [0.60, 0.80, 1.00, 1.25, 1.50];
    footRows = [];
    fprintf('  -- Foot Geometry Sweep (6-DOF @ Fx=40N vs 10-DOF @ Fx=500N) --\n');
    for fs = footScales
        cfg6 = humanoid.RobotConfig( ...
            'footScale', fs, 'archMode', 'Nested_Balance_CPG', ...
            'enableRoll', false, 'pushFx', 40.0, 'Tf', 15.0);
        m6 = evalConfig(cfg6, opts);

        cfg10 = humanoid.RobotConfig( ...
            'footScale', fs, 'archMode', 'Nested_Balance_CPG', ...
            'enableRoll', true, 'pushFx', 500.0, 'Tf', 15.0);
        m10 = evalConfig(cfg10, opts);

        row = struct('footScale', fs, 'metrics6DOF', m6, 'metrics10DOF', m10);
        footRows = [footRows; row]; %#ok<AGROW>
        fprintf('  footScale=%.2f | 6DOF(40N): t=%.2f maxLat=%.3f fell=%d | 10DOF(500N): t=%.2f maxLat=%.3f rmsR=%.2f fell=%d\n', ...
            fs, m6.survivalTime_s, m6.maxLateral_m, m6.fell, m10.survivalTime_s, m10.maxLateral_m, m10.rmsRoll_deg, m10.fell);
    end

    exp5 = struct('froudeScaling', scaleRows, 'footGeometry', footRows);
end

%% ========================================================================
function exp6 = runOptimizationExp(opts)
    nOptEval = opts.MaxOptEval;
    if opts.Mode == "simulink"
        nOptEval = min(opts.MaxOptEval, opts.SimMaxOptEval);
    end

    % 1) Balance gains optimization under push
    cfgBal = humanoid.RobotConfig( ...
        'archMode', 'Nested_Balance_CPG', ...
        'enableRoll', true, ...
        'actuatorMode', 'Ideal', ...
        'pushFx', 250.0, ...
        'Tf', 12.0);
    baseBalM = evalConfig(cfgBal, opts);
    [bestBalCfg, resBal] = humanoid.optimizeGains(cfgBal, ...
        'SimMode', opts.Mode, 'modelName', opts.ModelName, ...
        'mode', 'balance_gains', 'maxEval', nOptEval);

    fprintf('  balance_gains (%s): fval=%.4f, xBest=[%s], mCoT %.3f->%.3f, rmsR %.2f->%.2f\n', ...
        resBal.methodUsed, resBal.fval, num2str(resBal.xBest, '%.3f '), ...
        baseBalM.mechCoT, resBal.bestMetrics.mechCoT, ...
        baseBalM.rmsRoll_deg, resBal.bestMetrics.rmsRoll_deg);

    % 2) SEA stiffness/damping optimization under push
    cfgSea = humanoid.RobotConfig( ...
        'archMode', 'Nested_Balance_CPG', ...
        'enableRoll', true, ...
        'actuatorMode', 'SEA_Compliant', ...
        'pushFx', 350.0, ...
        'Tf', 12.0);
    baseSeaM = evalConfig(cfgSea, opts);
    [bestSeaCfg, resSea] = humanoid.optimizeGains(cfgSea, ...
        'SimMode', opts.Mode, 'modelName', opts.ModelName, ...
        'mode', 'sea_stiffness', 'maxEval', nOptEval);

    fprintf('  sea_stiffness (%s): fval=%.4f, xBest=[%s], eCoT %.3f->%.3f, rmsR %.2f->%.2f\n', ...
        resSea.methodUsed, resSea.fval, num2str(resSea.xBest, '%.3f '), ...
        baseSeaM.elecCoT, resSea.bestMetrics.elecCoT, ...
        baseSeaM.rmsRoll_deg, resSea.bestMetrics.rmsRoll_deg);

    exp6 = struct( ...
        'balanceGains', struct( ...
            'baselineMetrics', baseBalM, ...
            'optResult',       stripHistory(resBal), ...
            'bestLqrSag',      bestBalCfg.control.lqrSagittalGain, ...
            'bestLqrLat',      bestBalCfg.control.lqrLateralGain), ...
        'seaStiffness', struct( ...
            'baselineMetrics',  baseSeaM, ...
            'optResult',        stripHistory(resSea), ...
            'bestSeaStiffness', bestSeaCfg.actuator.seaStiffness, ...
            'bestSeaDamping',   bestSeaCfg.actuator.seaDamping));
end

%% ========================================================================
function r = stripHistory(optRes)
    r = struct( ...
        'mode',        optRes.mode, ...
        'methodUsed',  optRes.methodUsed, ...
        'x0',          optRes.x0, ...
        'xBest',       optRes.xBest, ...
        'fval',        optRes.fval, ...
        'exitflag',    optRes.exitflag, ...
        'numEvals',    numel(optRes.history), ...
        'bestMetrics', optRes.bestMetrics);
end

function [v, tSig] = extractSignalTimeAndVec(simOut, sigName)
    v = [];
    tSig = [];
    if isstruct(simOut) && isfield(simOut, 'logsout') && isfield(simOut.logsout, sigName)
        v = double(simOut.logsout.(sigName).Data(:));
        if isprop(simOut.logsout.(sigName), 'Time') || isfield(simOut.logsout.(sigName), 'Time')
            tSig = double(simOut.logsout.(sigName).Time(:));
        elseif isfield(simOut, 'tout')
            tSig = double(simOut.tout(:));
        end
    elseif isa(simOut, 'Simulink.SimulationOutput') && isprop(simOut, 'logsout')
        try
            elem = simOut.logsout.getElement(sigName);
            v = double(elem.Values.Data(:));
            tSig = double(elem.Values.Time(:));
        catch
        end
    end
end

function generateSummaryPlots(results, outDir)
    try
        f = figure('Visible', 'off', 'Position', [100 100 960 420]);
        subplot(1, 2, 1);
        fx6  = arrayfun(@(r) r.pushFx_N, results.pushMargin.trials6DOF);
        t6   = arrayfun(@(r) r.metrics.survivalTime_s, results.pushMargin.trials6DOF);
        fx10 = arrayfun(@(r) r.pushFx_N, results.pushMargin.trials10DOF);
        t10  = arrayfun(@(r) r.metrics.survivalTime_s, results.pushMargin.trials10DOF);
        plot(fx6, t6, '-o', fx10, t10, '-s', 'LineWidth', 1.8);
        grid on; xlabel('Lateral Push Force F_x (N)'); ylabel('Survival Time (s)');
        title('Push-Recovery Margin: 6-DOF vs 10-DOF'); legend('6-DOF', '10-DOF', 'Location', 'best');

        subplot(1, 2, 2);
        ks   = arrayfun(@(r) r.seaStiffnessScale, results.compliance.seaStiffnessSweep);
        ecot = arrayfun(@(r) r.metrics.elecCoT, results.compliance.seaStiffnessSweep);
        mcot = arrayfun(@(r) r.metrics.mechCoT, results.compliance.seaStiffnessSweep);
        fellFlags = arrayfun(@(r) logical(r.metrics.fell), results.compliance.seaStiffnessSweep);
        ok = ~fellFlags;
        hold on;
        plot(ks(ok), mcot(ok), '-o', 'LineWidth', 1.8, 'DisplayName', 'Mech CoT (survived)');
        plot(ks(ok), ecot(ok), '-^', 'LineWidth', 1.8, 'DisplayName', 'Elec CoT (survived)');
        if any(fellFlags)
            plot(ks(fellFlags), mcot(fellFlags), 'rx', 'MarkerSize', 10, 'LineWidth', 2.0, ...
                'DisplayName', 'Failed (fell)');
            plot(ks(fellFlags), ecot(fellFlags), 'rx', 'MarkerSize', 10, 'LineWidth', 2.0, ...
                'HandleVisibility', 'off');
        end
        hold off;
        grid on; xlabel('SEA Stiffness Scale (x 350 Nm/rad)'); ylabel('Cost of Transport');
        title('SEA Compliance vs CoT (350 N Push)'); legend('Location', 'best');

        exportgraphics(f, fullfile(outDir, sprintf('summary_%s.png', results.mode)), 'Resolution', 150);
        close(f);
    catch
    end
end

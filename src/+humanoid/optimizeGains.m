function [bestCfg, optResult] = optimizeGains(baseCfg, opts)
%OPTIMIZEGAINS Tune nested balance gains or SEA stiffness for CoT & push recovery.
%   [bestCfg, optResult] = humanoid.optimizeGains(baseCfg, ...) uses
%   Global Optimization Toolbox (patternsearch / particleswarm / ga),
%   Optimization Toolbox (fmincon), or a pure-MATLAB convergent multi-start
%   Nelder-Mead / Halton evolutionary fallback ('multistart' / 'fminsearch') to
%   optimize nested balance gains, SEA stiffness/damping, joint parameters, or
%   coupled morphology & actuator co-design against survival, push recovery,
%   attitude RMS, and Cost of Transport.
%
%   Name-Value Arguments:
%     modelName      - Simulink model name (default "humanoid_gsc_sim")
%     simMode        - "simulink" (default) | "reduced" (calls humanoid.simulateReducedOrder)
%     mode           - "balance_gains" | "sea_stiffness" | "joint_params" | "morphology_codesign"
%     method         - "auto" | "patternsearch" | "particleswarm" | "ga" | "fmincon" | "multistart" | "fminsearch"
%     maxEval        - Maximum objective evaluations (default 150)
%     useParallel    - Enable parallel optimization (default false)
%     evalFcn        - Optional @(cfg) metrics callback for surrogate/unit tests
%     cotWeight      - Objective weight on Cost of Transport (default 1.0)
%     attitudeWeight - Objective weight on pitch/roll RMS & lateral drift (default 0.5)
%     survivalWeight - Objective penalty per second lost before Tf (default 5.0)

arguments
    baseCfg (1,1) struct = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true)
    opts.modelName (1,1) string = "humanoid_gsc_sim"
    opts.simMode (1,1) string {mustBeValidSimMode} = "simulink"
    opts.mode (1,1) string {mustBeMember(opts.mode, ["balance_gains", "sea_stiffness", "joint_params", "morphology_codesign"])} = "balance_gains"
    opts.method (1,1) string {mustBeMember(opts.method, ["auto", "patternsearch", "particleswarm", "ga", "fmincon", "multistart", "fminsearch"])} = "auto"
    opts.maxEval (1,1) double {mustBePositive, mustBeInteger} = 150
    opts.useParallel (1,1) logical = false
    opts.evalFcn = []
    opts.cotWeight (1,1) double {mustBeNonnegative} = 1.0
    opts.attitudeWeight (1,1) double {mustBeNonnegative} = 0.5
    opts.survivalWeight (1,1) double {mustBeNonnegative} = 5.0
end

s = baseCfg.sizing.scale;
simMode = lower(opts.simMode);

%% 1. Parameterization & bounds
switch opts.mode
    case "balance_gains"
        % Positive scale multipliers around LQR baseline:
        % [sagGainMult, latGainMult, anklePitchMult, ankleRollMult]
        x0 = [1.0, 1.0, 1.0, 1.0];
        lb = [0.4, 0.4, 0.4, 0.4];
        ub = [2.5, 2.5, 2.5, 2.5];
    case "sea_stiffness"
        % Normalized multipliers around nominal SEA stiffness & damping:
        % [seaStiffnessMult, seaDampingMult]
        x0 = [1.0, 1.0];
        lb = [0.3, 0.2];
        ub = [2.5, 3.0];
    case "joint_params"
        % [seaStiffnessMult, sagGainMult, latGainMult, ankleKpMult]
        x0 = [1.0, 1.0, 1.0, 1.0];
        lb = [0.3, 0.4, 0.4, 0.4];
        ub = [2.5, 2.5, 2.5, 2.5];
    case "morphology_codesign"
        % [scaleMult, footScaleRelMult, gearRatioMult, seaStiffnessMult]
        x0 = [1.0, 1.0, 1.0, 1.0];
        lb = [0.65, 0.70, 0.60, 0.35];
        ub = [1.45, 1.50, 1.60, 2.50];
end
nVars = numel(x0);

%% 2. Choose solver & parallel logging queue
methodUsed = resolveMethod(opts.method);
% Skip DataQueue / parpool overhead when an in-memory evalFcn surrogate is supplied
canParallel = opts.useParallel && isempty(opts.evalFcn) && ...
    license('test', 'Distrib_Computing_Toolbox') && ...
    ismember(methodUsed, ["patternsearch", "particleswarm", "ga", "fmincon"]);

%% 3. Evaluation history tracking (works in both serial and parallel modes)
history = struct('x', {}, 'cost', {}, 'metrics', {});
dq = [];
if canParallel
    try
        dq = parallel.pool.DataQueue;
        afterEach(dq, @appendHistory);
    catch
        canParallel = false;
        dq = [];
    end
end

    function appendHistory(entry)
        history(end+1) = entry;
    end

    function J = objectiveWrapper(x)
        xVec = reshape(double(x), 1, nVars);
        xClamped = max(lb, min(ub, xVec));
        cfgTrial = applyParams(baseCfg, opts.mode, xClamped, s);
        if ~isempty(opts.evalFcn)
            m = opts.evalFcn(cfgTrial);
        else
            m = runSimAndMeasure(cfgTrial, opts.modelName, simMode);
        end
        Jbase = scoreMetrics(m, cfgTrial, opts);
        % Smooth penalty keeps unconstrained Nelder-Mead inside [lb, ub]
        boundPenalty = 1e4 * sum((xVec - xClamped).^2);
        J = Jbase + boundPenalty;
        entry = struct('x', xClamped, 'cost', Jbase, 'metrics', m);
        if ~isempty(dq)
            send(dq, entry);
        else
            history(end+1) = entry;
        end
    end

    function [stop, optOut, optchanged] = parallelOutputLog(optimValues, optIn, ~)
        stop = false;
        optOut = optIn;
        optchanged = false;
        if isfield(optimValues, 'x') && isfield(optimValues, 'fval') && isfinite(optimValues.fval)
            xClamped = max(lb, min(ub, reshape(double(optimValues.x), 1, nVars)));
            if isempty(history)
                cfgLog = applyParams(baseCfg, opts.mode, xClamped, s);
                if ~isempty(opts.evalFcn)
                    mLog = opts.evalFcn(cfgLog);
                else
                    mLog = runSimAndMeasure(cfgLog, opts.modelName, simMode);
                end
                history(end+1) = struct('x', xClamped, 'cost', double(optimValues.fval), 'metrics', mLog);
            end
        end
    end

%% 4. Run optimizer (with automatic fallback to multistart Nelder-Mead if license fails)
[xBest, fval, exitflag, output, methodUsed] = runSelectedOptimizer( ...
    methodUsed, opts.method, canParallel, @objectiveWrapper, @parallelOutputLog, x0, lb, ub, nVars, opts);
xBest = max(lb, min(ub, reshape(double(xBest), 1, nVars)));

% Ensure best feasible point from tracked history is never discarded
if ~isempty(history)
    [minHistCost, minIdx] = min([history.cost]);
    if isfinite(minHistCost) && minHistCost < fval
        xBest = history(minIdx).x;
        fval = minHistCost;
    end
end

%% 5. Construct bestCfg and final metrics
bestCfg = applyParams(baseCfg, opts.mode, xBest, s);
if ~isempty(opts.evalFcn)
    bestMetrics = opts.evalFcn(bestCfg);
else
    bestMetrics = runSimAndMeasure(bestCfg, opts.modelName, simMode);
end

% Guarantee non-empty history if parallel DataQueue callback lagged or was skipped
if isempty(history)
    history = struct('x', xBest, 'cost', fval, 'metrics', bestMetrics);
end

optResult = struct( ...
    'mode',        opts.mode, ...
    'simMode',     simMode, ...
    'methodUsed',  methodUsed, ...
    'x0',          x0, ...
    'xBest',       xBest, ...
    'fval',        fval, ...
    'exitflag',    exitflag, ...
    'output',      output, ...
    'bestMetrics', bestMetrics, ...
    'history',     history);

end

%% Local helpers
function mustBeValidSimMode(val)
    if ~ismember(lower(string(val)), ["simulink", "reduced"])
        error('humanoid:optimizeGains:InvalidSimMode', ...
            'simMode must be ''simulink'' or ''reduced''.');
    end
end

function method = resolveMethod(requested)
    if requested ~= "auto"
        method = requested;
        return;
    end
    if license('test', 'GADS_Toolbox') && exist('patternsearch', 'file') == 2 && exist('optimoptions', 'file') == 2
        method = "patternsearch";
    elseif license('test', 'GADS_Toolbox') && exist('particleswarm', 'file') == 2 && exist('optimoptions', 'file') == 2
        method = "particleswarm";
    elseif license('test', 'GADS_Toolbox') && exist('ga', 'file') == 2 && exist('optimoptions', 'file') == 2
        method = "ga";
    elseif license('test', 'Optimization_Toolbox') && exist('fmincon', 'file') == 2 && exist('optimoptions', 'file') == 2
        method = "fmincon";
    elseif exist('fminsearch', 'file') == 2
        method = "multistart";
    else
        error('humanoid:optimizeGains:NoSolverAvailable', ...
            'None of patternsearch, ga, fmincon, or fminsearch found on MATLAB path.');
    end
end

function [xBest, fval, exitflag, output, methodUsed] = runSelectedOptimizer( ...
        methodCandidate, requestedMethod, canParallel, objFcn, outLogFcn, x0, lb, ub, nVars, opts)
    methodUsed = methodCandidate;
    if ~ismember(methodCandidate, ["fminsearch", "multistart"])
        try
            switch methodCandidate
                case "patternsearch"
                    psOpts = optimoptions('patternsearch', ...
                        'MaxFunctionEvaluations', opts.maxEval, ...
                        'UseParallel', canParallel, ...
                        'Display', 'iter', ...
                        'InitialMeshSize', 0.25, ...
                        'MeshTolerance', 1e-3, ...
                        'OutputFcn', outLogFcn);
                    [xBest, fval, exitflag, output] = patternsearch(objFcn, x0, [], [], [], [], lb, ub, [], psOpts);
                    return;

                case "particleswarm"
                    swarmSize = max(8, min(20, floor(opts.maxEval / 3)));
                    maxIters  = max(2, floor(opts.maxEval / swarmSize));
                    psoOpts = optimoptions('particleswarm', ...
                        'SwarmSize', swarmSize, ...
                        'MaxIterations', maxIters, ...
                        'InitialSwarmMatrix', x0, ...
                        'UseParallel', canParallel, ...
                        'Display', 'iter');
                    [xBest, fval, exitflag, output] = particleswarm(objFcn, nVars, lb, ub, psoOpts);
                    return;

                case "ga"
                    popSize = max(8, min(20, floor(opts.maxEval / 3)));
                    maxGens = max(2, floor(opts.maxEval / popSize));
                    gaOpts = optimoptions('ga', ...
                        'PopulationSize', popSize, ...
                        'MaxGenerations', maxGens, ...
                        'InitialPopulationMatrix', x0, ...
                        'UseParallel', canParallel, ...
                        'Display', 'iter');
                    [xBest, fval, exitflag, output] = ga(objFcn, nVars, [], [], [], [], lb, ub, [], gaOpts);
                    return;

                case "fmincon"
                    fmOpts = optimoptions('fmincon', ...
                        'MaxFunctionEvaluations', opts.maxEval, ...
                        'UseParallel', canParallel, ...
                        'Display', 'iter', ...
                        'DiffMinChange', 1e-2, ...
                        'StepTolerance', 1e-3, ...
                        'OutputFcn', @(x, ov, st) fminconOutAdapter(x, ov, st, outLogFcn));
                    [xBest, fval, exitflag, output] = fmincon(objFcn, x0, [], [], [], [], lb, ub, [], fmOpts);
                    return;
            end
        catch ME
            if requestedMethod ~= "auto"
                rethrow(ME);
            end
            % Fall back to convergent pure-MATLAB multi-start solver if toolbox checkout fails
            methodUsed = "multistart";
        end
    end

    if methodUsed == "multistart"
        [xBest, fval, exitflag, output] = runMultiStartNelderMead(objFcn, x0, lb, ub, nVars, opts.maxEval);
        return;
    end

    nmOpts = optimset( ...
        'MaxFunEvals', opts.maxEval, ...
        'MaxIter', opts.maxEval, ...
        'Display', 'off', ...
        'TolX', 1e-3, ...
        'TolFun', 1e-3);
    [xBest, fval, exitflag, output] = fminsearch(objFcn, x0, nmOpts);
end

function stop = fminconOutAdapter(x, optimValues, state, outLogFcn)
    optimValues.x = x;
    stop = outLogFcn(optimValues, [], state);
end

function [xBest, fval, exitflag, output] = runMultiStartNelderMead(objFcn, x0, lb, ub, nVars, maxEval)
    % Pure-MATLAB global Halton exploration + multi-start Nelder-Mead polish
    if maxEval <= 10
        nmOpts = optimset('MaxFunEvals', maxEval, 'MaxIter', maxEval, ...
            'Display', 'off', 'TolX', 1e-3, 'TolFun', 1e-3);
        [xBest, fval, exitflag, output] = fminsearch(objFcn, x0, nmOpts);
        return;
    end

    nExplore = min(max(4, 3 * nVars), max(2, floor(0.30 * maxEval)));
    primes = [2, 3, 5, 7, 11, 13, 17];
    samples = zeros(nExplore, nVars);
    samples(1, :) = max(lb, min(ub, x0));
    for k = 2:nExplore
        for d = 1:nVars
            u = haltonElem(k - 1, primes(d));
            samples(k, d) = lb(d) + u * (ub(d) - lb(d));
        end
    end

    sampleCosts = zeros(nExplore, 1);
    for k = 1:nExplore
        sampleCosts(k) = objFcn(samples(k, :));
    end
    evalsUsed = nExplore;

    [~, order] = sort(sampleCosts, 'ascend');
    nMaxStarts = min(3, nExplore);
    starts = samples(order(1), :);
    startCosts = sampleCosts(order(1));
    span = max(ub - lb, 1e-6);

    % Always include x0 basin if distinct from the best Halton sample
    if order(1) ~= 1 && nMaxStarts >= 2
        d0 = sqrt(mean(((starts(1, :) - samples(1, :)) ./ span).^2));
        if d0 >= 0.05
            starts(end+1, :) = samples(1, :);
            startCosts(end+1, 1) = sampleCosts(1);
        end
    end

    for idx = 2:nExplore
        if size(starts, 1) >= nMaxStarts
            break;
        end
        cand = samples(order(idx), :);
        dists = sqrt(mean(((starts - cand) ./ span).^2, 2));
        if all(dists >= 0.12)
            starts(end+1, :) = cand; %#ok<AGROW>
            startCosts(end+1, 1) = sampleCosts(order(idx)); %#ok<AGROW>
        end
    end

    remEval = max(1, maxEval - evalsUsed);
    nStarts = size(starts, 1);
    xBest = starts(1, :);
    fval = startCosts(1);
    exitflag = 0;
    subOutputs = cell(nStarts, 1);

    for sIdx = 1:nStarts
        if remEval <= 0
            break;
        end
        if sIdx == 1
            budget = ceil(0.55 * remEval);
        elseif sIdx < nStarts
            budget = floor(remEval / (nStarts - sIdx + 1));
        else
            budget = remEval;
        end
        budget = min(remEval, max(1, budget));
        nmOpts = optimset( ...
            'MaxFunEvals', budget, ...
            'MaxIter', budget, ...
            'Display', 'off', ...
            'TolX', 1e-3, ...
            'TolFun', 1e-3);
        [xLoc, fLoc, efLoc, outLoc] = fminsearch(objFcn, starts(sIdx, :), nmOpts);
        subOutputs{sIdx} = outLoc;
        evalsUsed = evalsUsed + outLoc.funcCount;
        remEval = max(0, maxEval - evalsUsed);

        if fLoc < fval
            prevBest = fval;
            xBest = xLoc;
            fval = fLoc;
            if efLoc == 1 || (prevBest - fLoc) < 1e-3
                exitflag = 1;
            end
        elseif efLoc == 1
            exitflag = 1;
        end
    end

    output = struct( ...
        'algorithm', 'Halton evolutionary sampling + multi-start Nelder-Mead', ...
        'funcCount', evalsUsed, ...
        'nStarts',   nStarts, ...
        'subRuns',   {subOutputs});
end

function h = haltonElem(idx, base)
    h = 0.0;
    f = 1.0 / base;
    i = idx;
    while i > 0
        h = h + f * mod(i, base);
        i = floor(i / base);
        f = f / base;
    end
end

function cfgOut = applyParams(cfgIn, mode, x, ~)
    cfgOut = cfgIn;
    switch mode
        case "balance_gains"
            cfgOut.control.lqrSagittalGain = cfgIn.control.lqrSagittalGain * x(1);
            cfgOut.control.lqrLateralGain  = cfgIn.control.lqrLateralGain  * x(2);
            cfgOut.control.anklePitchGain  = cfgIn.control.anklePitchGain  * x(3);
            cfgOut.control.ankleRollGain   = cfgIn.control.ankleRollGain   * x(4);
        case "sea_stiffness"
            cfgOut.actuator.seaStiffness = cfgIn.actuator.seaStiffness * x(1);
            cfgOut.actuator.seaDamping   = cfgIn.actuator.seaDamping   * x(2);
        case "joint_params"
            cfgOut.actuator.seaStiffness   = cfgIn.actuator.seaStiffness   * x(1);
            cfgOut.control.lqrSagittalGain = cfgIn.control.lqrSagittalGain * x(2);
            cfgOut.control.lqrLateralGain  = cfgIn.control.lqrLateralGain  * x(3);
            cfgOut.control.anklePitchGain  = cfgIn.control.anklePitchGain  * x(4);
            cfgOut.control.ankleRollGain   = cfgIn.control.ankleRollGain   * x(4);
        case "morphology_codesign"
            newScale    = cfgIn.sizing.scale * x(1);
            newFootRel  = cfgIn.sizing.footScaleRel * x(2);
            baseSeaMult = cfgIn.actuator.seaStiffness / (350.0 * cfgIn.sizing.scale^4);
            newSeaK     = 350.0 * (newScale^4) * baseSeaMult * x(4);
            newSeaD     = (cfgIn.actuator.seaDamping / (cfgIn.sizing.scale^4.5)) * (newScale^4.5);

            massMult    = cfgIn.sizing.massScale / (cfgIn.sizing.scale^3);
            inertiaMult = cfgIn.sizing.inertiaScale / (cfgIn.sizing.scale^5);
            visStdNew   = cfgIn.sensors.visionNoiseStd * (newScale / cfgIn.sizing.scale);
            toeKNew     = cfgIn.controller.toeStiffness * ((newScale / cfgIn.sizing.scale)^4);
            toeDNew     = cfgIn.controller.toeDamping   * ((newScale / cfgIn.sizing.scale)^4.5);
            vsaKMinNew  = cfgIn.actuator.vsaStiffnessMin * ((newScale / cfgIn.sizing.scale)^4);
            vsaKMaxNew  = cfgIn.actuator.vsaStiffnessMax * ((newScale / cfgIn.sizing.scale)^4);
            tScaleRatio = sqrt(newScale / cfgIn.sizing.scale);

            cfgOut = humanoid.RobotConfig( ...
                'scale',               newScale, ...
                'footScale',           newFootRel, ...
                'massScale',           massMult * (newScale^3), ...
                'inertiaScale',        inertiaMult * (newScale^5), ...
                'comHeightScale',      cfgIn.sizing.comHeightScale, ...
                'enableRoll',          logical(cfgIn.dofs.enableRoll), ...
                'enableYaw',           logical(cfgIn.dofs.enableYaw), ...
                'enableAnkleYaw',      logical(cfgIn.dofs.enableAnkleYaw), ...
                'enableToe',           logical(cfgIn.dofs.enableToe), ...
                'enableUpperBody',     logical(cfgIn.dofs.enableUpperBody), ...
                'enable3DGRF',         logical(cfgIn.kinematics.enable3DGRF), ...
                'actuatorMode',        cfgIn.actuator.mode, ...
                'scaleResistance',     logical(cfgIn.actuator.scaleResistance), ...
                'archMode',            cfgIn.control.archMode, ...
                'cpgMode',             cfgIn.control.cpgMode, ...
                'taskMode',            cfgIn.task.mode, ...
                'enableNoise',         logical(cfgIn.sensors.enableNoise), ...
                'enableVision',        logical(cfgIn.sensors.enableVision), ...
                'visionNoiseStd',      visStdNew, ...
                'imuBiasAccel_mps2',   cfgIn.sensors.imuBiasAccel_mps2, ...
                'imuBiasGyro_radps',   cfgIn.sensors.imuBiasGyro_radps * sqrt(cfgIn.sizing.scale), ...
                'quantBits',           cfgIn.sensors.quantBits, ...
                'sensorDelaySteps',    cfgIn.sensors.sensorDelaySteps, ...
                'terrainSlopeDeg',     cfgIn.terrain.terrainSlopeDeg, ...
                'terrainRoughness_m',  cfgIn.terrain.terrainRoughness_m, ...
                'turnRateCmd_radps',   cfgIn.task.turnRateCmd_radps, ...
                'enableStateflowTask', logical(cfgIn.control.enableStateflowTask), ...
                'crouchDepth',         cfgIn.task.crouchDepth * (newScale / cfgIn.sizing.scale), ...
                'tStop',               cfgIn.task.tStop * tScaleRatio, ...
                'tCrouch',             cfgIn.task.tCrouch * tScaleRatio, ...
                'tRecover',            cfgIn.task.tRecover * tScaleRatio, ...
                'nominalSpeed',        cfgIn.task.nominalSpeed * tScaleRatio, ...
                'pushFx',              cfgIn.disturbance.Fx, ...
                'pushFy',              cfgIn.disturbance.Fy, ...
                'pushTz',              cfgIn.disturbance.Tz, ...
                'pushTime',            cfgIn.disturbance.tStart, ...
                'pushDuration',        cfgIn.disturbance.duration, ...
                'Tf',                  cfgIn.simulation.Tf, ...
                'Ts',                  cfgIn.simulation.Ts, ...
                'gaitPeriod',          cfgIn.control.gaitPeriod * tScaleRatio, ...
                'waypoints',           cfgIn.control.waypoints.value, ...
                'seaStiffness',        newSeaK, ...
                'seaDamping',          newSeaD, ...
                'vsaStiffnessMin',     vsaKMinNew, ...
                'vsaStiffnessMax',     vsaKMaxNew, ...
                'toeStiffness',        toeKNew, ...
                'toeDamping',          toeDNew, ...
                'rl10WeightsPath',     string(cfgIn.control.rl10WeightsPath), ...
                'jumpTargetHeight',    cfgIn.task.jumpTargetHeight_m * (newScale / cfgIn.sizing.scale), ...
                'reachTarget',         cfgIn.task.reachTarget_m * (newScale / cfgIn.sizing.scale), ...
                'baseballPitchSpeed',  cfgIn.task.baseballPitchSpeed_mps * tScaleRatio, ...
                'dualScenario',        string(cfgIn.task.dualScenario), ...
                'leanAngleDeg',        cfgIn.task.leanAngleDeg, ...
                'leanHoldDuration_s',  cfgIn.task.leanHoldDuration_s * tScaleRatio);

            % Preserve exact pushAngleDeg metadata while keeping pushFx/pushFy from cfgIn
            cfgOut.disturbance.pushAngleDeg = cfgIn.disturbance.pushAngleDeg;
            cfgOut.actuator.gearRatio       = cfgIn.actuator.gearRatio * x(3);
            cfgOut.sensors.noiseSeed        = cfgIn.sensors.noiseSeed;
            cfgOut.noise.noiseSeed          = cfgIn.sensors.noiseSeed;
            if isfield(cfgIn.control, 'cpg')
                cfgOut.control.cpg = cfgIn.control.cpg;
            end
    end
end

function m = runSimAndMeasure(cfgTrial, modelName, simMode)
    if simMode == "reduced"
        simOut = humanoid.simulateReducedOrder(cfgTrial);
        m = humanoid.computeMetrics(simOut, cfgTrial);
        return;
    end

    if ~license('test', 'SIMULINK')
        error('humanoid:optimizeGains:SimulinkUnlicensed', ...
            'Simulink license unavailable; pass ''SimMode'', ''reduced'' or ''evalFcn''.');
    end
    if ~bdIsLoaded(modelName)
        load_system(modelName);
    end
    simIn = Simulink.SimulationInput(char(modelName));
    simIn = simIn.setVariable('cfg', cfgTrial);
    simIn = simIn.setVariable('params', cfgTrial);
    simIn = simIn.setModelParameter('StopTime', num2str(cfgTrial.simulation.Tf));
    simOut = sim(simIn);
    m = humanoid.computeMetrics(simOut, cfgTrial);
end

function J = scoreMetrics(m, cfgTrial, opts)
    Tf = cfgTrial.simulation.Tf;
    survivalPenalty = opts.survivalWeight * max(0, Tf - m.survivalTime_s) + 50.0 * double(m.fell);
    cotVal = m.mechCoT;
    if ~isfinite(cotVal)
        cotVal = 25.0;
    end
    if isfinite(m.elecCoT) && cfgTrial.actuator.mode ~= 1
        cotVal = 0.5 * cotVal + 0.5 * min(m.elecCoT, 25.0);
    else
        cotVal = min(cotVal, 25.0);
    end
    attTerm = opts.attitudeWeight * ((m.rmsPitch_deg + m.rmsRoll_deg) / 10.0 + 2.0 * m.maxLateral_m);
    speedBonus = 0.5 * m.meanSpeed_mps;
    J = survivalPenalty + opts.cotWeight * cotVal + attTerm - speedBonus;
end

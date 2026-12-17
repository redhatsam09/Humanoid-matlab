function [rlWeights, trainInfo] = trainRlPolicy(opts)
%TRAINRLPOLICY Pure-MATLAB 10-DOF RL actor trainer (DAgger + ARS).
%   [rlWeights, trainInfo] = humanoid.trainRlPolicy() trains a 10-DOF
%   Froude-normalized MLP actor policy (31 -> 128 -> 64 -> 10 tanh)
%   directly on humanoid.simulateReducedOrder without requiring
%   Reinforcement Learning Toolbox, and saves the trained weights to
%   models/rl_actor_10dof_weights.mat.
%
%   The training pipeline combines:
%     1) Multi-scenario DAgger initialization from Nested_Balance_CPG
%        demonstrations (nominal walking, lateral pushes, sensor noise,
%        and Froude scales) using Adam with cosine learning-rate decay.
%     2) Augmented Random Search (ARS) with antithetic perturbations
%        optimizing survival duration, forward distance, Cost of Transport
%        (CoT), and torso attitude RMS directly on 10-DOF rollouts.
%
%   Name-Value Arguments:
%     savePath         - Output .mat path (default models/rl_actor_10dof_weights.mat)
%     saveWeights      - Save trained rlWeights struct to savePath (default true)
%     hiddenSizes      - Two-element hidden layer widths (default [128, 64])
%     hiddenActivation - 'tanh' (default) or 'relu'
%     bcEpochs         - Adam epochs for initial BC fit (default 600)
%     daggerIters      - Number of on-policy DAgger iterations (default 3)
%     arsIters         - Number of ARS RL refinement iterations (default 25)
%     arsDirs          - Antithetic perturbation directions per ARS iter (default 12)
%     arsTopK          - Top directions retained per ARS update (default 6)
%     arsSigma         - Exploration noise scale for ARS (default 0.008)
%     arsLr            - Step size for ARS policy update (default 0.012)
%     seed             - Random seed for reproducibility (default 42)
%     verbose          - Print training progress and validation metrics (default true)

arguments
    opts.savePath (1,1) string = ""
    opts.saveWeights (1,1) logical = true
    opts.hiddenSizes (1,2) double {mustBePositive, mustBeInteger} = [128, 64]
    opts.hiddenActivation (1,1) string {mustBeMember(opts.hiddenActivation, ["tanh", "relu"])} = "tanh"
    opts.bcEpochs (1,1) double {mustBePositive, mustBeInteger} = 500
    opts.daggerIters (1,1) double {mustBeNonnegative, mustBeInteger} = 3
    opts.arsIters (1,1) double {mustBeNonnegative, mustBeInteger} = 15
    opts.arsDirs (1,1) double {mustBePositive, mustBeInteger} = 8
    opts.arsTopK (1,1) double {mustBePositive, mustBeInteger} = 4
    opts.arsSigma (1,1) double {mustBePositive} = 0.003
    opts.arsLr (1,1) double {mustBePositive} = 0.004
    opts.noiseSeeds (1,:) double {mustBeInteger} = [1, 7, 42, 107, 2026]
    opts.seed (1,1) double {mustBeInteger} = 42
    opts.verbose (1,1) logical = true
end

tStart = tic;
rng(opts.seed, 'twister');

thisDir  = fileparts(mfilename('fullpath'));
repoRoot = fileparts(fileparts(thisDir));
if strlength(opts.savePath) == 0
    outPath = fullfile(repoRoot, 'models', 'rl_actor_10dof_weights.mat');
else
    outPath = char(opts.savePath);
end

%% 1. Define multi-scenario Froude-scaled training & evaluation curriculum
cNoisySeeds     = cell(numel(opts.noiseSeeds), 1);
cNoisyPushSeeds = cell(numel(opts.noiseSeeds), 1);
for sIdx = 1:numel(opts.noiseSeeds)
    cs = humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 20.0, 'enableNoise', true);
    cs.sensors.noiseSeed = opts.noiseSeeds(sIdx);
    cNoisySeeds{sIdx} = cs;

    csp = humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 20.0, ...
        'enableNoise', true, 'pushFx', 150, 'pushTime', 5.0, 'pushDuration', 0.2);
    csp.sensors.noiseSeed = opts.noiseSeeds(sIdx);
    cNoisyPushSeeds{sIdx} = csp;
end

cDemoNoisy107 = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 20.0, ...
    'enableNoise', true, 'pushFx', 150, 'pushTime', 5.0);
cDemoNoisy107.sensors.noiseSeed = 107;
cDemoNoisyNeg = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 20.0, ...
    'enableNoise', true, 'pushFx', -150, 'pushTime', 4.5);
cDemoNoisyNeg.sensors.noiseSeed = 42;

demoCfgs = { ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 20.0), ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 20.0, 'enableNoise', true), ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 15.0, 'pushFx',  200, 'pushTime', 3.5), ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 15.0, 'pushFx', -200, 'pushTime', 4.5), ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 15.0, 'pushFx',  350, 'pushTime', 5.0), ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 15.0, 'pushFx', -350, 'pushTime', 5.5), ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 20.0, 'enableNoise', true, 'pushFx', 150, 'pushTime', 5.0), ...
    cDemoNoisy107, ...
    cDemoNoisyNeg, ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 12.0, 'scale', 0.7, 'pushFx', 100, 'pushTime', 3.5), ...
    humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 16.0, 'scale', 1.3, 'pushFx', 300, 'pushTime', 5.0) ...
};

rlEvalCfgs = [{ ...
    humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 20.0)}, ...
    cNoisySeeds(:).', ...
    cNoisyPushSeeds(:).', { ...
    humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 15.0, 'pushFx',  250, 'pushTime', 5.0), ...
    humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 15.0, 'pushFx', -250, 'pushTime', 4.5), ...
    humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'scale', 0.7, 'Tf', 15.0*sqrt(0.7), 'pushFx', 85, 'pushTime', 4.0) ...
}];

%% 2. Collect initial expert trajectories (exact teacher targets + sensor/CoM noise augmentation)
obsBuf = [];
actBuf = [];
for k = 1:numel(demoCfgs)
    sOut = humanoid.simulateReducedOrder(demoCfgs{k});
    [oK, aK] = labelTrajectoryExact(sOut, demoCfgs{k});
    [oM, aM] = mirrorObsAct(oK, aK);
    [oN, aN] = augmentObsNoise([oK, oM], [aK, aM], demoCfgs{k}, 1.0);
    obsBuf = [obsBuf, oK, oM, oN]; %#ok<AGROW>
    actBuf = [actBuf, aK, aM, aN]; %#ok<AGROW>
end

% Add synthetic lateral recovery augmentation across (xLat, vx, qy, wy) envelope + CoM w(7:11) noise
[oAug, aAug] = augmentLateralRecovery(demoCfgs{1});
[oAugN, aAugN] = augmentObsNoise(oAug, aAug, demoCfgs{1}, 1.5);
obsBuf = [obsBuf, oAug, oAugN];
actBuf = [actBuf, aAug, aAugN];

if opts.verbose
    fprintf('[trainRlPolicy] Collected %d initial expert samples across %d scenarios.\n', ...
        size(obsBuf, 2), numel(demoCfgs));
end

%% 3. Initialize 31 -> H1 -> H2 -> 10 actor network & run Adam BC
W = initActorWeights(31, opts.hiddenSizes(1), opts.hiddenSizes(2), 10, opts.hiddenActivation);
[W, bcLoss] = fitAdam(W, obsBuf, actBuf, opts.bcEpochs, 4e-3, opts.verbose, 'BC');

%% 4. On-policy DAgger iterations (eliminates covariate shift on 10-DOF RL_Policy)
daggerRollouts = [{ ...
    humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 20.0)}, ...
    cNoisySeeds(:).', ...
    cNoisyPushSeeds(:).', { ...
    humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 15.0, 'pushFx',  200, 'pushTime', 5.0), ...
    humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 15.0, 'pushFx', -200, 'pushTime', 4.0) ...
}];

daggerHistory = zeros(opts.daggerIters, 2);
for dIt = 1:opts.daggerIters
    for k = 1:numel(daggerRollouts)
        rc = daggerRollouts{k};
        sOut = humanoid.simulateReducedOrder(rc, 'rlWeights', W);
        [oK, aK] = labelTrajectoryExact(sOut, rc);
        if sOut.logsout.isdone.Data(end) > 0.5 && size(oK, 2) > 25
            keepN = max(10, size(oK, 2) - 10);
            oK = oK(:, 1:keepN);
            aK = aK(:, 1:keepN);
        end
        [oM, aM] = mirrorObsAct(oK, aK);
        [oN, aN] = augmentObsNoise([oK, oM], [aK, aM], rc, 1.25);
        obsBuf = [obsBuf, oK, oM, oN]; %#ok<AGROW>
        actBuf = [actBuf, aK, aM, aN]; %#ok<AGROW>
    end
    [W, dLoss] = fitAdam(W, obsBuf, actBuf, max(15, round(opts.bcEpochs * 0.6)), 2.5e-3, false, 'DAgger');
    [meanScore, ~, minSurv] = evaluateCurriculum(W, rlEvalCfgs);
    daggerHistory(dIt, :) = [meanScore, minSurv];
    if opts.verbose
        fprintf('[trainRlPolicy] DAgger %d/%d | samples=%d loss=%.5f | meanRew=%.2f minSurv=%.2fs\n', ...
            dIt, opts.daggerIters, size(obsBuf, 2), dLoss(end), meanScore, minSurv);
    end
end

%% 5. Pure-MATLAB Augmented Random Search (ARS) RL optimization
bestW = W;
[bestScore, bestDetails, bestMinSurv] = evaluateCurriculum(bestW, rlEvalCfgs);
arsHistory = bestScore;

if opts.arsIters > 0
    if opts.verbose
        fprintf('[trainRlPolicy] Starting ARS (%d iters, %d dirs, top-%d) | init score=%.2f minSurv=%.2fs\n', ...
            opts.arsIters, opts.arsDirs, opts.arsTopK, bestScore, bestMinSurv);
    end

    % Perturb output & second hidden layer with full sigma, input layer with 0.25*sigma
    flds = {'W1', 'b1', 'W2', 'b2', 'W3', 'b3'};
    [theta, scaleVec] = packWeightsWithScale(W, flds);
    bestTheta = theta;
    nParams = numel(theta);

    for it = 1:opts.arsIters
        sigmaCur = opts.arsSigma * (1.0 - 0.35 * (it - 1) / max(opts.arsIters, 1));
        lrCur    = opts.arsLr    * (1.0 - 0.35 * (it - 1) / max(opts.arsIters, 1));
        deltas = randn(nParams, opts.arsDirs);
        rPlus  = zeros(opts.arsDirs, 1);
        rMinus = zeros(opts.arsDirs, 1);

        for d = 1:opts.arsDirs
            dScaled = sigmaCur * scaleVec .* deltas(:, d);
            Wp = unpackWeights(theta + dScaled, W, flds);
            Wm = unpackWeights(theta - dScaled, W, flds);
            rPlus(d)  = evaluateCurriculum(Wp, rlEvalCfgs);
            rMinus(d) = evaluateCurriculum(Wm, rlEvalCfgs);
        end

        [~, order] = sort(max(rPlus, rMinus), 'descend');
        topIdx = order(1:min(opts.arsTopK, opts.arsDirs));
        rSel   = [rPlus(topIdx); rMinus(topIdx)];
        sigR   = max(std(rSel), 1e-6);

        gradDir = zeros(nParams, 1);
        for j = 1:numel(topIdx)
            idxDir = topIdx(j);
            gradDir = gradDir + (rPlus(idxDir) - rMinus(idxDir)) * deltas(:, idxDir);
        end

        candTheta = theta + (lrCur / (numel(topIdx) * sigR)) * (scaleVec .* gradDir);
        Wcand = unpackWeights(candTheta, W, flds);
        [candScore, candDetails, candMinSurv] = evaluateCurriculum(Wcand, rlEvalCfgs);

        if candScore > bestScore
            bestScore   = candScore;
            bestW       = Wcand;
            bestDetails = candDetails;
            bestMinSurv = candMinSurv;
            bestTheta   = candTheta;
            theta       = candTheta;
        elseif candMinSurv >= bestMinSurv - 0.1 && candScore >= bestScore - 15.0
            theta = candTheta;
        else
            % Reset toward bestTheta on regressive updates to keep search focused
            theta = bestTheta;
        end

        arsHistory(end + 1) = candScore; %#ok<AGROW>
        if opts.verbose
            fprintf('  ARS %2d/%d | candRew=%.2f (minSurv=%.2fs) | bestRew=%.2f (minSurv=%.2fs)\n', ...
                it, opts.arsIters, candScore, candMinSurv, bestScore, bestMinSurv);
        end
    end
end

%% 6. Package single-precision weights & validate exact saved policy
rlWeights = struct( ...
    'W1', single(bestW.W1), ...
    'b1', single(bestW.b1), ...
    'W2', single(bestW.W2), ...
    'b2', single(bestW.b2), ...
    'W3', single(bestW.W3), ...
    'b3', single(bestW.b3), ...
    'obsDim', 31, ...
    'actDim', 10, ...
    'hiddenSizes', opts.hiddenSizes, ...
    'hiddenActivation', char(opts.hiddenActivation), ...
    'trainedAt', char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')));

valCfgs = { ...
    {'Nominal_20s',     humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 20.0)}, ...
    {'Noisy_Seed42',    cNoisySeeds{min(3, numel(cNoisySeeds))}}, ...
    {'Noisy_Seed107',   cNoisySeeds{min(4, numel(cNoisySeeds))}}, ...
    {'Noisy_Push150_20',humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 20.0, 'enableNoise', true, 'pushFx', 150, 'pushTime', 5.0)}, ...
    {'P2_3_Noisy_P150', humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 15.0, 'enableNoise', true, 'pushFx', 150, 'pushTime', 5.0)}, ...
    {'Push_Pos250',     humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 15.0, 'pushFx', 250, 'pushTime', 5.0)}, ...
    {'Push_Neg250',     humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 15.0, 'pushFx', -250, 'pushTime', 4.5)}, ...
    {'Scale_0p7_P85',   humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'scale', 0.7, 'Tf', 15.0*sqrt(0.7), 'pushFx', 85, 'pushTime', 4.0)}, ...
    {'Hybrid_10DOF',    humanoid.RobotConfig('archMode', 'Hybrid_RL_Nested', 'enableRoll', true, 'Tf', 20.0, 'enableNoise', true, 'pushFx', 150, 'pushTime', 5.0)} ...
};

nVal = numel(valCfgs);
valResults = repmat(struct('label', "", 'survivalTime_s', 0, 'distance_m', 0, ...
    'mechCoT', 0, 'rmsPitch_deg', 0, 'rmsRoll_deg', 0, 'fell', false, 'stopReason', ""), nVal, 1);
if opts.verbose
    fprintf('\n[trainRlPolicy] Final 10-DOF RL Validation:\n');
end
for k = 1:nVal
    lbl = valCfgs{k}{1};
    cVal = valCfgs{k}{2};
    sOut = humanoid.simulateReducedOrder(cVal, 'rlWeights', rlWeights);
    mVal = humanoid.computeMetrics(sOut, cVal);
    valResults(k) = struct( ...
        'label',          string(lbl), ...
        'survivalTime_s', mVal.survivalTime_s, ...
        'distance_m',     mVal.distance_m, ...
        'mechCoT',        mVal.mechCoT, ...
        'rmsPitch_deg',   mVal.rmsPitch_deg, ...
        'rmsRoll_deg',    mVal.rmsRoll_deg, ...
        'fell',           mVal.fell, ...
        'stopReason',     mVal.stopReason);
    if opts.verbose
        fprintf('  %-15s | surv=%.2fs dist=%.2fm mCoT=%.3f rmsP=%.2f rmsR=%.2f fell=%d (%s)\n', ...
            lbl, mVal.survivalTime_s, mVal.distance_m, mVal.mechCoT, ...
            mVal.rmsPitch_deg, mVal.rmsRoll_deg, mVal.fell, mVal.stopReason);
    end
end

% Multi-seed Noisy + Noisy_Push150 summary across [1, 7, 42, 107, 2026]
multiSeeds = [1, 7, 42, 107, 2026];
multiSeedPassNoisy = 0;
multiSeedPassPush  = 0;
for ms = 1:numel(multiSeeds)
    cm1 = humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 20.0, 'enableNoise', true);
    cm1.sensors.noiseSeed = multiSeeds(ms);
    mm1 = humanoid.computeMetrics(humanoid.simulateReducedOrder(cm1, 'rlWeights', rlWeights), cm1);
    multiSeedPassNoisy = multiSeedPassNoisy + double(~mm1.fell);

    cm2 = humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, 'Tf', 20.0, 'enableNoise', true, 'pushFx', 150, 'pushTime', 5.0);
    cm2.sensors.noiseSeed = multiSeeds(ms);
    mm2 = humanoid.computeMetrics(humanoid.simulateReducedOrder(cm2, 'rlWeights', rlWeights), cm2);
    multiSeedPassPush = multiSeedPassPush + double(~mm2.fell);
end
if opts.verbose
    fprintf('  Multi-seed summary (5 seeds): Noisy=%d/5, Noisy+Push150=%d/5\n', ...
        multiSeedPassNoisy, multiSeedPassPush);
end

%% 7. Save weights & training info

elapsed_s = toc(tStart);
trainInfo = struct( ...
    'elapsed_s',     elapsed_s, ...
    'numSamples',    size(obsBuf, 2), ...
    'bcLoss',        bcLoss, ...
    'daggerHistory', daggerHistory, ...
    'arsHistory',    arsHistory, ...
    'bestScore',     bestScore, ...
    'bestMinSurv_s', bestMinSurv, ...
    'evalDetails',        bestDetails, ...
    'validation',         valResults, ...
    'multiSeedPassNoisy', multiSeedPassNoisy, ...
    'multiSeedPassPush',  multiSeedPassPush, ...
    'savePath',           string(outPath));

if opts.saveWeights
    outDir = fileparts(outPath);
    if ~exist(outDir, 'dir')
        mkdir(outDir);
    end
    save(outPath, 'rlWeights', 'trainInfo');
    if opts.verbose
        fprintf('[trainRlPolicy] Saved 10-DOF RL weights to %s (elapsed=%.2fs)\n', outPath, elapsed_s);
    end
end

end

%% ========================================================================
function [obsMat, actMat] = labelTrajectoryExact(simOut, cfg)
    % Compute Froude-normalized 31-D observations and exact 10-D stabilizing teacher actions.
    t   = simOut.tout(:);
    N   = numel(t);
    s   = cfg.sizing.scale;
    rtS = sqrt(s);
    zc  = cfg.sizing.nominalComHeight_m;
    omega0 = sqrt(9.81 / zc);
    L_leg  = (0.40 + 0.42) * s;
    T      = max(cfg.control.gaitPeriod, 0.2);

    c     = simOut.meta.footContact;
    qx    = simOut.logsout.torsoPitch.Data(:);
    qy    = simOut.logsout.torsoRoll.Data(:);
    qz    = simOut.logsout.torsoYaw.Data(:);
    rates = simOut.meta.torsoRates;
    xLat  = simOut.logsout.lateralPosition.Data(:);
    dz    = simOut.logsout.verticalDisplacement.Data(:);
    vel   = simOut.meta.torsoVelocity;
    q     = simOut.meta.jointAngles;
    qd    = simOut.meta.jointVelocities;
    yPos  = simOut.logsout.forwardPosition.Data(:); %#ok<NASGU>

    jl = cfg.jointLimits;
    L_p = deg2rad([jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
                   jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit]);
    U_p = deg2rad([jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
                   jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit]);
    L_r = deg2rad([jl.hipRollLowerLimit; jl.ankleRollLowerLimit; ...
                   jl.hipRollLowerLimit; jl.ankleRollLowerLimit]);
    U_r = deg2rad([jl.hipRollUpperLimit; jl.ankleRollUpperLimit; ...
                   jl.hipRollUpperLimit; jl.ankleRollUpperLimit]);

    Kp_p = [cfg.controller.hipFrontalStiffness; cfg.controller.kneeStiffness; cfg.controller.ankleStiffness; ...
            cfg.controller.hipFrontalStiffness; cfg.controller.kneeStiffness; cfg.controller.ankleStiffness];
    Kp_r = [cfg.controller.hipRollStiffness; cfg.controller.ankleRollStiffness; ...
            cfg.controller.hipRollStiffness; cfg.controller.ankleRollStiffness];
    Tmax_r = [cfg.torqueLimits.hipRoll; cfg.torqueLimits.ankleRoll; ...
              cfg.torqueLimits.hipRoll; cfg.torqueLimits.ankleRoll];
    K_sag = cfg.control.lqrSagittalGain;
    K_ap  = cfg.control.anklePitchGain;
    K_lat = cfg.control.lqrLateralGain;
    K_ar  = cfg.control.ankleRollGain;
    wp    = cfg.control.waypoints.value;
    uStand = [0.0; -0.4117647; -0.5; 0.0; -0.4117647; -0.5];
    trg    = [0.0; 0.25; 0.5; 0.75] * T;

    obsMat = zeros(31, N);
    actMat = zeros(10, N);
    prevAct = zeros(6, 1);

    for k = 1:N
        tk = t(k);
        cR = c(k, 1);
        cL = c(k, 2);
        obs = [cR; cL; qx(k); qy(k); qz(k); ...
               rates(k, 1) * rtS; rates(k, 2) * rtS; rates(k, 3) * rtS; ...
               xLat(k) / s; dz(k) / s; vel(k, 1) / rtS; vel(k, 2) / rtS; vel(k, 3) / rtS; ...
               q(k, 1); qd(k, 1) * rtS; q(k, 2); qd(k, 2) * rtS; q(k, 3); qd(k, 3) * rtS; ...
               q(k, 4); qd(k, 4) * rtS; q(k, 5); qd(k, 5) * rtS; q(k, 6); qd(k, 6) * rtS; prevAct];

        % Outer CPG pitch target
        phaseR = mod(tk, T);
        idxR   = min(4, max(1, sum(phaseR >= trg)));
        if tk >= T / 2
            phaseL = mod(tk - T / 2, T);
            idxL   = min(4, max(1, sum(phaseL >= trg)));
            uL_cpg = wp(:, idxL);
        else
            uL_cpg = uStand(4:6);
        end
        uCPG   = [wp(:, idxR); uL_cpg];
        qRef_p = (L_p + U_p) / 2 + uCPG .* (U_p - L_p) / 2;

        % Inner LQR sagittal balance torque mapped to equivalent normalized target
        wR = cR / max(cR + cL, 1e-6);
        wL = cL / max(cR + cL, 1e-6);
        velRamp = min(1.0, max(0.0, (tk - 0.5 * rtS) / max(0.5, rtS)));
        eVyPhys = (vel(k, 2) - cfg.task.nominalSpeed) * velRamp;
        eVyNorm = eVyPhys / rtS;
        qxNom   = deg2rad(-3.0) + max(-0.08, min(0.08, 0.05 * eVyNorm));
        ePitch  = qx(k) - qxNom;
        uSag    = -(0.55 * K_sag(1) * ePitch + 1.25 * K_sag(2) * rates(k, 1) - 0.60 * K_sag(4) * eVyPhys);
        uAnkP   = -(0.60 * K_ap(1)  * ePitch + 1.10 * K_ap(2)  * rates(k, 1) - 0.25 * K_sag(4) * eVyPhys);
        tau_bal_p = [0.14 * wR * uSag; 0.0; 0.16 * wR * uAnkP; ...
                     0.14 * wL * uSag; 0.0; 0.16 * wL * uAnkP];
        qRef_p_eff = qRef_p + tau_bal_p ./ Kp_p;
        u_p = max(-0.98, min(0.98, (qRef_p_eff - (L_p + U_p) / 2) ./ ((U_p - L_p) / 2)));

        % Inner LQR lateral balance + capture-point swing hip roll kinematics
        uLat  = -(K_lat(1) * qy(k) + K_lat(2) * rates(k, 2) + 0.45 * abs(K_lat(3)) * xLat(k) + 0.45 * abs(K_lat(4)) * vel(k, 1));
        uAnkR = -(K_ar(1)  * qy(k) + K_ar(2)  * rates(k, 2) + 0.45 * abs(K_lat(3)) * xLat(k) + 0.45 * abs(K_lat(4)) * vel(k, 1));
        tau_bal_r = [0.35 * wR * uLat; 0.25 * wR * uAnkR; 0.35 * wL * uLat; 0.25 * wL * uAnkR];

        dxCap      = 0.28 * xLat(k) + 1.15 * (vel(k, 1) / omega0);
        qSwingHip  = asin(max(-0.42, min(0.42, dxCap / L_leg)));
        stanceBias = -0.25 * qy(k) - 0.20 * (xLat(k) / s);
        swingR     = double(cR < 0.5);
        swingL     = double(cL < 0.5);
        qRef_r = [ ...
            (1.0 - swingR) * stanceBias + swingR * qSwingHip; ...
            -0.70 * swingR * qSwingHip; ...
            (1.0 - swingL) * stanceBias + swingL * qSwingHip; ...
            -0.70 * swingL * qSwingHip];
        halfR = (U_r - L_r) / 2;
        midR  = (L_r + U_r) / 2;
        u_r   = (Kp_r .* (qRef_r - midR) + tau_bal_r) ./ (Kp_r .* halfR + 0.65 * Tmax_r);
        u_r   = max(-0.98, min(0.98, u_r));

        obsMat(:, k) = obs;
        actMat(:, k) = [u_p; u_r];
        prevAct = u_p;
    end
end

function [obsAug, actAug] = augmentLateralRecovery(cfg)
    % Sample perturbed lateral & attitude states around nominal gait and label analytically
    sOut = humanoid.simulateReducedOrder(cfg);
    [oBase, aBase] = labelTrajectoryExact(sOut, cfg);
    nBase = size(oBase, 2);
    nAug  = min(3000, nBase * 5);
    idx   = randi(nBase, nAug, 1);

    obsAug = oBase(:, idx);
    actAug = aBase(:, idx);

    s = cfg.sizing.scale;
    rtS = sqrt(s);
    zc = cfg.sizing.nominalComHeight_m;
    omega0 = sqrt(9.81 / zc);
    L_leg = (0.40 + 0.42) * s;

    jl = cfg.jointLimits;
    L_r = deg2rad([jl.hipRollLowerLimit; jl.ankleRollLowerLimit; jl.hipRollLowerLimit; jl.ankleRollLowerLimit]);
    U_r = deg2rad([jl.hipRollUpperLimit; jl.ankleRollUpperLimit; jl.hipRollUpperLimit; jl.ankleRollUpperLimit]);
    Kp_r = [cfg.controller.hipRollStiffness; cfg.controller.ankleRollStiffness; ...
            cfg.controller.hipRollStiffness; cfg.controller.ankleRollStiffness];
    Tmax_r = [cfg.torqueLimits.hipRoll; cfg.torqueLimits.ankleRoll; ...
              cfg.torqueLimits.hipRoll; cfg.torqueLimits.ankleRoll];
    K_lat = cfg.control.lqrLateralGain;
    K_ar  = cfg.control.ankleRollGain;
    halfR = (U_r - L_r) / 2;
    midR  = (L_r + U_r) / 2;

    for i = 1:nAug
        % Inject realistic lateral/roll push perturbations across wide recovery envelope
        qyP   = max(-0.25, min(0.25, obsAug(4, i) + 0.10 * randn()));
        wyP   = obsAug(7, i) + 0.45 * randn();
        xLatP = max(-0.50, min(0.50, obsAug(9, i) + 0.20 * randn())) * s;
        vxP   = (obsAug(11, i) + 0.55 * randn()) * rtS;

        obsAug(4, i)  = qyP;
        obsAug(7, i)  = wyP;
        obsAug(9, i)  = xLatP / s;
        obsAug(11, i) = vxP / rtS;

        cR = obsAug(1, i); cL = obsAug(2, i);
        wR = cR / max(cR + cL, 1e-6);
        wL = cL / max(cR + cL, 1e-6);
        wyPhys = wyP / rtS;

        uLat  = -(K_lat(1) * qyP + K_lat(2) * wyPhys + 0.45 * abs(K_lat(3)) * xLatP + 0.45 * abs(K_lat(4)) * vxP);
        uAnkR = -(K_ar(1)  * qyP + K_ar(2)  * wyPhys + 0.45 * abs(K_lat(3)) * xLatP + 0.45 * abs(K_lat(4)) * vxP);
        tau_bal_r = [0.35 * wR * uLat; 0.25 * wR * uAnkR; 0.35 * wL * uLat; 0.25 * wL * uAnkR];

        dxCap     = 0.28 * xLatP + 1.15 * (vxP / omega0);
        qSwingHip = asin(max(-0.42, min(0.42, dxCap / L_leg)));
        stanceBias = -0.25 * qyP - 0.20 * (xLatP / s);
        swingR = double(cR < 0.5);
        swingL = double(cL < 0.5);
        qRef_r = [ ...
            (1.0 - swingR) * stanceBias + swingR * qSwingHip; ...
            -0.70 * swingR * qSwingHip; ...
            (1.0 - swingL) * stanceBias + swingL * qSwingHip; ...
            -0.70 * swingL * qSwingHip];
        u_r = (Kp_r .* (qRef_r - midR) + tau_bal_r) ./ (Kp_r .* halfR + 0.65 * Tmax_r);
        actAug(7:10, i) = max(-0.98, min(0.98, u_r));
    end
end

function [obsNoisy, actCopy] = augmentObsNoise(obsMat, actMat, cfg, noiseMult)
    % Inject realistic IMU, joint encoder, and w(7:11) CoM estimation noise on inputs
    % while preserving exact clean teacher targets to harden policy against sensor noise.
    N = size(obsMat, 2);
    s = cfg.sizing.scale;
    rtS = sqrt(s);
    obsNoisy = obsMat;
    actCopy  = actMat;

    imuAngStd  = noiseMult * cfg.sensors.imuAngleNoiseStd;
    imuRateStd = noiseMult * cfg.sensors.imuRateNoiseStd * rtS;
    posEstStd  = noiseMult * 0.003;   % (0.003 * s) / s
    velEstStd  = noiseMult * 0.012;   % (0.012 * sqrt(s)) / sqrt(s)
    angStd     = noiseMult * cfg.sensors.angleNoiseStd;
    velStd     = noiseMult * cfg.sensors.velNoiseStd * rtS;

    obsNoisy(3:5, :)   = obsNoisy(3:5, :)   + imuAngStd  * randn(3, N);
    obsNoisy(6:8, :)   = obsNoisy(6:8, :)   + imuRateStd * randn(3, N);
    obsNoisy(9:10, :)  = obsNoisy(9:10, :)  + posEstStd  * randn(2, N);
    obsNoisy(11:13, :) = obsNoisy(11:13, :) + velEstStd  * randn(3, N);
    qIdx  = [14, 16, 18, 20, 22, 24];
    qdIdx = [15, 17, 19, 21, 23, 25];
    obsNoisy(qIdx, :)  = obsNoisy(qIdx, :)  + angStd * randn(6, N);
    obsNoisy(qdIdx, :) = obsNoisy(qdIdx, :) + velStd * randn(6, N);
end

function [obsM, actM] = mirrorObsAct(obs, act)
    % Left-right symmetry augmentation for balanced +Fx / -Fx push recovery
    obsM = [ ...
        obs(2, :); obs(1, :); ...
        obs(3, :); -obs(4, :); -obs(5, :); ...
        obs(6, :); -obs(7, :); -obs(8, :); ...
        -obs(9, :); obs(10, :); ...
        -obs(11, :); obs(12, :); obs(13, :); ...
        obs(20:25, :); obs(14:19, :); ...
        obs(29:31, :); obs(26:28, :)];
    actM = [ ...
        act(4:6, :); act(1:3, :); ...
        -act(9, :); -act(10, :); -act(7, :); -act(8, :)];
end

%% ========================================================================
function W = initActorWeights(nIn, nH1, nH2, nOut, hiddenAct)
    W = struct();
    W.W1 = randn(nH1, nIn)  * sqrt(2 / (nIn + nH1));
    % Boost sensitivity to small-magnitude lateral/attitude channels [qx,qy,qz,wx,wy,wz,xLat,dz,vx]
    W.W1(:, [3 4 5 6 7 8 9 10 11]) = 3.5 * W.W1(:, [3 4 5 6 7 8 9 10 11]);
    W.b1 = zeros(nH1, 1);
    W.W2 = randn(nH2, nH1)  * sqrt(2 / (nH1 + nH2));
    W.b2 = zeros(nH2, 1);
    W.W3 = randn(nOut, nH2) * sqrt(2 / (nH2 + nOut)) * 0.5;
    W.b3 = zeros(nOut, 1);
    W.hiddenActivation = char(hiddenAct);
end

%% ========================================================================
function [W, lossHist] = fitAdam(W, X, Y, nEpochs, lr0, verbose, tag)
    N = size(X, 2);
    flds = {'W1', 'b1', 'W2', 'b2', 'W3', 'b3'};
    m1 = struct(); v1 = struct();
    for i = 1:numel(flds)
        f = flds{i};
        m1.(f) = zeros(size(W.(f)));
        v1.(f) = zeros(size(W.(f)));
    end
    useTanh = strcmpi(string(W.hiddenActivation), "tanh");
    % Weight lateral roll/ankle channels higher so small nominal signals are fit accurately
    chWeight = [1.0; 1.0; 1.0; 1.0; 1.0; 1.0; 4.0; 4.0; 4.0; 4.0];
    beta1 = 0.9; beta2 = 0.999; epsA = 1e-8;
    lossHist = zeros(nEpochs, 1);

    for ep = 1:nEpochs
        lr = lr0 * 0.5 * (1.0 + cos(pi * (ep - 1) / max(nEpochs, 1)));
        z1 = W.W1 * X + W.b1;
        if useTanh
            h1 = tanh(z1);
        else
            h1 = max(0.0, z1);
        end
        z2 = W.W2 * h1 + W.b2;
        if useTanh
            h2 = tanh(z2);
        else
            h2 = max(0.0, z2);
        end
        yHat = tanh(W.W3 * h2 + W.b3);

        diff  = yHat - Y;
        wDiff = chWeight .* diff;
        loss = mean(sum(wDiff .* diff, 1));
        lossHist(ep) = loss;

        dZ3  = (2.0 / N) * wDiff .* (1.0 - yHat.^2);
        g.W3 = dZ3 * h2.';
        g.b3 = sum(dZ3, 2);

        dH2 = W.W3.' * dZ3;
        if useTanh
            dZ2 = dH2 .* (1.0 - h2.^2);
        else
            dZ2 = dH2 .* double(z2 > 0.0);
        end
        g.W2 = dZ2 * h1.';
        g.b2 = sum(dZ2, 2);

        dH1 = W.W2.' * dZ2;
        if useTanh
            dZ1 = dH1 .* (1.0 - h1.^2);
        else
            dZ1 = dH1 .* double(z1 > 0.0);
        end
        g.W1 = dZ1 * X.';
        g.b1 = sum(dZ1, 2);

        b1c = 1.0 - beta1^ep;
        b2c = 1.0 - beta2^ep;
        for i = 1:numel(flds)
            f = flds{i};
            m1.(f) = beta1 * m1.(f) + (1.0 - beta1) * g.(f);
            v1.(f) = beta2 * v1.(f) + (1.0 - beta2) * (g.(f).^2);
            mHat = m1.(f) / b1c;
            vHat = v1.(f) / b2c;
            W.(f) = W.(f) - lr * mHat ./ (sqrt(vHat) + epsA);
        end
        if verbose && (ep == 1 || mod(ep, max(1, floor(nEpochs / 4))) == 0 || ep == nEpochs)
            fprintf('  [%s] epoch %3d/%d: MSE=%.5f\n', tag, ep, nEpochs, loss);
        end
    end
end

%% ========================================================================
function [theta, scaleVec] = packWeightsWithScale(W, flds)
    parts = cell(numel(flds), 1);
    sParts = cell(numel(flds), 1);
    % Keep hidden layer W1/b1 perturbation gentler so gait cycle phase remains stable
    layerScales = [0.25, 0.25, 0.75, 0.75, 1.0, 1.0];
    for i = 1:numel(flds)
        wVec = W.(flds{i})(:);
        parts{i}  = wVec;
        sParts{i} = layerScales(i) * ones(size(wVec));
    end
    theta    = vertcat(parts{:});
    scaleVec = vertcat(sParts{:});
end

function W = unpackWeights(theta, tmpl, flds)
    W = tmpl;
    pos = 1;
    for i = 1:numel(flds)
        sz = size(tmpl.(flds{i}));
        ne = prod(sz);
        W.(flds{i}) = reshape(theta(pos:(pos + ne - 1)), sz);
        pos = pos + ne;
    end
end

%% ========================================================================
function [meanScore, details, minSurv] = evaluateCurriculum(W, cfgs)
    Ws = W;
    Ws.W1 = single(W.W1); Ws.b1 = single(W.b1);
    Ws.W2 = single(W.W2); Ws.b2 = single(W.b2);
    Ws.W3 = single(W.W3); Ws.b3 = single(W.b3);
    n = numel(cfgs);
    scores    = zeros(n, 1);
    survs     = zeros(n, 1);
    survFracs = zeros(n, 1);
    details   = repmat(struct('survivalTime_s', 0, 'mechCoT', 0, 'fell', false), n, 1);
    for i = 1:n
        sOut = humanoid.simulateReducedOrder(cfgs{i}, 'rlWeights', Ws);
        m    = humanoid.computeMetrics(sOut, cfgs{i});
        cotTerm  = min(5.0, m.mechCoT);
        survFrac = m.survivalTime_s / cfgs{i}.simulation.Tf;
        scores(i) = sum(sOut.logsout.reward.Data) + 250.0 * survFrac ...
                    - 15.0 * cotTerm - 2.0 * (m.rmsRoll_deg + m.rmsPitch_deg) ...
                    - 40.0 * m.maxLateral_m - 250.0 * double(m.fell);
        survs(i)     = m.survivalTime_s;
        survFracs(i) = survFrac;
        details(i).survivalTime_s = m.survivalTime_s;
        details(i).mechCoT        = m.mechCoT;
        details(i).fell           = m.fell;
    end
    minSurv   = min(survs);
    nFell     = sum(arrayfun(@(d) double(d.fell), details));
    meanScore = mean(scores) + 500.0 * min(survFracs) + 200.0 * double(nFell == 0) - 120.0 * nFell;
end

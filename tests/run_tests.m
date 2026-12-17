function results = run_tests(opts)
%RUN_TESTS Verification test suite for HumanoidRobot_GSC2026.
%   results = run_tests() executes unit, static, integration, and report
%   consistency tests in base MATLAB (`matlab -batch`), throwing an error if
%   any test fails.
%
%   Optional Name-Value Arguments:
%     runExperiments - Run full run_experiments('Mode','reduced') check (default true)
%     verbose        - Print per-test PASS/FAIL diagnostics (default true)

arguments
    opts.runExperiments (1,1) logical = true
    opts.verbose (1,1) logical = true
end

thisFile = mfilename('fullpath');
testsDir = fileparts(thisFile);
repoRoot = fileparts(testsDir);
srcDir   = fullfile(repoRoot, 'src');
addpath(srcDir);

tests = { ...
    @testRobotConfigFroudeInvariants, ...
    @testSynthesizeControllersCARE, ...
    @testComputeMetrics, ...
    @testOptimizeGainsReduced, ...
    @testBuildHumanoidModelsStaticAndFixes, ...
    @testSimulateReducedOrderAndParity, ...
    @testPhase2ConfigSynthesisMetricsCodesign, ...
    @testPhase2ModulesAndSimulations, ...
    @testBuildHumanoidModelsPhase2StaticAndParity, ...
    @testHydraulicAndPneumaticActuators, ...
    @testArticulatedDynamicsAndCoupling, ...
    @testPhase3FeaturesAndTasks, ...
    @testTrainRlPolicySmoke, ...
    @testSimulinkModelsIfLicensed, ...
    @testRunExperimentsAndDocsConsistency};

passed = 0;
failed = 0;
records = struct('name', {}, 'passed', {}, 'message', {}, 'elapsed_s', {});

for i = 1:numel(tests)
    fn = tests{i};
    name = func2str(fn);
    t0 = tic;
    try
        msg = fn(repoRoot, opts);
        dt = toc(t0);
        passed = passed + 1;
        records(end+1) = struct('name', name, 'passed', true, 'message', string(msg), 'elapsed_s', dt); %#ok<AGROW>
        if opts.verbose
            fprintf('[PASS] %-40s (%.2fs) %s\n', name, dt, msg);
        end
    catch ME
        dt = toc(t0);
        failed = failed + 1;
        records(end+1) = struct('name', name, 'passed', false, 'message', string(ME.message), 'elapsed_s', dt); %#ok<AGROW>
        if opts.verbose
            fprintf('[FAIL] %-40s (%.2fs) %s\n', name, dt, ME.message);
            if ~isempty(ME.stack)
                fprintf('       at %s:%d\n', ME.stack(1).file, ME.stack(1).line);
            end
        end
    end
end

results = struct('passed', passed, 'failed', failed, 'total', numel(tests), 'records', records);
fprintf('\n=== Test Summary: %d/%d passed, %d failed ===\n', passed, numel(tests), failed);
if failed > 0
    error('humanoid:tests:Failed', '%d of %d tests failed.', failed, numel(tests));
end
end

%% 1. RobotConfig Froude scaling invariants & options
function msg = testRobotConfigFroudeInvariants(~, ~)
    scales = [0.5, 1.0, 1.5];
    cfgs = cell(size(scales));
    for i = 1:numel(scales)
        cfgs{i} = humanoid.RobotConfig('scale', scales(i));
    end
    c0 = cfgs{2}; % scale = 1.0

    for i = 1:numel(scales)
        s = scales(i);
        c = cfgs{i};
        assertClose(c.sizing.scale, s, 1e-12, 'sizing.scale');
        assertClose(c.sizing.massScale, s^3, 1e-12, 'massScale');
        assertClose(c.sizing.inertiaScale, s^5, 1e-12, 'inertiaScale');
        assertClose(c.sizing.footScale, s, 1e-12, 'footScale');
        assertClose(c.sizing.footScaleRel, 1.0, 1e-12, 'footScaleRel');
        assertClose(c.sizing.timeScale, sqrt(s), 1e-12, 'timeScale');
        assertClose(c.sizing.forceScale, s^3, 1e-12, 'forceScale');
        assertClose(c.sizing.torqueScale, s^4, 1e-12, 'torqueScale');
        assertClose(c.sizing.nominalHeight_m, c0.sizing.nominalHeight_m * s, 1e-12, 'nominalHeight_m');
        assertClose(c.sizing.nominalComHeight_m, c0.sizing.nominalComHeight_m * s, 1e-12, 'nominalComHeight_m');
        assertClose(c.sizing.nominalMass_kg, c0.sizing.nominalMass_kg * s^3, 1e-12, 'nominalMass_kg');

        % Contact, joint PD, task, actuator Froude invariants
        assertClose(c.contact.stiffness, c0.contact.stiffness * s^2, 1e-12, 'contact.stiffness');
        assertClose(c.contact.damping, c0.contact.damping * s^2.5, 1e-12, 'contact.damping');
        assertClose(c.controller.hipFrontalStiffness, c0.controller.hipFrontalStiffness * s^4, 1e-12, 'hipK');
        assertClose(c.controller.hipFrontalDamping, c0.controller.hipFrontalDamping * s^4.5, 1e-12, 'hipD');
        assertClose(c.torqueLimits.hipFrontal, c0.torqueLimits.hipFrontal * s^4, 1e-12, 'torqueLimit');
        assertClose(c.control.gaitPeriod, c0.control.gaitPeriod * sqrt(s), 1e-12, 'gaitPeriod');
        assertClose(c.actuator.seaStiffness, c0.actuator.seaStiffness * s^4, 1e-12, 'seaStiffness');
        assertClose(c.actuator.seaDamping, c0.actuator.seaDamping * s^4.5, 1e-12, 'seaDamping');
        assertClose(c.control.taskSchedule.crouchDepth, 0.25 * s, 1e-12, 'crouchDepth');
        assertClose(c.task.nominalSpeed, c0.task.nominalSpeed * sqrt(s), 1e-12, 'nominalSpeed');
    end

    % Independent sizing & task overrides
    cCustom = humanoid.RobotConfig('scale', 1.2, 'footScale', 1.3, ...
        'crouchDepth', 0.35, 'enableStateflowTask', true, ...
        'tStop', 4.0, 'tCrouch', 7.0, 'tRecover', 10.0);
    assertClose(cCustom.sizing.footScale, 1.2 * 1.3, 1e-12, 'independent footScale');
    assertClose(cCustom.sizing.footScaleRel, 1.3, 1e-12, 'footScaleRel');
    assertClose(cCustom.control.taskSchedule.crouchDepth, 0.35, 1e-12, 'custom crouchDepth');
    assert(cCustom.control.enableStateflowTask == 1 && cCustom.task.enableStateflow == 1, 'enableStateflowTask');
    assertClose(cCustom.task.tStop, 4.0, 1e-12, 'tStop');
    assertClose(cCustom.task.tCrouch, 7.0, 1e-12, 'tCrouch');
    assertClose(cCustom.task.tRecover, 10.0, 1e-12, 'tRecover');

    % 6 vs 10 DOF & mode coverage
    c6 = humanoid.RobotConfig('enableRoll', false);
    assert(c6.dofs.enableRoll == 0 && c6.dofs.numActiveLegDofs == 6, '6-DOF config mismatch');
    c10 = humanoid.RobotConfig('enableRoll', true);
    assert(c10.dofs.enableRoll == 1 && c10.dofs.numActiveLegDofs == 10, '10-DOF config mismatch');

    actModes = {'Ideal', 'DC_Motor', 'SEA_Compliant'};
    for m = 1:3
        ca = humanoid.RobotConfig('actuatorMode', actModes{m});
        assert(ca.actuator.mode == m, 'actuatorMode mismatch');
    end
    archModes = {'CPG_OpenLoop', 'Nested_Balance_CPG', 'RL_Policy', 'Hybrid_RL_Nested'};
    for m = 1:4
        ca = humanoid.RobotConfig('archMode', archModes{m});
        assert(ca.control.archMode == m, 'archMode mismatch');
    end

    msg = 'Froude scaling & option variants verified across s=0.5,1.0,1.5';
end

%% 2. synthesizeControllers pure-MATLAB CARE LQR solver accuracy
function msg = testSynthesizeControllersCARE(~, ~)
    scales = [0.5, 1.0, 1.5];
    maxResidual = 0;
    for i = 1:numel(scales)
        s = scales(i);
        cfg = humanoid.RobotConfig('scale', s, 'synthesize', false);
        [cfg, info] = humanoid.synthesizeControllers(cfg);

        [resSag, maxEigSag] = checkCareSystem(info.A_sag, info.B_sag, info.Q_sag, info.R_sag, cfg.control.lqrSagittalGain);
        [resLat, maxEigLat] = checkCareSystem(info.A_lat, info.B_lat, info.Q_lat, info.R_lat, cfg.control.lqrLateralGain);
        [resAp,  maxEigAp]  = checkCareSystem(info.A_ap,  info.B_ap,  info.Q_ap,  info.R_ap,  cfg.control.anklePitchGain);
        [resAr,  maxEigAr]  = checkCareSystem(info.A_ar,  info.B_ar,  info.Q_ar,  info.R_ar,  cfg.control.ankleRollGain);

        maxResidual = max([maxResidual, resSag, resLat, resAp, resAr]);
        assert(maxResidual < 1e-10, sprintf('CARE residual too large: %.3e', maxResidual));
        assert(all([maxEigSag, maxEigLat, maxEigAp, maxEigAr] < 0), 'Unstable closed-loop eigenvalues');

        % Capture-point & braking fields
        expectedOmega = sqrt(9.81 / cfg.sizing.nominalComHeight_m);
        assertClose(cfg.control.lipmNaturalFreq, expectedOmega, 1e-12, 'lipmNaturalFreq');
        assertClose(cfg.control.capturePointTimeConst, 1/expectedOmega, 1e-12, 'capturePointTimeConst');
        assertClose(cfg.control.brakingGain(1), abs(cfg.control.lqrSagittalGain(4)), 1e-12, 'brakingGain(1)');
        assertClose(cfg.control.brakingGain(2), abs(cfg.control.lqrLateralGain(4)), 1e-12, 'brakingGain(2)');
    end

    msg = sprintf('max Riccati residual=%.2e (<1e-10), all poles stable', maxResidual);
end

function [res, maxRealEig] = checkCareSystem(A, B, Q, R, K)
    Acl = A - B * K;
    eigsCl = eig(Acl);
    maxRealEig = max(real(eigsCl));
    assert(maxRealEig < 0, 'Closed-loop matrix A-B*K is not Hurwitz');
    n = size(A, 1);
    M = kron(eye(n), Acl') + kron(Acl', eye(n));
    rhs = -(Q + K' * R * K);
    P = reshape(M \ rhs(:), n, n);
    P = 0.5 * (P + P');
    ricRes = norm(A' * P + P * A - P * B * (R \ B') * P + Q, 'fro');
    gainRes = norm(R \ (B' * P) - K, 'fro');
    res = max(ricRes, gainRes);
end

%% 3. computeMetrics accuracy (synthetic, Map, yaw qz fall, CoT, empty/short)
function msg = testComputeMetrics(~, ~)
    cfg = humanoid.RobotConfig('Tf', 10.0, 'Ts', 0.025, 'actuatorMode', 'DC_Motor');
    t = (0:0.025:10.0).';
    n = numel(t);
    v = 1.0;

    % Synthetic nominal walking run (struct)
    simNom = struct();
    simNom.tout = t;
    simNom.forwardPosition = v * t;
    simNom.lateralPosition = 0.02 * sin(2*pi*t);
    simNom.verticalDisplacement = zeros(n, 1);
    simNom.torsoPitch = deg2rad(2.0) * ones(n, 1);
    simNom.torsoRoll  = deg2rad(1.0) * sin(t);
    simNom.torsoYaw   = zeros(n, 1);
    simNom.mechPower  = 100.0 * ones(n, 1);
    simNom.elecPower  = 150.0 * ones(n, 1);
    simNom.jointTorques = 25.0 * ones(n, 10);
    simNom.motorCurrents = 5.0 * ones(n, 10);
    simNom.isdone = zeros(n, 1);

    m = humanoid.computeMetrics(simNom, cfg);
    assertClose(m.distance_m, 10.0, 1e-9, 'distance_m');
    assertClose(m.survivalTime_s, 10.0, 1e-9, 'survivalTime_s');
    assertClose(m.meanSpeed_mps, 1.0, 1e-9, 'meanSpeed_mps');
    assertClose(m.mechEnergy_J, 1000.0, 1e-6, 'mechEnergy_J');
    assertClose(m.elecEnergy_J, 1500.0, 1e-6, 'elecEnergy_J');
    expectedDenom = cfg.sizing.nominalMass_kg * 9.81 * 10.0;
    assertClose(m.mechCoT, 1000.0 / expectedDenom, 1e-9, 'mechCoT');
    assertClose(m.elecCoT, 1500.0 / expectedDenom, 1e-9, 'elecCoT');
    assertClose(m.peakTorque_Nm, 25.0, 1e-9, 'peakTorque_Nm');
    assertClose(m.peakCurrent_A, 5.0, 1e-9, 'peakCurrent_A');
    assert(~m.fell && m.stopReason == "completed", 'Nominal run should complete without falling');

    % containers.Map parity check
    mp = containers.Map('KeyType', 'char', 'ValueType', 'any');
    mp('tout') = t;
    mp('forwardPosition') = simNom.forwardPosition;
    mp('lateralPosition') = simNom.lateralPosition;
    mp('verticalDisplacement') = simNom.verticalDisplacement;
    mp('torsoPitch') = simNom.torsoPitch;
    mp('torsoRoll') = simNom.torsoRoll;
    mp('torsoYaw') = simNom.torsoYaw;
    mp('mechPower') = simNom.mechPower;
    mp('elecPower') = simNom.elecPower;
    mp('jointTorques') = simNom.jointTorques;
    mp('motorCurrents') = simNom.motorCurrents;
    mp('isdone') = simNom.isdone;
    mMap = humanoid.computeMetrics(mp, cfg);
    assertClose(mMap.mechCoT, m.mechCoT, 1e-12, 'Map vs struct mechCoT');
    assertClose(mMap.elecCoT, m.elecCoT, 1e-12, 'Map vs struct elecCoT');
    assert(mMap.stopReason == m.stopReason, 'Map vs struct stopReason');

    % Yaw qz fall detection (>= 30 deg)
    simYaw = simNom;
    simYaw.torsoYaw(end) = deg2rad(32.0);
    mYaw = humanoid.computeMetrics(simYaw, cfg);
    assert(mYaw.fell && mYaw.stopReason == "fell_angle", 'Yaw >= 30 deg must trigger fell_angle');
    assert(mYaw.rmsYaw_deg > 0, 'rmsYaw_deg should be populated');

    % Empty & single-sample trajectories
    simEmpty = struct('tout', []);
    mEmpty = humanoid.computeMetrics(simEmpty, cfg);
    assert(mEmpty.survivalTime_s == 0 && mEmpty.distance_m == 0 && isinf(mEmpty.mechCoT) && ...
        mEmpty.stopReason == "empty_trajectory", 'Empty trajectory handling mismatch');

    simSingle = struct('tout', 0.0, 'forwardPosition', 0.0);
    mSingle = humanoid.computeMetrics(simSingle, cfg);
    assert(mSingle.survivalTime_s == 0 && mSingle.mechEnergy_J == 0, 'Single-sample trajectory mismatch');

    msg = 'Struct & containers.Map CoT, energy, yaw fall, empty/short verified';
end

%% 4. optimizeGains in reduced mode & fminsearch fallback
function msg = testOptimizeGainsReduced(~, ~)
    % Surrogate check across all 3 optimization modes
    cfgBase = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'actuatorMode', 'SEA_Compliant', 'Tf', 6.0);
    for modeName = ["balance_gains", "sea_stiffness", "joint_params"]
        [bestCfg, res] = humanoid.optimizeGains(cfgBase, ...
            'mode', modeName, 'simMode', 'reduced', 'method', 'fminsearch', ...
            'maxEval', 8, 'evalFcn', @(c) mockMetricsForOpt(c));
        assert(isstruct(bestCfg) && res.simMode == "reduced" && res.methodUsed == "fminsearch", ...
            sprintf('optimizeGains surrogate failed for mode %s', modeName));
        assert(~isempty(res.history), 'Expected non-empty optimization history');
    end

    % Live reduced-order optimization check (requires simulateReducedOrder)
    assert(~isempty(which('humanoid.simulateReducedOrder')), ...
        'humanoid.simulateReducedOrder not found on path');
    [bestCfgLive, resLive] = humanoid.optimizeGains(cfgBase, ...
        'mode', 'sea_stiffness', 'simMode', 'reduced', 'maxEval', 6);
    assert(isstruct(bestCfgLive) && resLive.simMode == "reduced", 'Live reduced optimizeGains failed');
    assert(isfinite(resLive.fval) && resLive.bestMetrics.survivalTime_s > 0, 'Live reduced opt invalid metrics');

    msg = sprintf('Surrogate (3 modes) + live reduced opt PASS (method=%s, best fval=%.3f)', ...
        resLive.methodUsed, resLive.fval);
end

function m = mockMetricsForOpt(cfgTrial)
    kRatio = cfgTrial.actuator.seaStiffness / (350.0 * cfgTrial.sizing.scale^4);
    m = struct( ...
        'distance_m', 5.0, 'survivalTime_s', cfgTrial.simulation.Tf, 'meanSpeed_mps', 0.9, ...
        'mechEnergy_J', 400.0 + 50.0*(kRatio - 1.2)^2, 'elecEnergy_J', 500.0, ...
        'mechCoT', 0.35 + 0.2*(kRatio - 1.2)^2, 'elecCoT', 0.45 + 0.2*(kRatio - 1.2)^2, ...
        'peakTorque_Nm', 40.0, 'peakCurrent_A', 8.0, ...
        'rmsPitch_deg', 2.0, 'rmsRoll_deg', 1.5, 'rmsYaw_deg', 0.5, ...
        'maxLateral_m', 0.05, 'fell', false, 'stopReason', "completed");
end

%% 5. build_humanoid_models.m static check & verification of all bug fixes
function msg = testBuildHumanoidModelsStaticAndFixes(repoRoot, ~)
    buildFile = fullfile(repoRoot, 'src', 'build_humanoid_models.m');
    issues = checkcode(buildFile, '-id');
    assert(isempty(issues), sprintf('checkcode reported %d issues in build_humanoid_models.m', numel(issues)));
    txt = fileread(buildFile);

    % 1) Roll joint damping units & s^4 / s^4.5 lock scaling
    assert(contains(txt, '''DampingCoefficientUnits'', ''N*m/(rad/s)'''), ...
        'Missing DampingCoefficientUnits N*m/(rad/s) in buildRollJointSubsystem');
    assert(contains(txt, '''SpringStiffness'', ''(1 - enableRoll) * 3000 * torqueScale'''), ...
        'Missing torqueScale (s^4) SpringStiffness lock scaling');
    assert(contains(txt, '2.5 * dampingScale + (1 - enableRoll) * 40 * dampingScale'), ...
        'Missing dampingScale (s^4.5) DampingCoefficient lock scaling');
    assert(~contains(txt, '40 * inertiaScale') && ~contains(txt, '3000 * inertiaScale'), ...
        'Legacy inertiaScale lock scaling still present');

    % 2) DelayY scaling & RewardAndDone TaskState wiring
    assert(contains(txt, '''0.2674 * cfg.sizing.scale'''), ...
        'DelayY InitialOutput must be scaled by cfg.sizing.scale');
    assert(contains(txt, 'RewardAndDone/7'), 'TaskState must be wired to RewardAndDone/7');

    % 3) Stateflow Task Supervisor sensor-driven transitions & footScale
    assert(contains(txt, 'WALK -> RECOVER') && contains(txt, 'RECOVER -> WALK'), ...
        'Missing sensor-driven Stateflow recovery transitions');
    assert(contains(txt, '[footScale, footScale, scale]') || contains(txt, '[footScale footScale scale]'), ...
        'Missing footScale scaling on foot contacts/CoM');

    % 4) Extract and execute ControlLaw, ActuatorModel, RewardAndDone in temp folder
    tmpDir = tempname;
    mkdir(tmpDir);
    addpath(tmpDir);
    cleanupTmp = onCleanup(@() cleanupTempDir(tmpDir));

    writeExtractedBlock(txt, 'getControlLawCode',    fullfile(tmpDir, 'ControlLaw.m'));
    writeExtractedBlock(txt, 'getActuatorModelCode', fullfile(tmpDir, 'ActuatorModel.m'));
    writeExtractedBlock(txt, 'getRewardAndDoneCode', fullfile(tmpDir, 'RewardAndDone.m'));

    for fnName = {'ControlLaw.m', 'ActuatorModel.m', 'RewardAndDone.m'}
        subIss = checkcode(fullfile(tmpDir, fnName{1}), '-id');
        assert(isempty(subIss), sprintf('checkcode failed on extracted %s (%d issues)', fnName{1}, numel(subIss)));
    end

    % 4a) RewardAndDone: stall guard active only during WALK (taskState==1) or disabled Stateflow
    clear RewardAndDone;
    pRew = [1; 1; 5e-4; 25; 2.5; 0.025; 0.5; 1.0; 30; 2.0; 1.0; 1.0];
    torsoNom = zeros(11, 1);
    [~, dStop]   = RewardAndDone(torsoNom, 0.5, 0.5, 10, 5.0, pRew, 2); % STOPPING -> no stall
    [~, dCrouch] = RewardAndDone(torsoNom, 0.5, 0.5, 10, 8.0, pRew, 3); % CROUCH -> no stall
    [~, dReent]  = RewardAndDone(torsoNom, 0.5, 0.5, 10, 12.0, pRew, 1); % Re-entry into WALK -> grace window
    [~, dWalk]   = RewardAndDone(torsoNom, 0.5, 0.5, 10, 15.0, pRew, 1); % Stalled > 2s after re-entry -> done
    assert(dStop == 0 && dCrouch == 0 && dReent == 0, ...
        'RewardAndDone falsely triggered stall during STOPPING/CROUCH or WALK re-entry');
    assert(dWalk == 1, 'RewardAndDone failed to trigger stall during WALK');

    % 4b) ControlLaw: Froude-normalized RL output invariance & K_sag(3:4) braking
    clear ControlLaw;
    rlPath = fullfile(repoRoot, 'models', 'rl_actor_weights.mat');
    assert(exist(rlPath, 'file') == 2, 'models/rl_actor_weights.mat not found');
    rlS = load(rlPath, 'rlWeights');
    rlW = rlS.rlWeights;

    c1 = humanoid.RobotConfig('scale', 1.0, 'archMode', 'Hybrid_RL_Nested', 'enableRoll', true);
    c2 = humanoid.RobotConfig('scale', 1.5, 'archMode', 'Hybrid_RL_Nested', 'enableRoll', true);
    p1 = buildCtrlVec(c1);
    p2 = buildCtrlVec(c2);

    qBase = zeros(10, 1); qBase(1:6) = [-0.2; 0.4; -0.1; -0.2; 0.4; -0.1];
    qdBase = 0.3 * ones(10, 1);
    torso1 = [0.04; -0.02; 0.01; 0.1; -0.05; 0.02; 0.08; -0.03; 0.12; 0.85; -0.04];
    s2 = 1.5; rt2 = sqrt(s2);
    torso2 = [0.04; -0.02; 0.01; 0.1/rt2; -0.05/rt2; 0.02/rt2; 0.08*s2; -0.03*s2; 0.12*rt2; 0.85*rt2; -0.04*rt2];
    qd2 = qdBase / rt2;

    clear ControlLaw;
    [~, rl1] = ControlLaw(2.0, [1; 1], torso1, [qBase; qdBase], 1.0, zeros(6,1), 1, 1.0, 0.0, p1, rlW);
    clear ControlLaw;
    [~, rl2] = ControlLaw(2.0*rt2, [1; 1], torso2, [qBase; qd2], 1.0*s2, zeros(6,1), 1, 1.0, 0.0, p2, rlW);
    assert(max(abs(rl1 - rl2)) < 1e-10, sprintf('RL Froude invariance failed: diff=%.3e', max(abs(rl1 - rl2))));

    % Check K_sag(3:4) has active effect during STOPPING (taskState==2)
    cZeroK34 = c1; cZeroK34.control.lqrSagittalGain(3:4) = 0;
    p1z = buildCtrlVec(cZeroK34);
    clear ControlLaw;
    [tauWithK34, ~] = ControlLaw(6.5, [1; 1], torso1, [qBase; qdBase], 4.0, zeros(6,1), 2, 0.0, 0.0, p1, rlW);
    clear ControlLaw;
    [tauNoK34, ~]   = ControlLaw(6.5, [1; 1], torso1, [qBase; qdBase], 4.0, zeros(6,1), 2, 0.0, 0.0, p1z, rlW);
    assert(norm(tauWithK34 - tauNoK34) > 1e-3, 'K_sag(3:4) did not affect STOPPING control torques');

    % Check swing-leg lateral capture-point bias when right leg is in swing (cR=0, cL=1)
    cNeg = humanoid.RobotConfig('scale', 1.0, 'archMode', 'Nested_Balance_CPG', 'enableRoll', true);
    pNeg = buildCtrlVec(cNeg);
    torsoLeftDrift  = [0; 0; 0; 0; 0; 0; -0.05; 0; -0.25; 0.8; 0];
    torsoRightDrift = [0; 0; 0; 0; 0; 0;  0.05; 0;  0.25; 0.8; 0];
    clear ControlLaw;
    tauSwL = ControlLaw(2.0, [0; 1], torsoLeftDrift,  zeros(20,1), 1.0, zeros(6,1), 1, 1.0, 0.0, pNeg, rlW);
    clear ControlLaw;
    tauSwR = ControlLaw(2.0, [0; 1], torsoRightDrift, zeros(20,1), 1.0, zeros(6,1), 1, 1.0, 0.0, pNeg, rlW);
    assert(tauSwR(7) > tauSwL(7), 'Swing-leg capture-point bias did not steer right hip roll with lateral excursion');

    % Check Ts-invariant EMA filter (two steps of Ts=0.0125 approx one step of Ts=0.025)
    cTsA = cNeg; cTsA.simulation.Ts = 0.025;  pTsA = buildCtrlVec(cTsA);
    cTsB = cNeg; cTsB.simulation.Ts = 0.0125; pTsB = buildCtrlVec(cTsB);
    clear ControlLaw;
    ControlLaw(0.0, [1;1], zeros(11,1), zeros(20,1), 0.0, zeros(6,1), 1, 1.0, 0.0, pTsA, rlW);
    tauTsA = ControlLaw(0.025, [1;1], zeros(11,1), zeros(20,1), 0.0, zeros(6,1), 2, 0.0, 0.0, pTsA, rlW);
    clear ControlLaw;
    ControlLaw(0.0, [1;1], zeros(11,1), zeros(20,1), 0.0, zeros(6,1), 1, 1.0, 0.0, pTsB, rlW);
    ControlLaw(0.0125, [1;1], zeros(11,1), zeros(20,1), 0.0, zeros(6,1), 2, 0.0, 0.0, pTsB, rlW);
    tauTsB = ControlLaw(0.025, [1;1], zeros(11,1), zeros(20,1), 0.0, zeros(6,1), 2, 0.0, 0.0, pTsB, rlW);
    assert(norm(tauTsA(1:6) - tauTsB(1:6)) < 1e-6, ...
        sprintf('Ts-invariant EMA mismatch: %.3e', norm(tauTsA(1:6) - tauTsB(1:6))));

    % 4c) ActuatorModel: SEA motor velocity damping & sign-aware etaGear
    cSea = humanoid.RobotConfig('actuatorMode', 'SEA_Compliant');
    pAct = [cSea.actuator.mode; cSea.actuator.gearRatio; cSea.actuator.Kt; cSea.actuator.Ke; cSea.actuator.Ra; ...
        cSea.actuator.Vmax; cSea.actuator.Imax; cSea.actuator.Jrotor; cSea.actuator.bRotor; cSea.actuator.etaGear; ...
        cSea.actuator.seaStiffness; cSea.actuator.seaDamping; ...
        cSea.torqueLimits.hipFrontal; cSea.torqueLimits.knee; cSea.torqueLimits.ankle; ...
        cSea.torqueLimits.hipRoll; cSea.torqueLimits.ankleRoll];
    q0 = zeros(10,1); qd0 = zeros(10,1);
    tauCmd = 20 * ones(10,1);
    [~, I_slow, ~, ~, wdotSlow] = ActuatorModel(tauCmd, [q0; qd0], q0, 0.2*ones(10,1), pAct);
    [~, I_fast, ~, ~, wdotFast] = ActuatorModel(tauCmd, [q0; qd0], q0, 1.0*ones(10,1), pAct);
    assert(all(I_fast < I_slow) && all(wdotFast < wdotSlow), ...
        'SEA motor velocity damping kdSea did not reduce motor current/acceleration');

    % DC_Motor driving vs braking etaGear sign awareness
    pActDc = pAct; pActDc(1) = 2;
    [tauDrv, I_drv] = ActuatorModel(30*ones(10,1), [q0; 1.0*ones(10,1)], q0, qd0, pActDc);
    [tauBrk, I_brk] = ActuatorModel(30*ones(10,1), [q0; -1.0*ones(10,1)], q0, qd0, pActDc);
    assert(all(abs(I_drv) > abs(I_brk)) && all(tauDrv > 0) && all(tauBrk > 0), ...
        'DC_Motor etaGear sign-aware power flow check failed');

    clear cleanupTmp;
    msg = 'checkcode clean + all 5 build_humanoid_models fixes verified dynamically';
end

function cleanupTempDir(d)
    try
        rmpath(d);
    catch
    end
    if exist(d, 'dir')
        rmdir(d, 's');
    end
end

function writeExtractedBlock(srcText, helperName, outPath)
    pat = ['function code = ' helperName '\(\)\s*\n\s*code = sprintf\(\[(.*?)\]\);'];
    tok = regexp(srcText, pat, 'tokens', 'once');
    assert(~isempty(tok), ['Could not locate ' helperName ' in build_humanoid_models.m']);
    bodyExpr = ['[' tok{1} ']'];
    codeStr = sprintf(eval(bodyExpr));
    fid = fopen(outPath, 'w');
    assert(fid ~= -1, ['Failed to open temp file ' outPath]);
    c = onCleanup(@() fclose(fid));
    fwrite(fid, codeStr, 'char');
end

function p = buildCtrlVec(cfg)
    p = [cfg.control.archMode; cfg.dofs.enableRoll; cfg.control.gaitPeriod; cfg.sizing.scale; cfg.task.nominalSpeed; ...
        cfg.control.waypoints.value(:); ...
        cfg.jointLimits.hipFrontalLowerLimit; cfg.jointLimits.kneeLowerLimit; cfg.jointLimits.ankleLowerLimit; ...
        cfg.jointLimits.hipFrontalUpperLimit; cfg.jointLimits.kneeUpperLimit; cfg.jointLimits.ankleUpperLimit; ...
        cfg.controller.hipFrontalStiffness; cfg.controller.kneeStiffness; cfg.controller.ankleStiffness; ...
        cfg.controller.hipRollStiffness; cfg.controller.ankleRollStiffness; ...
        cfg.controller.hipFrontalDamping; cfg.controller.kneeDamping; cfg.controller.ankleDamping; ...
        cfg.controller.hipRollDamping; cfg.controller.ankleRollDamping; ...
        cfg.torqueLimits.hipFrontal; cfg.torqueLimits.knee; cfg.torqueLimits.ankle; ...
        cfg.torqueLimits.hipRoll; cfg.torqueLimits.ankleRoll; ...
        cfg.control.lqrSagittalGain(:); cfg.control.lqrLateralGain(:); ...
        cfg.control.anklePitchGain(:); cfg.control.ankleRollGain(:); ...
        cfg.simulation.Ts; cfg.control.taskSchedule.crouchDepth; cfg.sizing.nominalComHeight_m];
end

%% 6. simulateReducedOrder execution & parity with build_humanoid_models.m
function msg = testSimulateReducedOrderAndParity(repoRoot, ~)
    assert(~isempty(which('humanoid.simulateReducedOrder')), ...
        'humanoid.simulateReducedOrder not found');
    simFile = fullfile(repoRoot, 'src', '+humanoid', 'simulateReducedOrder.m');
    assert(isempty(checkcode(simFile, '-id')), 'checkcode issues in simulateReducedOrder.m');

    % 1) Verify all 13 logsout signals & computeMetrics compatibility
    cfg = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, ...
        'actuatorMode', 'SEA_Compliant', 'enableStateflowTask', true, 'Tf', 14.0);
    simOut = humanoid.simulateReducedOrder(cfg);
    expectedSigs = {'torsoPitch', 'torsoRoll', 'torsoYaw', 'lateralPosition', ...
        'verticalDisplacement', 'forwardPosition', 'mechPower', 'elecPower', ...
        'jointTorques', 'motorCurrents', 'taskState', 'reward', 'isdone'};
    for k = 1:numel(expectedSigs)
        assert(isfield(simOut.logsout, expectedSigs{k}), ...
            sprintf('Missing logsout signal: %s', expectedSigs{k}));
    end
    m = humanoid.computeMetrics(simOut, cfg);
    assert(~m.fell && m.survivalTime_s >= 13.9, 'SEA+Stateflow reduced run failed prematurely');
    statesVisited = unique(round(simOut.logsout.taskState.Data(:)));
    assert(all(ismember([1; 2; 3; 4], statesVisited)), ...
        'Stateflow task cycle did not visit all 4 states [1 2 3 4]');
    assert(min(simOut.logsout.verticalDisplacement.Data(:)) < -0.20, ...
        'Crouch phase did not lower torso verticalDisplacement');

    % 2) Verify all 4 archModes + RL weights + sensor noise + push
    for am = {'CPG_OpenLoop', 'Nested_Balance_CPG', 'RL_Policy', 'Hybrid_RL_Nested'}
        cAm = humanoid.RobotConfig('archMode', am{1}, 'enableNoise', true, 'Tf', 3.0);
        sAm = humanoid.simulateReducedOrder(cAm);
        mAm = humanoid.computeMetrics(sAm, cAm);
        assert(mAm.survivalTime_s > 0 && isfinite(mAm.distance_m), ...
            sprintf('archMode %s failed in simulateReducedOrder', am{1}));
    end

    % 3) Verify Froude scaling across s = 0.5, 1.5
    for s = [0.5, 1.5]
        cSc = humanoid.RobotConfig('scale', s, 'archMode', 'Nested_Balance_CPG', 'Tf', 6.0*sqrt(s));
        sSc = humanoid.simulateReducedOrder(cSc);
        mSc = humanoid.computeMetrics(sSc, cSc);
        assert(~mSc.fell && mSc.distance_m > 0, sprintf('Scale %.2f failed', s));
    end

    % 4) Parity check: verify build_humanoid_models.m RewardAndDone & ActuatorModel match simulateReducedOrder
    buildTxt = fileread(fullfile(repoRoot, 'src', 'build_humanoid_models.m'));
    assert(contains(buildTxt, 'alpha = 1.0 - exp(-Ts / tauFilt)'), 'Missing Ts-invariant EMA in build_humanoid_models');
    assert(contains(buildTxt, 'kdSea  = 0.25 * sqrt(Jref * max(Ksea, 1e-3))'), 'Missing kdSea in build_humanoid_models');
    simTxt = fileread(simFile);
    assert(contains(simTxt, 'alpha   = 1.0 - exp(-Ts / tauFilt)') || contains(simTxt, '1.0 - exp(-Ts / tauFilt)'), ...
        'EMA filter mismatch in simulateReducedOrder.m');
    assert(contains(simTxt, '0.25 * sqrt(Jref * max(Ksea, 1e-3))'), ...
        'SEA kdSea formula mismatch in simulateReducedOrder.m');

    msg = sprintf('All 13 signals, 4 archModes, Stateflow [1..4], and builder parity verified');
end

%% 7. Phase 2 Config, CARE Yaw LQR, Metrics & Morphology Co-design
function msg = testPhase2ConfigSynthesisMetricsCodesign(~, ~)
    c = humanoid.RobotConfig( ...
        'enableRoll', true, 'enableYaw', true, 'enableUpperBody', true, 'enable3DGRF', true, ...
        'actuatorMode', 'VSA_Compliant', 'scaleResistance', true, ...
        'cpgMode', 'AdaptiveOscillator', 'taskMode', 'Jump', ...
        'pushFx', 200, 'pushAngleDeg', 30, 'pushTz', 15);
    assert(c.dofs.numActiveLegDofs == 12 && c.dofs.numUpperBodyDofs == 8 && c.dofs.numTotalDofs == 20, ...
        '20-DOF kinematics count mismatch');
    assert(c.kinematics.enableYaw == 1 && c.kinematics.enableUpperBody == 1 && c.kinematics.enable3DGRF == 1, ...
        'cfg.kinematics flags mismatch');
    assert(c.actuator.mode == 4 && c.control.cpgMode == 2 && c.task.mode == 2, ...
        'VSA / AdaptiveOscillator / Jump mode mismatch');
    assertClose(c.disturbance.Fx, 200 * cosd(30), 1e-10, 'rotated pushFx');
    assertClose(c.disturbance.Fy, 200 * sind(30), 1e-10, 'rotated pushFy');
    assertClose(c.disturbance.Tz, 15, 1e-12, 'pushTz');

    [c, dinfo] = humanoid.synthesizeControllers(c);
    assert(all(real(dinfo.poles_yaw) < 0), 'Yaw LQR closed-loop poles not stable');
    assert(numel(c.control.lqrYawGain) == 2 && isfield(c.control, 'upperBody') && ...
        isfield(c.control, 'vsa') && isfield(c.control, 'adaptiveCpg'), ...
        'Missing Phase 2 synthesized controller structs');

    % Task-specific metrics & ZMP margin in computeMetrics
    t = (0:0.1:2.0).';
    sMock = struct( ...
        'tout', t, ...
        'forwardPosition', linspace(0, 1, numel(t)).', ...
        'verticalDisplacement', 0.4 * sin(linspace(0, pi, numel(t))).', ...
        'zmpMargin', 0.02 * ones(numel(t), 1), ...
        'reachError', 0.01 * ones(numel(t), 1), ...
        'baseballHitError', 0.03 * ones(numel(t), 1), ...
        'dualCoordError', 0.02 * ones(numel(t), 1));
    m2 = humanoid.computeMetrics(sMock, c);
    assertClose(m2.zmpMarginMin_m, 0.02, 1e-12, 'zmpMarginMin_m');
    assertClose(m2.jumpHeight_m, 0.4, 1e-3, 'jumpHeight_m');
    assertClose(m2.reachError_m, 0.01, 1e-12, 'reachError_m');
    assertClose(m2.baseballHitError_m, 0.03, 1e-12, 'baseballHitError_m');
    assertClose(m2.dualCoordError_m, 0.02, 1e-12, 'dualCoordError_m');

    % morphology_codesign + useParallel history logging + convergent multistart
    [bCfg, optR] = humanoid.optimizeGains(c, ...
        'mode', 'morphology_codesign', 'simMode', 'reduced', 'useParallel', true, 'maxEval', 150, ...
        'evalFcn', @(ct) struct('distance_m', 5, 'survivalTime_s', ct.simulation.Tf, 'meanSpeed_mps', 1, ...
            'mechEnergy_J', 300, 'elecEnergy_J', 350, ...
            'mechCoT', 0.4 + 0.5*(ct.sizing.scale - 1.1)^2, ...
            'elecCoT', 0.5 + 0.5*(ct.actuator.seaStiffness/(350*ct.sizing.scale^4) - 1.3)^2, ...
            'peakTorque_Nm', 40, 'peakCurrent_A', 8, 'rmsPitch_deg', 2, 'rmsRoll_deg', 1.5, ...
            'rmsYaw_deg', 0.5, 'maxLateral_m', 0.04, 'fell', false, 'stopReason', "completed"));
    assert(~isempty(optR.history) && optR.exitflag == 1 && ismember(optR.methodUsed, ["patternsearch", "multistart"]), ...
        'morphology_codesign failed to log history or converge');
    assertClose(bCfg.sizing.scale, 1.1, 0.03, 'codesign optimal scale');

    msg = sprintf('20-DOF config, yaw CARE, 5 task metrics, codesign (scale=%.3f, evals=%d) PASS', ...
        bCfg.sizing.scale, numel(optR.history));
end

%% 8. Phase 2 Modules: adaptiveCpg, WholeBodyTask, DualRobot, 10-DOF RL, VSA, Yaw
function msg = testPhase2ModulesAndSimulations(repoRoot, ~)
    assert(exist(fullfile(repoRoot, 'models', 'rl_actor_10dof_weights.mat'), 'file') == 2, ...
        'models/rl_actor_10dof_weights.mat missing');

    % 8a) adaptiveCpgStep: anti-phase output, touchdown resets & push modulation
    cCpg = humanoid.RobotConfig('cpgMode', 'AdaptiveOscillator');
    st = [];
    resets = 0;
    for k = 1:60
        cnt = [double(mod(k, 26) < 13); double(mod(k, 26) >= 13)];
        [uCpg, st, info] = humanoid.adaptiveCpgStep(st, 0.025, cnt, zeros(11,1), cCpg, 'pushForce', [100; 0]);
        assert(numel(uCpg) == 6 && all(abs(uCpg) <= 1.0 + 1e-9), 'adaptiveCpgStep output out of bounds');
        if isfield(info, 'resetTriggered') && any(info.resetTriggered)
            resets = resets + 1;
        end
    end
    assert(resets >= 2, 'adaptiveCpgStep did not trigger touchdown phase resets');

    % 8b) 10-DOF RL_Policy (5/5 multi-seed noisy 150N push), VSA_Compliant, enableYaw, AdaptiveOscillator
    for sd = [1, 7, 42, 107, 2026]
        cRl = humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true, ...
            'enableNoise', true, 'pushFx', 150, 'Tf', 15.0);
        cRl.sensors.noiseSeed = sd;
        sRl = humanoid.simulateReducedOrder(cRl);
        mRl = humanoid.computeMetrics(sRl, cRl);
        assert(~mRl.fell && mRl.survivalTime_s >= 14.9, ...
            sprintf('10-DOF RL_Policy failed noisy 150N push at seed=%d (%.2fs)', sd, mRl.survivalTime_s));
    end
    assert(isfield(sRl.logsout, 'zmpMargin') && isfield(sRl.logsout, 'grfLeft') && isfield(sRl.logsout, 'grfRight'), ...
        'Missing ZMP/GRF logsout signals in simulateReducedOrder');

    cVsa = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'actuatorMode', 'VSA_Compliant', ...
        'pushFx', 350, 'Tf', 10.0);
    mVsa = humanoid.computeMetrics(humanoid.simulateReducedOrder(cVsa), cVsa);
    assert(~mVsa.fell && mVsa.survivalTime_s >= 9.9, 'VSA_Compliant failed 350N push');

    cYaw = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableYaw', true, ...
        'pushTz', 30, 'pushTime', 3.0, 'Tf', 8.0);
    mYaw = humanoid.computeMetrics(humanoid.simulateReducedOrder(cYaw), cYaw);
    assert(~mYaw.fell && mYaw.survivalTime_s >= 7.9, '12-DOF enableYaw failed 30 Nm Tz push');

    % 8c) 20-DOF Whole-Body Tasks (Jump, Reach, Baseball)
    cJ = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, 'actuatorMode', 'VSA_Compliant', 'taskMode', 'Jump', 'Tf', 4.0);
    mJ = humanoid.computeMetrics(humanoid.simulateWholeBodyTask(cJ, 'taskMode', 'Jump'), cJ);
    assert(~mJ.fell && mJ.jumpHeight_m > 0.25, 'Whole-body Jump failed');

    cR = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, 'actuatorMode', 'VSA_Compliant', 'taskMode', 'Reach', 'Tf', 4.0);
    mR = humanoid.computeMetrics(humanoid.simulateWholeBodyTask(cR, 'taskMode', 'Reach'), cR);
    assert(~mR.fell && mR.reachError_m < 0.02, 'Whole-body Reach failed');

    cB = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, 'actuatorMode', 'VSA_Compliant', 'taskMode', 'Baseball', 'Tf', 4.0);
    mB = humanoid.computeMetrics(humanoid.simulateWholeBodyTask(cB, 'taskMode', 'Baseball'), cB);
    assert(~mB.fell && mB.baseballHitError_m < 0.20, 'Whole-body Baseball failed');

    % 8d) Dual-Robot Coordination (IBeamConstruction & HealthcareAssist)
    cIb = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, 'actuatorMode', 'SEA_Compliant', ...
        'taskMode', 'DualRobot', 'dualScenario', 'IBeamConstruction', 'Tf', 6.0);
    sIb = humanoid.simulateDualRobot(cIb, 'scenario', 'IBeamConstruction');
    mIb = humanoid.computeMetrics(sIb, cIb);
    assert(~mIb.fell && ~sIb.meta.robot1.fell && ~sIb.meta.robot2.fell && mIb.dualCoordError_m < 0.05, ...
        'Dual-robot IBeamConstruction failed');

    cHc = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, 'actuatorMode', 'SEA_Compliant', ...
        'taskMode', 'DualRobot', 'dualScenario', 'HealthcareAssist', 'Tf', 6.0);
    sHc = humanoid.simulateDualRobot(cHc, 'scenario', 'HealthcareAssist');
    mHc = humanoid.computeMetrics(sHc, cHc);
    assert(~mHc.fell && ~sHc.meta.robot1.fell && ~sHc.meta.robot2.fell && mHc.dualCoordError_m < 0.05, ...
        'Dual-robot HealthcareAssist failed');

    msg = sprintf('RL10(15s), VSA, Yaw12, Jump(%.2fm), Reach(%.4fm), Ball(%.3fm), Dual(IBeam/Care) PASS', ...
        mJ.jumpHeight_m, mR.reachError_m, mB.baseballHitError_m);
end

%% 9. build_humanoid_models.m Phase 2 Static, Parity & Extracted Block Checks
function msg = testBuildHumanoidModelsPhase2StaticAndParity(repoRoot, ~)
    buildFile = fullfile(repoRoot, 'src', 'build_humanoid_models.m');
    txt = fileread(buildFile);

    % Check Phase 1 parity fixes & Phase 2 features in build_humanoid_models.m
    assert(contains(txt, '0.45*abs(K_lat(3))*xLat + 0.45*abs(K_lat(4))*vx'), ...
        'Missing 0.45 lateral gain parity in build_humanoid_models.m');
    assert(contains(txt, 'enableSignalLog(dp, ''TorsoDemux'', 3, ''torsoYaw'')'), ...
        'Missing torsoYaw signal logging in Data Processing');
    assert(contains(txt, 'sm_humanoid_walker_waist.stp'), ...
        'Missing waist CAD integration for upper body');
    assert(contains(txt, 'enableYaw') && contains(txt, 'enableUpperBody') && contains(txt, 'enable3DGRF'), ...
        'Missing Phase 2 kinematics/GRF options in build_humanoid_models.m');
    assert(contains(txt, 'mode == 4') && contains(txt, 'cpgMode > 1.5'), ...
        'Missing VSA_Compliant (mode==4) or AdaptiveOscillator (cpgMode>1.5) in builder');
    assert(contains(txt, 'qFF = flowFF * (qMotion + qLeak)') && ...
           contains(txt, 'P_elec = sum(Ps * abs(qValve))'), ...
        'Missing Hydraulic flow-FF or valve power parity fix in builder');
    assert(contains(txt, '0.12 + (rArm * q) / max(L0, 1e-3)') && ...
           contains(txt, 'qAir = sum(max(0.0, dpDot) * (aEff * L0))'), ...
        'Missing Pneumatic McKibben strain-sign or compressor flow parity fix in builder');

    % Extract all 5 embedded MATLAB Function blocks and verify checkcode & dynamic execution
    tmpDir = tempname;
    mkdir(tmpDir);
    addpath(tmpDir);
    cleanupTmp = onCleanup(@() cleanupTempDir(tmpDir));

    writeExtractedBlock(txt, 'getPushFcnCode',       fullfile(tmpDir, 'PulseGen.m'));
    writeExtractedBlock(txt, 'getSensorNoiseCode',   fullfile(tmpDir, 'ApplyNoise.m'));
    writeExtractedBlock(txt, 'getControlLawCode',    fullfile(tmpDir, 'ControlLaw.m'));
    writeExtractedBlock(txt, 'getActuatorModelCode', fullfile(tmpDir, 'ActuatorModel.m'));
    writeExtractedBlock(txt, 'getRewardAndDoneCode', fullfile(tmpDir, 'RewardAndDone.m'));

    for fnName = {'PulseGen.m', 'ApplyNoise.m', 'ControlLaw.m', 'ActuatorModel.m', 'RewardAndDone.m'}
        subIss = checkcode(fullfile(tmpDir, fnName{1}), '-id');
        assert(isempty(subIss), sprintf('checkcode failed on extracted %s (%d issues)', fnName{1}, numel(subIss)));
    end

    % Push PulseGen 3x1 [Fx; Fy; Tz]
    pf = PulseGen(5.1, [1; 5.0; 0.2; 150; 40; 25]);
    assert(numel(pf) == 3 && abs(pf(1)-150) < 1e-12 && abs(pf(3)-25) < 1e-12, 'PulseGen 3x1 failed');

    % VSA_Compliant mode==4 in ActuatorModel (12-DOF & 20-DOF)
    cVsa = humanoid.RobotConfig('actuatorMode', 'VSA_Compliant', 'enableYaw', true, 'enableUpperBody', true);
    pAct = [cVsa.actuator.mode; cVsa.actuator.gearRatio; cVsa.actuator.Kt; cVsa.actuator.Ke; cVsa.actuator.Ra; ...
        cVsa.actuator.Vmax; cVsa.actuator.Imax; cVsa.actuator.Jrotor; cVsa.actuator.bRotor; cVsa.actuator.etaGear; ...
        cVsa.actuator.seaStiffness; cVsa.actuator.seaDamping; ...
        cVsa.torqueLimits.hipFrontal; cVsa.torqueLimits.knee; cVsa.torqueLimits.ankle; ...
        cVsa.torqueLimits.hipRoll; cVsa.torqueLimits.ankleRoll; ...
        cVsa.actuator.vsaStiffnessMin; cVsa.actuator.vsaStiffnessMax; ...
        cVsa.actuator.vsaDampingMin; cVsa.actuator.vsaDampingMax; cVsa.actuator.vsaModGain; ...
        cVsa.torqueLimits.hipYaw; cVsa.torqueLimits.waistPitch; cVsa.torqueLimits.waistYaw; ...
        cVsa.torqueLimits.shoulder; cVsa.torqueLimits.elbow; cVsa.control.vsa.dampingRatioTarget];
    [tauV20, ~, ~, ~, wdot20] = ActuatorModel(25*ones(20,1), zeros(40,1), zeros(20,1), zeros(20,1), pAct);
    assert(numel(tauV20) == 20 && numel(wdot20) == 20 && all(isfinite(wdot20)), '20-DOF VSA ActuatorModel failed');

    % 10-DOF RLweights tanh hidden execution in ControlLaw
    rl10S = load(fullfile(repoRoot, 'models', 'rl_actor_10dof_weights.mat'), 'rlWeights');
    pCtrl10 = buildCtrlVec(humanoid.RobotConfig('archMode', 'RL_Policy', 'enableRoll', true));
    clear ControlLaw;
    [tau10, rl10] = ControlLaw(1.0, [1; 0], zeros(11,1), zeros(20,1), 0.5, zeros(6,1), 1, 1.0, 0.0, pCtrl10, rl10S.rlWeights);
    assert(numel(tau10) == 10 && numel(rl10) == 6 && all(isfinite(tau10)), '10-DOF RL ControlLaw failed');

    % Hydraulic (mode==5) & Pneumatic_McKibben (mode==6) dynamic ActuatorModel checks
    cH5 = humanoid.RobotConfig('actuatorMode', 'Hydraulic', 'enableRoll', true);
    pH5 = buildActVec59(cH5);
    [tauH, ~, pmH, peH, wH] = ActuatorModel(30*ones(10,1), zeros(20,1), zeros(10,1), zeros(10,1), pH5);
    assert(numel(tauH) == 10 && all(isfinite(wH)) && peH > pmH, 'Hydraulic ActuatorModel parity failed');

    cP6 = humanoid.RobotConfig('actuatorMode', 'Pneumatic_McKibben', 'enableRoll', true);
    pP6 = buildActVec59(cP6);
    [tauP, ~, ~, peP, wP] = ActuatorModel(30*ones(10,1), [0.2*ones(10,1); zeros(10,1)], zeros(10,1), zeros(10,1), pP6);
    assert(numel(tauP) == 10 && all(isfinite(wP)) && peP >= 0, 'Pneumatic ActuatorModel parity failed');

    clear cleanupTmp;
    msg = 'Builder Phase 2/3 static, parity, PulseGen(3x1), VSA(20-DOF), Fluid(5/6) & RL10 verified';
end

function pAct = buildActVec59(c)
    pAct = [c.actuator.mode; c.actuator.gearRatio; c.actuator.Kt; c.actuator.Ke; c.actuator.Ra; ...
        c.actuator.Vmax; c.actuator.Imax; c.actuator.Jrotor; c.actuator.bRotor; c.actuator.etaGear; ...
        c.actuator.seaStiffness; c.actuator.seaDamping; ...
        c.torqueLimits.hipFrontal; c.torqueLimits.knee; c.torqueLimits.ankle; ...
        c.torqueLimits.hipRoll; c.torqueLimits.ankleRoll; ...
        c.actuator.vsaStiffnessMin; c.actuator.vsaStiffnessMax; ...
        c.actuator.vsaDampingMin; c.actuator.vsaDampingMax; c.actuator.vsaModGain; ...
        c.torqueLimits.hipYaw; c.torqueLimits.waistPitch; c.torqueLimits.waistYaw; ...
        c.torqueLimits.shoulder; c.torqueLimits.elbow; c.control.vsa.dampingRatioTarget; ...
        c.actuator.hydraulic.supplyPressure_Pa; c.actuator.hydraulic.pistonArea_m2; c.actuator.hydraulic.momentArm_m; ...
        c.actuator.hydraulic.leakageCoeff; c.actuator.hydraulic.bulkModulus_Pa; c.actuator.hydraulic.chamberVol_m3; ...
        c.actuator.hydraulic.pumpEfficiency; c.actuator.hydraulic.tauValve_s; c.actuator.hydraulic.damping_Nms; ...
        c.actuator.hydraulic.maxTorque_Nm; ...
        c.actuator.pneumatic.supplyPressure_Pa; c.actuator.pneumatic.maxForce_N; c.actuator.pneumatic.momentArm_m; ...
        c.actuator.pneumatic.restLength_m; c.actuator.pneumatic.braidAngle_rad; c.actuator.pneumatic.tauPressure_s; ...
        c.actuator.pneumatic.passiveStiffness_Nm; c.actuator.pneumatic.passiveDamping_Nms; c.actuator.pneumatic.compressorEff; ...
        c.kinematics.enableYaw; c.kinematics.enableAnkleYaw; c.kinematics.enableToe; c.kinematics.enableUpperBody; ...
        c.torqueLimits.ankleYaw; c.torqueLimits.toe; ...
        c.control.hydraulic.pressureKp; c.control.hydraulic.flowFeedforwardGain; ...
        c.control.pneumatic.pressureKp; c.control.pneumatic.coactivationBase; ...
        c.control.pneumatic.coactivationGain; c.control.pneumatic.geomCompGain];
end

%% 10. Hydraulic & Pneumatic physical actuators (Reduced, WholeBody, DualRobot)
function msg = testHydraulicAndPneumaticActuators(~, ~)
    % 1) Reduced-order: modes 5 & 6 must differ from VSA (mode 4) and have finite positive power/CoT
    cVsa = humanoid.RobotConfig('actuatorMode', 'VSA_Compliant', 'Tf', 4.0);
    cHyd = humanoid.RobotConfig('actuatorMode', 'Hydraulic', 'Tf', 4.0);
    cPne = humanoid.RobotConfig('actuatorMode', 'Pneumatic_McKibben', 'Tf', 4.0);
    assert(cHyd.actuator.mode == 5 && cPne.actuator.mode == 6, 'Actuator mode enum mismatch');

    sVsa = humanoid.simulateReducedOrder(cVsa);
    sHyd = humanoid.simulateReducedOrder(cHyd);
    sPne = humanoid.simulateReducedOrder(cPne);
    mVsa = humanoid.computeMetrics(sVsa, cVsa);
    mHyd = humanoid.computeMetrics(sHyd, cHyd);
    mPne = humanoid.computeMetrics(sPne, cPne);

    assert(isfinite(mHyd.elecEnergy_J) && mHyd.elecEnergy_J > mHyd.mechEnergy_J && mHyd.mechEnergy_J > 0, ...
        'Hydraulic reduced-order power/energy invalid');
    assert(isfinite(mPne.elecEnergy_J) && mPne.elecEnergy_J > mPne.mechEnergy_J && mPne.mechEnergy_J > 0, ...
        'Pneumatic reduced-order power/energy invalid');
    assert(isfinite(mHyd.elecCoT) && isfinite(mPne.elecCoT) && mHyd.elecCoT > 0 && mPne.elecCoT > 0, ...
        'Hydraulic/Pneumatic CoT invalid in simulateReducedOrder');
    assert(abs(mHyd.elecCoT - mVsa.elecCoT) > 0.1 && abs(mPne.elecCoT - mVsa.elecCoT) > 0.1, ...
        'Hydraulic/Pneumatic appear to fall through to VSA dynamics in simulateReducedOrder');

    % 2) Whole-body Leaning task: modes 5 & 6 distinct from VSA
    cWbV = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, ...
        'actuatorMode', 'VSA_Compliant', 'taskMode', 'Leaning', 'Tf', 3.0);
    cWbH = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, ...
        'actuatorMode', 'Hydraulic', 'taskMode', 'Leaning', 'Tf', 3.0);
    cWbP = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, ...
        'actuatorMode', 'Pneumatic_McKibben', 'taskMode', 'Leaning', 'Tf', 3.0);
    mWbV = humanoid.computeMetrics(humanoid.simulateWholeBodyTask(cWbV, 'taskMode', 'Leaning'), cWbV);
    mWbH = humanoid.computeMetrics(humanoid.simulateWholeBodyTask(cWbH, 'taskMode', 'Leaning'), cWbH);
    mWbP = humanoid.computeMetrics(humanoid.simulateWholeBodyTask(cWbP, 'taskMode', 'Leaning'), cWbP);
    assert(isfinite(mWbH.elecEnergy_J) && mWbH.elecEnergy_J > mWbH.mechEnergy_J && mWbH.mechEnergy_J > 0, ...
        'Hydraulic whole-body power invalid');
    assert(isfinite(mWbP.elecEnergy_J) && mWbP.elecEnergy_J > mWbP.mechEnergy_J && mWbP.mechEnergy_J > 0, ...
        'Pneumatic whole-body power invalid');
    assert(abs(mWbH.elecEnergy_J - mWbV.elecEnergy_J) > 10 && abs(mWbP.elecEnergy_J - mWbV.elecEnergy_J) > 10, ...
        'Whole-body Hydraulic/Pneumatic appear to fall through to VSA');

    % 3) Dual-robot HealthcareAssist: modes 5 & 6 distinct from VSA
    cDuV = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, ...
        'actuatorMode', 'VSA_Compliant', 'taskMode', 'DualRobot', 'dualScenario', 'HealthcareAssist', 'Tf', 3.0);
    cDuH = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, ...
        'actuatorMode', 'Hydraulic', 'taskMode', 'DualRobot', 'dualScenario', 'HealthcareAssist', 'Tf', 3.0);
    cDuP = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, ...
        'actuatorMode', 'Pneumatic_McKibben', 'taskMode', 'DualRobot', 'dualScenario', 'HealthcareAssist', 'Tf', 3.0);
    mDuV = humanoid.computeMetrics(humanoid.simulateDualRobot(cDuV, 'scenario', 'HealthcareAssist'), cDuV);
    mDuH = humanoid.computeMetrics(humanoid.simulateDualRobot(cDuH, 'scenario', 'HealthcareAssist'), cDuH);
    mDuP = humanoid.computeMetrics(humanoid.simulateDualRobot(cDuP, 'scenario', 'HealthcareAssist'), cDuP);
    assert(~mDuH.fell && ~mDuP.fell, 'Dual-robot HealthcareAssist fell under Hydraulic/Pneumatic');
    assert(mDuH.elecEnergy_J > 0 && mDuP.elecEnergy_J > 0 && ...
        abs(mDuH.elecCoT - mDuV.elecCoT) > 0.1 && abs(mDuP.elecCoT - mDuV.elecCoT) > 0.1, ...
        'Dual-robot Hydraulic/Pneumatic CoT invalid or fell through to VSA');

    % 4) Compensated fluid actuator push survival (Hydraulic 250N & Pneumatic s=1.0 250N, s=1.3 300N*s^3)
    cHydPush = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, ...
        'actuatorMode', 'Hydraulic', 'pushFx', 250.0, 'pushTime', 5.0, 'Tf', 15.0);
    mHydPush = humanoid.computeMetrics(humanoid.simulateReducedOrder(cHydPush), cHydPush);
    assert(~mHydPush.fell && mHydPush.survivalTime_s >= 14.9, ...
        sprintf('Hydraulic 250N push failed at %.2fs', mHydPush.survivalTime_s));

    cPnePush = humanoid.RobotConfig('scale', 1.3, 'archMode', 'Nested_Balance_CPG', 'enableRoll', true, ...
        'actuatorMode', 'Pneumatic_McKibben', 'pushFx', 300.0*(1.3^3), ...
        'pushTime', 5.0*sqrt(1.3), 'pushDuration', 0.2*sqrt(1.3), 'Tf', 15.0*sqrt(1.3));
    mPnePush = humanoid.computeMetrics(humanoid.simulateReducedOrder(cPnePush), cPnePush);
    assert(~mPnePush.fell, sprintf('Pneumatic s=1.3 300*s^3 push failed at %.2fs', mPnePush.survivalTime_s));

    msg = sprintf('Hyd(eCoT=%.2f,250N PASS) & Pneu(eCoT=%.2f,s1.3 300N PASS) verified', ...
        mHyd.elecCoT, mPne.elecCoT);
end

%% 10b. Coupled Articulated Rigid-Body Dynamics & Whole-Body Integration
function msg = testArticulatedDynamicsAndCoupling(~, ~)
    q = deg2rad([-25; 45; -20; -15; 30; -15; 4; -3; -5; 4; 3; -2; 6; -10; 25; -10; 45; 20; 10; 35]);
    qd = 0.5 * sin((1:20).');
    d1  = humanoid.articulatedDynamics('compute', q, qd, [0.04; -0.02; 0.01], [0.7; 0.3], struct('s', 1.0));
    d07 = humanoid.articulatedDynamics('compute', q, qd/sqrt(0.7), [0.04; -0.02; 0.01], [0.7; 0.3], struct('s', 0.7));
    assert(max(max(abs(d1.M - d1.M.'))) < 1e-10, 'Articulated mass matrix M is not symmetric');
    assert(min(eig(d1.M)) > 0, 'Articulated mass matrix M is not positive definite');
    offDiag = norm(d1.M - diag(diag(d1.M)), 'fro');
    assert(offDiag > 0.05, 'Expected non-trivial off-diagonal inertial coupling in M(q)');
    assert(max(max(abs(d1.M - d07.M / (0.7^5)))) < 1e-7, 'Froude s^5 scaling violated in M(q)');
    assert(max(abs(d1.g - d07.g / (0.7^4))) < 1e-6, 'Froude s^4 scaling violated in g(q)');

    sk = humanoid.articulatedDynamics('skewCheck', q, qd, [0.04; -0.02; 0.01], [0.7; 0.3], struct('s', 1.0));
    assert(abs(sk.powerSkewError) < 1e-3, sprintf('Skew-symmetry check error too large: %.2e', sk.powerSkewError));

    % Articulated 20-DOF Jump & WalkCycle + DualRobot HealthcareAssist survival
    cJumpA = humanoid.RobotConfig('enableRoll', true, 'enableYaw', true, 'enableUpperBody', true, ...
        'enable3DGRF', true, 'actuatorMode', 'VSA_Compliant', 'taskMode', 'Jump', ...
        'dynamicsMode', 'articulated', 'Tf', 4.0);
    sJumpA = humanoid.simulateWholeBodyTask(cJumpA);
    mJumpA = humanoid.computeMetrics(sJumpA, cJumpA);
    assert(strcmp(sJumpA.meta.dynamicsMode, 'articulated') && ~mJumpA.fell && mJumpA.jumpHeight_m > 0.25, ...
        'Articulated 20-DOF Jump failed');

    cWalkA = humanoid.RobotConfig('enableRoll', true, 'enableYaw', true, 'enableUpperBody', true, ...
        'enable3DGRF', true, 'actuatorMode', 'VSA_Compliant', 'cpgMode', 'AdaptiveOscillator', ...
        'taskMode', 'WalkCycle', 'dynamicsMode', 'articulated', 'Tf', 6.0);
    mWalkA = humanoid.computeMetrics(humanoid.simulateWholeBodyTask(cWalkA), cWalkA);
    assert(~mWalkA.fell && mWalkA.distance_m > 3.0, 'Articulated 20-DOF WalkCycle failed');

    cDualA = humanoid.RobotConfig('enableRoll', true, 'enableYaw', true, 'enableUpperBody', true, ...
        'enable3DGRF', true, 'actuatorMode', 'SEA_Compliant', 'cpgMode', 'AdaptiveOscillator', ...
        'taskMode', 'DualRobot', 'dualScenario', 'HealthcareAssist', 'dynamicsMode', 'articulated', 'Tf', 4.0);
    mDualA = humanoid.computeMetrics(humanoid.simulateDualRobot(cDualA), cDualA);
    assert(~mDualA.fell && mDualA.dualCoordError_m < 0.05, 'Articulated DualRobot HealthcareAssist failed');

    msg = sprintf('M(q) SPD/Froude/skew(%.1e), JumpA(%.2fm), WalkA(%.2fm), DualA PASS', ...
        abs(sk.powerSkewError), mJumpA.jumpHeight_m, mWalkA.distance_m);
end

%% 11. Phase 3 features & tasks: Leaning, Toe/Yaw/Terrain/Sensors, ZMP, STOPPING, DualZMP, AdaptiveCPG
function msg = testPhase3FeaturesAndTasks(~, ~)
    % 1) Leaning task (mode 6)
    cLean = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, ...
        'actuatorMode', 'VSA_Compliant', 'taskMode', 'Leaning', 'leanAngleDeg', 10.0, 'Tf', 4.0);
    assert(cLean.task.mode == 6, 'Leaning task mode must be 6');
    mLean = humanoid.computeMetrics(humanoid.simulateWholeBodyTask(cLean, 'taskMode', 'Leaning'), cLean);
    assert(~mLean.fell && isfinite(mLean.leanError_deg) && mLean.leanError_deg >= 0, ...
        'Leaning task failed or invalid leanError_deg');

    % 2) Toe + AnkleYaw + Yaw + Turning + Terrain + Degraded Sensors
    cFeat = humanoid.RobotConfig('enableRoll', true, 'enableYaw', true, 'enableAnkleYaw', true, ...
        'enableToe', true, 'archMode', 'Nested_Balance_CPG', ...
        'turnRateCmd_radps', 0.15, 'terrainSlopeDeg', 2.0, 'terrainRoughness_m', 0.006, ...
        'enableNoise', true, 'imuBiasAccel_mps2', 0.02, 'imuBiasGyro_radps', 0.003, ...
        'quantBits', 12, 'sensorDelaySteps', 1, 'Tf', 4.0);
    mFeat = humanoid.computeMetrics(humanoid.simulateReducedOrder(cFeat), cFeat);
    assert(isfinite(mFeat.toeDeflectionRms_deg) && mFeat.toeDeflectionRms_deg > 0, ...
        'enableToe did not produce positive toeDeflectionRms_deg');
    assert(isfinite(mFeat.yawTrackError_deg), 'turnRateCmd_radps yawTrackError_deg not finite');
    assert(isfinite(mFeat.zmpMarginMin_m), 'zmpMarginMin_m not finite');

    % 3) Unclipped ZMP margin during walking (not saturated at 0.000)
    cZmp = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, 'Tf', 6.0);
    mZmp = humanoid.computeMetrics(humanoid.simulateReducedOrder(cZmp), cZmp);
    assert(isfinite(mZmp.zmpMarginMin_m) && abs(mZmp.zmpMarginMin_m) > 1e-4, ...
        sprintf('Expected unclipped non-zero zmpMarginMin_m, got %.6g', mZmp.zmpMarginMin_m));

    % 4) STOPPING residual velocity convergence (< 0.03 m/s)
    cStop = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, ...
        'enableStateflowTask', true, 'Tf', 12.0);
    sStop = humanoid.simulateReducedOrder(cStop);
    idxStop = find(round(sStop.logsout.taskState.Data(:)) == 2, 1, 'last');
    assert(~isempty(idxStop), 'STOPPING state (taskState==2) never reached');
    stopEndVy = sStop.meta.torsoVelocity(idxStop, 2);
    assert(abs(stopEndVy) < 0.03, sprintf('STOPPING residual velocity too large: %.4f m/s', stopEndVy));

    % 5) HealthcareAssist non-negative ZMP margin
    cHc = humanoid.RobotConfig('enableYaw', true, 'enableUpperBody', true, ...
        'actuatorMode', 'SEA_Compliant', 'taskMode', 'DualRobot', 'dualScenario', 'HealthcareAssist', 'Tf', 6.0);
    mHc = humanoid.computeMetrics(humanoid.simulateDualRobot(cHc, 'scenario', 'HealthcareAssist'), cHc);
    assert(~mHc.fell && mHc.zmpMarginMin_m >= 0, ...
        sprintf('HealthcareAssist ZMP/stability regression: fell=%d zmpMin=%.4f', mHc.fell, mHc.zmpMarginMin_m));

    % 6) AdaptiveOscillator CPG 15 s survival under 150 N push
    cAdp = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'cpgMode', 'AdaptiveOscillator', ...
        'enableRoll', true, 'pushFx', 150.0, 'pushTime', 5.0, 'Tf', 15.0);
    mAdp = humanoid.computeMetrics(humanoid.simulateReducedOrder(cAdp), cAdp);
    assert(~mAdp.fell && mAdp.survivalTime_s >= 14.9, ...
        sprintf('AdaptiveOscillator 150N push failed at %.2fs', mAdp.survivalTime_s));

    msg = sprintf('Lean(%.2fdeg), Toe(%.2fdeg), ZMP(%.3fm), StopVy(%.4f), HcZMP(%.4fm), AdpCPG(15s) PASS', ...
        mLean.leanError_deg, mFeat.toeDeflectionRms_deg, mZmp.zmpMarginMin_m, stopEndVy, mHc.zmpMarginMin_m);
end

%% 12. trainRlPolicy fast smoke test (temp file only, never overwrites models/)
function msg = testTrainRlPolicySmoke(~, ~)
    tmpMat = [tempname '.mat'];
    cleanupTmp = onCleanup(@() deleteIfExists(tmpMat));
    [wOut, info] = humanoid.trainRlPolicy( ...
        'savePath', tmpMat, 'saveWeights', true, ...
        'hiddenSizes', [32, 16], 'bcEpochs', 5, 'daggerIters', 0, ...
        'arsIters', 1, 'arsDirs', 1, 'arsTopK', 1, ...
        'noiseSeeds', 42, 'verbose', false);
    assert(exist(tmpMat, 'file') == 2, 'trainRlPolicy did not save weights to temp path');
    for fld = {'W1', 'b1', 'W2', 'b2', 'W3', 'b3'}
        v = wOut.(fld{1});
        assert(~isempty(v) && all(isfinite(v(:))), ['Non-finite RL weight field: ' fld{1}]);
    end
    assert(isstruct(info) && isfield(info, 'bestScore') && isfinite(info.bestScore), ...
        'trainRlPolicy trainInfo missing finite bestScore');
    clear cleanupTmp;
    msg = sprintf('trainRlPolicy smoke PASS (tmp saved, bestScore=%.2f)', info.bestScore);
end

function deleteIfExists(p)
    if exist(p, 'file') == 2
        delete(p);
    end
end

%% 13. Simulink/Simscape gated smoke test (skips cleanly if unlicensed)
function msg = testSimulinkModelsIfLicensed(repoRoot, ~)
    hasSl = logical(license('test', 'SIMULINK')) && logical(license('test', 'Simscape'));
    if ~hasSl
        fprintf('       [SKIP - no Simulink license] license(''test'',''SIMULINK''/''Simscape'') unavailable\n');
        msg = '[SKIP - no Simulink license]';
        return;
    end

    tmpCache = tempname;
    mkdir(tmpCache);
    origCache = Simulink.fileGenControl('get', 'CacheFolder');
    origCode  = Simulink.fileGenControl('get', 'CodeGenFolder');
    Simulink.fileGenControl('set', 'CacheFolder', tmpCache, 'CodeGenFolder', tmpCache);
    cleanupEnv = onCleanup(@() cleanupSimulinkTest(origCache, origCode, tmpCache));

    addpath(fullfile(repoRoot, 'models'));
    addpath(fullfile(repoRoot, 'reference_example'));
    bdclose('all');
    load_system(fullfile(repoRoot, 'models', 'humanoid_gsc_lib.slx'));
    load_system(fullfile(repoRoot, 'models', 'humanoid_gsc_sim.slx'));

    cfgSl = humanoid.RobotConfig('archMode', 'Nested_Balance_CPG', 'enableRoll', true, ...
        'actuatorMode', 'Ideal', 'Tf', 2.0);
    S10 = load(fullfile(repoRoot, 'models', 'rl_actor_10dof_weights.mat'), 'rlWeights');
    rlW = struct('W1', S10.rlWeights.W1, 'b1', S10.rlWeights.b1, ...
                 'W2', S10.rlWeights.W2, 'b2', S10.rlWeights.b2, ...
                 'W3', S10.rlWeights.W3, 'b3', S10.rlWeights.b3);
    simIn = Simulink.SimulationInput('humanoid_gsc_sim');
    simIn = simIn.setVariable('cfg', cfgSl);
    simIn = simIn.setVariable('params', cfgSl);
    simIn = simIn.setVariable('rlWeights', rlW);
    simIn = simIn.setModelParameter('StopTime', '2.0', 'SimMechanicsOpenEditorOnUpdate', 'off');
    simOut = sim(simIn);
    mSl = humanoid.computeMetrics(simOut, cfgSl);
    assert(isfinite(mSl.survivalTime_s) && mSl.survivalTime_s > 0.5, 'Simulink 2s smoke sim failed');
    clear cleanupEnv;
    msg = sprintf('Simulink/Simscape 2s sim PASS (surv=%.2fs, dist=%.2fm)', mSl.survivalTime_s, mSl.distance_m);
end

function cleanupSimulinkTest(origCache, origCode, tmpCache)
    try
        bdclose('all');
    catch
    end
    try
        Simulink.fileGenControl('set', 'CacheFolder', origCache, 'CodeGenFolder', origCode);
    catch
    end
    if exist(tmpCache, 'dir')
        try
            rmdir(tmpCache, 's');
        catch
        end
    end
end

%% 14. run_experiments + run_phase2_experiments & checkcode across all files
function msg = testRunExperimentsAndDocsConsistency(repoRoot, opts)
    % Check all .m files at root, under src/, src/+humanoid/, and tests/ have 0 checkcode issues
    mLists = [ ...
        dir(fullfile(repoRoot, '*.m')); ...
        dir(fullfile(repoRoot, 'src', '*.m')); ...
        dir(fullfile(repoRoot, 'src', '+humanoid', '*.m')); ...
        dir(fullfile(repoRoot, 'tests', '*.m'))];
    assert(exist(fullfile(repoRoot, 'LICENSE'), 'file') == 2, 'Missing MIT LICENSE file');
    assert(exist(fullfile(repoRoot, 'run_project.m'), 'file') == 2, 'Missing run_project.m entry point');
    for k = 1:numel(mLists)
        p = fullfile(mLists(k).folder, mLists(k).name);
        iss = checkcode(p, '-id');
        assert(isempty(iss), sprintf('checkcode reported %d issues in %s', numel(iss), mLists(k).name));
    end

    if opts.runExperiments
        res1 = run_experiments('Mode', 'reduced', 'SaveResults', true, 'SavePlots', true);
        res2 = run_phase2_experiments('SaveResults', true, 'SavePlots', true);
    else
        mat1 = fullfile(repoRoot, 'results', 'experiment_results_reduced.mat');
        mat2 = fullfile(repoRoot, 'results', 'experiment_results_phase2.mat');
        assert(exist(mat1, 'file') == 2, 'experiment_results_reduced.mat missing');
        assert(exist(mat2, 'file') == 2, 'experiment_results_phase2.mat missing');
        S1 = load(mat1, 'results'); res1 = S1.results;
        S2 = load(mat2, 'results'); res2 = S2.results;
    end

    % Verify Phase 1 & Phase 2 result artifacts exist and match JSON schema
    reqFiles = { ...
        'experiment_results_reduced.mat', 'experiment_summary_reduced.json', 'summary_reduced.png', ...
        'experiment_results_phase2.mat',  'experiment_summary_phase2.json',  'summary_phase2.png'};
    for k = 1:numel(reqFiles)
        assert(exist(fullfile(repoRoot, 'results', reqFiles{k}), 'file') == 2, ['Missing results/' reqFiles{k}]);
    end
    j1 = jsondecode(fileread(fullfile(repoRoot, 'results', 'experiment_summary_reduced.json')));
    j2 = jsondecode(fileread(fullfile(repoRoot, 'results', 'experiment_summary_phase2.json')));
    for f1 = {'mode', 'timestamp', 'elapsed_s', 'taskExecution', 'architectures', 'pushMargin', 'compliance', 'scalingFoot', 'optimization'}
        assert(isfield(res1, f1{1}) && isfield(j1, f1{1}), ['Phase 1 MAT/JSON missing field: ' f1{1}]);
    end
    for f2 = {'mode', 'timestamp', 'elapsed_s', 'polarAndYaw', 'actuatorsVsa', 'controllersPhase2', 'morphologyCodesign', 'wholeBodyTasks', 'dualRobot'}
        assert(isfield(res2, f2{1}) && isfield(j2, f2{1}), ['Phase 2 MAT/JSON missing field: ' f2{1}]);
    end
    assertClose(res1.pushMargin.critPush10DOF_N, j1.pushMargin.critPush10DOF_N, 1e-9, 'JSON/MAT critPush10DOF_N');
    assertClose(res2.morphologyCodesign.bestScale, j2.morphologyCodesign.bestScale, 1e-6, 'JSON/MAT bestScale');

    % Phase 1 key invariants (non-brittle structural/stability checks)
    assert(res1.pushMargin.critPush10DOF_N > res1.pushMargin.critPush6DOF_N, ...
        'Expected 10-DOF critical push margin > 6-DOF critical push margin');
    assert(res1.optimization.balanceGains.optResult.exitflag == 1 && ...
           res1.optimization.seaStiffness.optResult.exitflag == 1, ...
        'Phase 1 Exp 6 optimizations did not converge (exitflag==1)');
    archTrials = res1.architectures.trials;
    npRows = archTrials(arrayfun(@(r) strcmp(string(r.scenario), "Noisy_Push150"), archTrials));
    assert(numel(npRows) >= 4, 'Missing Noisy_Push150 architecture rows');
    nestRow = npRows(arrayfun(@(r) strcmp(string(r.archMode), "Nested_Balance_CPG"), npRows));
    hybRow  = npRows(arrayfun(@(r) strcmp(string(r.archMode), "Hybrid_RL_Nested"), npRows));
    cpgRow  = npRows(arrayfun(@(r) strcmp(string(r.archMode), "CPG_OpenLoop"), npRows));
    assert(~isempty(nestRow) && ~nestRow(1).metrics.fell && ~isempty(hybRow) && ~hybRow(1).metrics.fell, ...
        'Expected Nested_Balance_CPG and Hybrid_RL_Nested survival under Noisy_Push150');
    assert(~isempty(cpgRow) && cpgRow(1).metrics.fell, 'Expected CPG_OpenLoop fall under Noisy_Push150');

    % Phase 2 key invariants
    assert(res2.morphologyCodesign.exitflag == 1, 'Phase 2 P2-4 morphology_codesign did not converge');
    assert(all(arrayfun(@(r) ~r.metrics.fell, res2.wholeBodyTasks.trials)), ...
        'Phase 2 P2-5 whole-body tasks had unexpected fall');
    assert(all(arrayfun(@(r) ~r.metrics.fell && ~r.robot1Fell && ~r.robot2Fell, res2.dualRobot.trials)), ...
        'Phase 2 P2-6 dual-robot scenarios had unexpected fall');

    % Verify docs exist and are non-empty
    readmePath = fullfile(repoRoot, 'README.md');
    reportPath = fullfile(repoRoot, 'docs', 'PROJECT_REPORT.md');
    assert(exist(readmePath, 'file') == 2 && exist(reportPath, 'file') == 2, 'Missing docs');
    assert(~isempty(strtrim(fileread(readmePath))) && ~isempty(strtrim(fileread(reportPath))), 'Empty docs');

    msg = sprintf('checkcode=0 (%d files), Phase1(%.2fs)+Phase2(%.2fs) JSON/MAT invariants PASS', ...
        numel(mLists), res1.elapsed_s, res2.elapsed_s);
end

%% Local assertion helpers
function assertClose(actual, expected, tol, label)
    if abs(actual - expected) > tol
        error('humanoid:tests:AssertionFailed', ...
            '%s mismatch: expected %.6g, got %.6g (tol %.2e)', label, expected, actual, tol);
    end
end

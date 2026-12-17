function simOut = simulateDualRobot(cfg, opts)
%SIMULATEDUALROBOT Coupled two-humanoid whole-body simulator.
%   simOut = humanoid.simulateDualRobot(cfg, opts) simulates two coupled
%   20-DOF whole-body humanoids (12 leg + 8 upper-body DOFs each) with
%   3D LIPM + flywheel + unilateral 3D GRF/ZMP foot contact, adaptive CPG
%   gait generation, multi-link arm FK/Jacobian coupling (J^T * F), and
%   Ideal, DC_Motor, SEA_Compliant, VSA_Compliant, Hydraulic, or
%   Pneumatic_McKibben actuators.
%
%   Supported scenarios (via cfg.task.dualScenario or opts.scenario):
%     'IBeamConstruction' - Two humanoids crouching to lift a shared I-beam
%                           from a low ground rack and cooperatively carrying
%                           it with arm FK/J^T*F coupling and 3D ZMP balance.
%     'HealthcareAssist'  - A full-capability caregiver humanoid walking
%                           alongside and compliantly stabilizing a
%                           torque-limited patient humanoid via arm J^T*F
%                           coupling under lateral push disturbances.
%
%   Returns a struct compatible with humanoid.computeMetrics(simOut, cfg),
%   with per-robot telemetry in simOut.meta.robot1 and simOut.meta.robot2.

arguments
    cfg (1,1) struct = humanoid.RobotConfig('enableUpperBody', true, 'enableYaw', true, 'taskMode', 'DualRobot')
    opts.scenario string = ""
    opts.substeps (1,1) double {mustBePositive, mustBeInteger} = 10
    opts.beamMass double = []
    opts.beamLength double = []
    opts.patientWeakness double = []
    opts.dynamicsMode string = ""
end

%% 1. Configuration & scenario selection
s = cfg.sizing.scale;
rtScale = sqrt(s);
footScaleAbs = s;
if isfield(cfg.sizing, 'footScale')
    footScaleAbs = cfg.sizing.footScale;
end
M  = cfg.sizing.nominalMass_kg;
zc = cfg.sizing.nominalComHeight_m;
g  = 9.81;

Ts = cfg.simulation.Ts;
Tf = cfg.simulation.Tf;
nSteps = max(1, floor(Tf / Ts) + 1);
tGrid = (0:(nSteps - 1)).' * Ts;
dt = Ts / opts.substeps;

scenario = "IBeamConstruction";
if isfield(cfg, 'task') && isfield(cfg.task, 'dualScenario')
    scenario = string(cfg.task.dualScenario);
end
if strlength(opts.scenario) > 0
    scenario = opts.scenario;
end
if ~ismember(scenario, ["IBeamConstruction", "HealthcareAssist"])
    error('humanoid:simulateDualRobot:InvalidScenario', ...
        'scenario must be IBeamConstruction or HealthcareAssist.');
end

dynMode = "reduced";
if isfield(cfg, 'simulation') && isfield(cfg.simulation, 'dynamicsMode')
    dynMode = string(cfg.simulation.dynamicsMode);
end
if strlength(opts.dynamicsMode) > 0
    dynMode = opts.dynamicsMode;
end
if ~ismember(dynMode, ["reduced", "articulated"])
    error('humanoid:simulateDualRobot:InvalidDynamicsMode', ...
        'dynamicsMode must be reduced or articulated.');
end
useArticulated = strcmpi(dynMode, "articulated");

beamMass = 18.0 * (s^3);
beamLen  = 2.0 * s;
weakness = 0.35;
if isfield(cfg, 'task')
    if isfield(cfg.task, 'dualBeamMass_kg'),     beamMass = cfg.task.dualBeamMass_kg;     end
    if isfield(cfg.task, 'dualBeamLength_m'),    beamLen  = cfg.task.dualBeamLength_m;    end
    if isfield(cfg.task, 'dualPatientWeakness'), weakness = cfg.task.dualPatientWeakness; end
end
if ~isempty(opts.beamMass),        beamMass = double(opts.beamMass);        end
if ~isempty(opts.beamLength),      beamLen  = double(opts.beamLength);      end
if ~isempty(opts.patientWeakness), weakness = double(opts.patientWeakness); end
weakness = max(0.05, min(0.85, weakness));

%% 2. Initialize both 20-DOF robots & physical constants
nJ = 20;
phys = buildRobotPhys(cfg, s, footScaleAbs, M, zc);
phys.useArticulated = useArticulated;
phys.payloadArm = 0.0;
if strcmpi(scenario, "IBeamConstruction")
    phys.payloadArm = 0.25 * beamMass;
end
phys.artPhys = struct( ...
    's', s, 'M', M, 'g', g, ...
    'L_thigh', phys.L_thigh, 'L_shank', phys.L_shank, 'L_foot', phys.L_foot, 'W_hip', phys.W_hip, ...
    'zWaist', phys.geom.zWaist, 'L_torso', phys.geom.L_torso, 'W_sh', phys.geom.W_sh, ...
    'L_uArm', phys.geom.L_uArm, 'L_fArm', phys.geom.L_fArm, 'J_joint', phys.J_joint);
ap   = buildDualActuatorParams(cfg, s);

if strcmpi(scenario, "IBeamConstruction")
    % Tandem formation along +y: Robot 1 rear holds y=0, Robot 2 front holds y=beamLen
    r1 = initRobotState(0.0, -0.30 * s, s, nJ, ap, true);
    r2 = initRobotState(0.0, beamLen + 0.30 * s, s, nJ, ap, true);
    r1.strength = 1.0;
    r2.strength = 1.0;
    sideOffset = 0.0;
    carryHeight0 = 0.48 * s;
    carryHeightTarget = 0.96 * s;

    % Solve initial arm poses so both hands start gripping the beam cleanly
    pEnd1_0 = [0.0; 0.0; carryHeight0];
    pEnd2_0 = [0.0; beamLen; carryHeight0];
    r1.q = solveCarryArmIk(r1.q, [r1.xLat; r1.y; phys.geom.zHip0 + r1.dz], [r1.qx; r1.qy; r1.qz], pEnd1_0, 1, phys.geom, true);
    r2.q = solveCarryArmIk(r2.q, [r2.xLat; r2.y; phys.geom.zHip0 + r2.dz], [r2.qx; r2.qy; r2.qz], pEnd2_0, 2, phys.geom, true);
    r1.actState.thetaM = r1.q;
    r2.actState.thetaM = r2.q;

    pH1R_0 = computeDualArmFk(r1.q, [r1.xLat; r1.y; phys.geom.zHip0 + r1.dz], [r1.qx; r1.qy; r1.qz],  1, phys.geom);
    pH1L_0 = computeDualArmFk(r1.q, [r1.xLat; r1.y; phys.geom.zHip0 + r1.dz], [r1.qx; r1.qy; r1.qz], -1, phys.geom);
    pH2R_0 = computeDualArmFk(r2.q, [r2.xLat; r2.y; phys.geom.zHip0 + r2.dz], [r2.qx; r2.qy; r2.qz],  1, phys.geom);
    pH2L_0 = computeDualArmFk(r2.q, [r2.xLat; r2.y; phys.geom.zHip0 + r2.dz], [r2.qx; r2.qy; r2.qz], -1, phys.geom);
    pH1_0  = 0.5 * (pH1R_0 + pH1L_0);
    pH2_0  = 0.5 * (pH2R_0 + pH2L_0);
    pBeam  = 0.5 * (pH1_0 + pH2_0);
    vBeam  = [0.0; 0.0; 0.0];
    beamLen = max(0.5 * s, norm(pH2_0 - pH1_0));
    ySep0   = r2.y - r1.y;
    r1.yStand0 = r1.y;
    r2.yStand0 = r2.y;
    pH1_init = pH1_0;
    pH2_init = pH2_0;
    beamPitch = max(-0.25, min(0.25, (pH2_0(3) - pH1_0(3)) / beamLen));
    beamYaw   = max(-0.35, min(0.35, atan2(pH2_0(1) - pH1_0(1), max(0.2, pH2_0(2) - pH1_0(2)))));
else
    % Side-by-side formation: Robot 1 patient (x=0), Robot 2 caregiver (x=sideOffset)
    r1 = initRobotState(0.0, 0.0, s, nJ, ap, false);
    sideOffset = 0.58 * s;
    r2 = initRobotState(sideOffset, 0.0, s, nJ, ap, false);
    r1.strength = 1.0 - weakness;
    r2.strength = 1.0;

    pAssist0 = [r1.xLat + 0.16 * s; r1.y; phys.geom.zHip0 + r1.dz + 0.12 * s];
    r2.q = solveCaregiverArmIk(r2.q, [r2.xLat; r2.y; phys.geom.zHip0 + r2.dz], [r2.qx; r2.qy; r2.qz], pAssist0, phys.geom, true);
    r2.actState.thetaM = r2.q;

    pBeam = [0.0; 0.0; 0.0];
    vBeam = [0.0; 0.0; 0.0];
    ySep0 = 0.0;
    r1.yStand0 = r1.y;
    r2.yStand0 = r2.y;
    pH1_init = [0.0; 0.0; 0.0];
    pH2_init = [0.0; 0.0; 0.0];
    beamPitch = 0.0;
    beamYaw   = 0.0;
    carryHeight0 = 0.0;
    carryHeightTarget = 0.0;
end

% Default clinical lateral push test in HealthcareAssist if no disturbance set
useDefaultPush = strcmpi(scenario, "HealthcareAssist") && (cfg.disturbance.enable < 0.5);
defPushT0  = min(3.0 * rtScale, 0.45 * Tf);
defPushDur = 0.25 * rtScale;
defPushFx  = 115.0 * (s^3);

%% 3. Pre-allocate logs
log_r1 = allocRobotLogs(nSteps, nJ);
log_r2 = allocRobotLogs(nSteps, nJ);
log_coordErr = zeros(nSteps, 1);
log_fCouple  = zeros(nSteps, 3);
log_beamPos  = zeros(nSteps, 3);
log_done     = zeros(nSteps, 1);
log_task     = zeros(nSteps, 1);

fCouple_k = [0; 0; 0];
coordErr_k = 0.0;

%% 4. Main coupled simulation loop
kEnd = nSteps;
for k = 1:nSteps
    t = tGrid(k);

    % 4a. Scenario reference & CPG commands
    if strcmpi(scenario, "IBeamConstruction")
        tLift = 1.4 * rtScale;
        liftFrac = min(1.0, max(0.0, t / max(tLift, 0.1)));
        sLift = 10 * liftFrac^3 - 15 * liftFrac^4 + 6 * liftFrac^5;
        zDes = carryHeight0 + sLift * (carryHeightTarget - carryHeight0);
        dzDesLift = -0.18 * s * (1.0 - sLift);
        if t < tLift
            spScale = 0.0;
            taskCode = 5.1; % Vertical lift-from-ground phase
            vRef1 = 0.0;
            vRef2 = 0.0;
            xRef1 = 0.0;
            xRef2 = 0.0;
        else
            spScale = 0.68;
            vRamp = min(1.0, (t - tLift) / max(0.8 * rtScale, 0.2));
            vDes = spScale * cfg.task.nominalSpeed * vRamp;
            taskCode = 5.2; % Cooperative carry phase
            yErrSep = (r2.y - r1.y) - ySep0;
            xErrSep = r2.xLat - r1.xLat;
            vRef1 = vDes + 0.65 * yErrSep;
            vRef2 = vDes - 0.65 * yErrSep;
            xRef1 = 0.35 * xErrSep;
            xRef2 = -0.35 * xErrSep;
        end

        [uCpg1, r1.cpgState, info1] = humanoid.adaptiveCpgStep( ...
            r1.cpgState, Ts, r1.contact, packTorso(r1), cfg, 'speedScale', spScale, 'crouchFrac', 0.45 * (1.0 - sLift));
        [uCpg2, r2.cpgState, info2] = humanoid.adaptiveCpgStep( ...
            r2.cpgState, Ts, r2.contact, packTorso(r2), cfg, 'speedScale', spScale, 'crouchFrac', 0.45 * (1.0 - sLift));

        dirBeamNow = [sin(beamYaw); cos(beamYaw); sin(beamPitch)];
        dirBeamNow = dirBeamNow / max(norm(dirBeamNow), 1e-6);
        pEnd1Des = pBeam - 0.5 * beamLen * dirBeamNow;
        pEnd2Des = pBeam + 0.5 * beamLen * dirBeamNow;
        if t < tLift
            pEnd1Des(1:2) = [pH1_init(1); pH1_init(2)];
            pEnd2Des(1:2) = [pH2_init(1); pH2_init(2)];
        end
        pEnd1Des(3) = zDes;
        pEnd2Des(3) = zDes;

        qRef1 = buildDualJointRef(uCpg1, info1, cfg, "IBeam", 1, sLift, r1, pEnd1Des, phys.geom);
        qRef2 = buildDualJointRef(uCpg2, info2, cfg, "IBeam", 2, sLift, r2, pEnd2Des, phys.geom);
        [tauCmd1, tauBal1] = computeRobotControl(r1, qRef1, xRef1, vRef1, phys, cfg);
        [tauCmd2, tauBal2] = computeRobotControl(r2, qRef2, xRef2, vRef2, phys, cfg);

        % Feedforward arm gravity compensation matching J^T * (-F) reaction scaling
        pPelv1_k = [r1.xLat; r1.y; phys.geom.zHip0 + r1.dz];
        pPelv2_k = [r2.xLat; r2.y; phys.geom.zHip0 + r2.dz];
        [~, J1Rk] = computeDualArmFk(r1.q, pPelv1_k, [r1.qx; r1.qy; r1.qz],  1, phys.geom);
        [~, J1Lk] = computeDualArmFk(r1.q, pPelv1_k, [r1.qx; r1.qy; r1.qz], -1, phys.geom);
        [~, J2Rk] = computeDualArmFk(r2.q, pPelv2_k, [r2.qx; r2.qy; r2.qz],  1, phys.geom);
        [~, J2Lk] = computeDualArmFk(r2.q, pPelv2_k, [r2.qx; r2.qy; r2.qz], -1, phys.geom);
        fLiftFf = [0.0; 0.0; 0.5 * beamMass * g];
        tauCmd1([13 14 15 16 17]) = tauCmd1([13 14 15 16 17]) + 0.15 * (J1Rk.' * (0.5 * fLiftFf));
        tauCmd1([13 14 18 19 20]) = tauCmd1([13 14 18 19 20]) + 0.15 * (J1Lk.' * (0.5 * fLiftFf));
        tauCmd2([13 14 15 16 17]) = tauCmd2([13 14 15 16 17]) + 0.15 * (J2Rk.' * (0.5 * fLiftFf));
        tauCmd2([13 14 18 19 20]) = tauCmd2([13 14 18 19 20]) + 0.15 * (J2Lk.' * (0.5 * fLiftFf));
        tauCmd1 = max(-r1.strength * phys.Tmax, min(r1.strength * phys.Tmax, tauCmd1));
        tauCmd2 = max(-r2.strength * phys.Tmax, min(r2.strength * phys.Tmax, tauCmd2));
    else
        % HealthcareAssist: patient & caregiver walk side-by-side
        spScale = 0.72;
        vRamp = min(1.0, t / max(0.8 * rtScale, 0.2));
        vDes = spScale * cfg.task.nominalSpeed * vRamp;
        taskCode = 5.3;
        dzDesLift = 0.0;

        % Caregiver tracks patient sagittal & lateral formation
        vRef1 = vDes;
        vRef2 = vDes + 1.8 * (r1.y - r2.y);
        xRef1 = 0.0;
        xRef2 = r1.xLat + sideOffset;

        [uCpg1, r1.cpgState, info1] = humanoid.adaptiveCpgStep( ...
            r1.cpgState, Ts, r1.contact, packTorso(r1), cfg, 'speedScale', spScale);
        [uCpg2, r2.cpgState, info2] = humanoid.adaptiveCpgStep( ...
            r2.cpgState, Ts, r2.contact, packTorso(r2), cfg, 'speedScale', spScale);

        pAssistDes = [r1.xLat + 0.16 * s; r1.y; phys.geom.zHip0 + r1.dz + 0.12 * s];
        qRef1 = buildDualJointRef(uCpg1, info1, cfg, "Patient",   1, 1.0, r1, pAssistDes, phys.geom);
        qRef2 = buildDualJointRef(uCpg2, info2, cfg, "Caregiver", 2, 1.0, r2, pAssistDes, phys.geom);
        [tauCmd1, tauBal1] = computeRobotControl(r1, qRef1, xRef1, vRef1, phys, cfg);
        [tauCmd2, tauBal2] = computeRobotControl(r2, qRef2, xRef2, vRef2, phys, cfg);

        % Caregiver arm active bracing feedforward against current assistive load
        [~, J2Lk] = computeDualArmFk(r2.q, [r2.xLat; r2.y; phys.geom.zHip0 + r2.dz], [r2.qx; r2.qy; r2.qz], -1, phys.geom);
        tauCmd2([13 14 18 19 20]) = tauCmd2([13 14 18 19 20]) + 0.08 * (J2Lk.' * fCouple_k);
        tauCmd2 = max(-r2.strength * phys.Tmax, min(r2.strength * phys.Tmax, tauCmd2));
    end
    if useArticulated
        dyn1c = humanoid.articulatedDynamics('compute', r1.q, r1.qd, [r1.qx; r1.qy; r1.qz], ...
            r1.contact(:) / max(sum(r1.contact), 1e-6), phys.artPhys, 'payloadR', phys.payloadArm, 'payloadL', phys.payloadArm);
        dyn2c = humanoid.articulatedDynamics('compute', r2.q, r2.qd, [r2.qx; r2.qy; r2.qz], ...
            r2.contact(:) / max(sum(r2.contact), 1e-6), phys.artPhys, 'payloadR', phys.payloadArm, 'payloadL', phys.payloadArm);
        r1.dynCache = dyn1c;
        r2.dynCache = dyn2c;
        tauCmd1 = max(-r1.strength * phys.Tmax, min(r1.strength * phys.Tmax, tauCmd1 + dyn1c.c + dyn1c.g));
        tauCmd2 = max(-r2.strength * phys.Tmax, min(r2.strength * phys.Tmax, tauCmd2 + dyn2c.c + dyn2c.g));
    end

    % 4b. Log step k
    log_r1 = storeRobotStep(log_r1, k, r1);
    log_r2 = storeRobotStep(log_r2, k, r2);
    log_coordErr(k)   = coordErr_k;
    log_fCouple(k, :) = fCouple_k.';
    log_beamPos(k, :) = pBeam.';
    log_task(k)       = taskCode;

    % Check fall on either robot
    sc = cfg.stoppingCriteria;
    fell1 = checkFall(r1, sc);
    fell2 = checkFall(r2, sc);
    if fell1 || fell2
        log_done(k) = 1.0;
        kEnd = k;
        break;
    end
    if k == nSteps
        break;
    end

    % 4c. Sub-stepped coupled integration
    for sub = 1:opts.substeps
        tSub = t + (sub - 1) * dt;

        % External disturbance (applied to Robot 1)
        Fx_push = 0.0; Fy_push = 0.0; Tz_push = 0.0;
        if cfg.disturbance.enable > 0.5 && ...
           tSub >= cfg.disturbance.tStart && ...
           tSub <= (cfg.disturbance.tStart + cfg.disturbance.duration)
            Fx_push = cfg.disturbance.Fx;
            Fy_push = cfg.disturbance.Fy;
            if isfield(cfg.disturbance, 'Tz'), Tz_push = cfg.disturbance.Tz; end
        elseif useDefaultPush && tSub >= defPushT0 && tSub <= (defPushT0 + defPushDur)
            Fx_push = defPushFx;
        end

        tauReact1 = zeros(nJ, 1);
        tauReact2 = zeros(nJ, 1);
        if strcmpi(scenario, "IBeamConstruction")
            dirBeam = [sin(beamYaw); cos(beamYaw); sin(beamPitch)];
            dirBeam = dirBeam / max(norm(dirBeam), 1e-6);
            pEnd1 = pBeam - 0.5 * beamLen * dirBeam;
            pEnd2 = pBeam + 0.5 * beamLen * dirBeam;

            % Actual hand positions & velocities via multi-link arm FK + Jacobians
            pPelv1 = [r1.xLat; r1.y; phys.geom.zHip0 + r1.dz];
            pPelv2 = [r2.xLat; r2.y; phys.geom.zHip0 + r2.dz];
            [pH1R, J1R] = computeDualArmFk(r1.q, pPelv1, [r1.qx; r1.qy; r1.qz],  1, phys.geom);
            [pH1L, J1L] = computeDualArmFk(r1.q, pPelv1, [r1.qx; r1.qy; r1.qz], -1, phys.geom);
            [pH2R, J2R] = computeDualArmFk(r2.q, pPelv2, [r2.qx; r2.qy; r2.qz],  1, phys.geom);
            [pH2L, J2L] = computeDualArmFk(r2.q, pPelv2, [r2.qx; r2.qy; r2.qz], -1, phys.geom);

            pHand1 = 0.5 * (pH1R + pH1L);
            pHand2 = 0.5 * (pH2R + pH2L);
            vHand1 = [r1.vx; r1.vy; r1.vz] + cross([r1.wx; r1.wy; r1.wz], pHand1 - pPelv1) + ...
                     0.5 * (J1R * r1.qd([13 14 15 16 17]) + J1L * r1.qd([13 14 18 19 20]));
            vHand2 = [r2.vx; r2.vy; r2.vz] + cross([r2.wx; r2.wy; r2.wz], pHand2 - pPelv2) + ...
                     0.5 * (J2R * r2.qd([13 14 15 16 17]) + J2L * r2.qd([13 14 18 19 20]));

            K_grip = [3200.0 * s^2; 3800.0 * s^2; 4500.0 * s^2];
            D_grip = [220.0 * s^2.5; 260.0 * s^2.5; 320.0 * s^2.5];

            F1_onBeam = K_grip .* (pHand1 - pEnd1) + D_grip .* (vHand1 - vBeam);
            F2_onBeam = K_grip .* (pHand2 - pEnd2) + D_grip .* (vHand2 - vBeam);

            % Update shared rigid beam
            aBeam = (F1_onBeam + F2_onBeam - [0; 0; beamMass * g] - 8.0 * s^2.5 * vBeam) / beamMass;
            vBeam = vBeam + dt * aBeam;
            pBeam = pBeam + dt * vBeam;
            beamPitch = max(-0.25, min(0.25, (pHand2(3) - pHand1(3)) / max(beamLen, 0.2)));
            beamYaw   = max(-0.35, min(0.35, atan2(pHand2(1) - pHand1(1), max(0.2, pHand2(2) - pHand1(2)))));

            % J^T * F joint reaction torques on waist/arms + torso reaction forces
            tauReact1([13 14 15 16 17]) = tauReact1([13 14 15 16 17]) + 0.15 * (J1R.' * (-0.5 * F1_onBeam));
            tauReact1([13 14 18 19 20]) = tauReact1([13 14 18 19 20]) + 0.15 * (J1L.' * (-0.5 * F1_onBeam));
            tauReact2([13 14 15 16 17]) = tauReact2([13 14 15 16 17]) + 0.15 * (J2R.' * (-0.5 * F2_onBeam));
            tauReact2([13 14 18 19 20]) = tauReact2([13 14 18 19 20]) + 0.15 * (J2L.' * (-0.5 * F2_onBeam));

            F_ext1 = -F1_onBeam + [Fx_push; Fy_push; 0.0];
            F_ext2 = -F2_onBeam;
            fCouple_k = F1_onBeam;
            coordErr_k = hypot(norm(pHand1(1:2) - pEnd1(1:2)), norm(pHand2(1:2) - pEnd2(1:2)));
            pushBraceActive = false;
        else
            % HealthcareAssist: caregiver left arm FK/Jacobian compliant stabilization
            pAssistTarget = [r1.xLat + 0.16 * s; r1.y; phys.geom.zHip0 + r1.dz + 0.12 * s];
            pPelv2 = [r2.xLat; r2.y; phys.geom.zHip0 + r2.dz];
            [pCareHand, J2L] = computeDualArmFk(r2.q, pPelv2, [r2.qx; r2.qy; r2.qz], -1, phys.geom);
            vCareHand = [r2.vx; r2.vy; r2.vz] + cross([r2.wx; r2.wy; r2.wz], pCareHand - pPelv2) + ...
                        J2L * r2.qd([13 14 18 19 20]);

            % Compliant harness impedance between caregiver hand and patient harness + attitude assist
            K_assist = [280.0 * s^2; 140.0 * s^2; 180.0 * s^2];
            D_assist = [75.0 * s^2.5; 45.0 * s^2.5; 45.0 * s^2.5];

            ePosAssist = pCareHand - pAssistTarget;
            eVelAssist = vCareHand - [r1.vx; r1.vy; r1.vz];
            F_assist = K_assist .* ePosAssist + D_assist .* eVelAssist + ...
                       [ -260.0 * (s^3) * r1.qy - 70.0 * (s^3.5) * r1.wy - 220.0 * (s^2.5) * r1.vx; ...
                          140.0 * (s^3) * r1.qx; 0.0 ];
            maxAssist = [150.0; 80.0; 90.0] * (s^3);
            F_assist = max(-maxAssist, min(maxAssist, F_assist));

            % Apply damped J^T * (-F_assist) onto caregiver's left arm & waist
            tauReact2([13 14 18 19 20]) = 0.08 * (J2L.' * (-F_assist));

            F_ext1 =  F_assist + [Fx_push; Fy_push; 0.0];
            F_ext2 = -F_assist;
            fCouple_k = F_assist;
            coordErr_k = hypot(r2.y - r1.y, (r2.xLat - r1.xLat) - sideOffset);
            pushBraceActive = (abs(Fx_push) > 1.0) || (abs(r1.vx) > 0.12 * rtScale) || (abs(r1.qy) > 0.035);
        end

        r1 = stepRobotSub(r1, tauCmd1, tauBal1, tauReact1, xRef1, vRef1, dzDesLift, F_ext1, Tz_push, dt, phys, ap, cfg, scenario, pushBraceActive);
        r2 = stepRobotSub(r2, tauCmd2, tauBal2, tauReact2, xRef2, vRef2, dzDesLift, F_ext2, 0.0,     dt, phys, ap, cfg, scenario, pushBraceActive);
    end
end

%% 5. Pack outputs compatible with humanoid.computeMetrics
idx = 1:kEnd;
tOut = tGrid(idx);

logsout = struct();
logsout.torsoPitch           = timeseries(log_r1.qx(idx),     tOut, 'Name', 'torsoPitch');
logsout.torsoRoll            = timeseries(log_r1.qy(idx),     tOut, 'Name', 'torsoRoll');
logsout.torsoYaw             = timeseries(log_r1.qz(idx),     tOut, 'Name', 'torsoYaw');
logsout.lateralPosition      = timeseries(log_r1.xLat(idx),   tOut, 'Name', 'lateralPosition');
logsout.verticalDisplacement = timeseries(log_r1.dz(idx),     tOut, 'Name', 'verticalDisplacement');
logsout.forwardPosition      = timeseries(log_r1.yPos(idx),   tOut, 'Name', 'forwardPosition');
logsout.mechPower            = timeseries(log_r1.pMech(idx) + log_r2.pMech(idx), tOut, 'Name', 'mechPower');
logsout.elecPower            = timeseries(log_r1.pElec(idx) + log_r2.pElec(idx), tOut, 'Name', 'elecPower');
logsout.jointTorques         = timeseries(log_r1.tau(idx,:),  tOut, 'Name', 'jointTorques');
logsout.motorCurrents        = timeseries(log_r1.curr(idx,:), tOut, 'Name', 'motorCurrents');
logsout.taskState            = timeseries(log_task(idx),      tOut, 'Name', 'taskState');
logsout.isdone               = timeseries(log_done(idx),      tOut, 'Name', 'isdone');
logsout.zmpX                 = timeseries(log_r1.zmpX(idx),   tOut, 'Name', 'zmpX');
logsout.zmpY                 = timeseries(log_r1.zmpY(idx),   tOut, 'Name', 'zmpY');
zmpMinSeries = min(log_r1.zmpM(idx), log_r2.zmpM(idx));
logsout.zmpMargin            = timeseries(zmpMinSeries,       tOut, 'Name', 'zmpMargin');
logsout.zmpMarginRaw         = timeseries(zmpMinSeries,       tOut, 'Name', 'zmpMarginRaw');
logsout.grfRight             = timeseries(log_r1.grfR(idx,:), tOut, 'Name', 'grfRight');
logsout.grfLeft              = timeseries(log_r1.grfL(idx,:), tOut, 'Name', 'grfLeft');
logsout.dualCoordError       = timeseries(log_coordErr(idx),  tOut, 'Name', 'dualCoordError');

dualRmsErr = sqrt(mean(log_coordErr(idx).^2));
zmpMinAll = min(zmpMinSeries(isfinite(zmpMinSeries)));
if isempty(zmpMinAll)
    zmpMinAll = NaN;
end

simOut = struct();
simOut.tout    = tOut;
simOut.yout    = log_coordErr(idx);
simOut.logsout = logsout;
simOut.meta    = struct( ...
    'scenario',          char(scenario), ...
    'dynamicsMode',      char(dynMode), ...
    'dualCoordError_m',  dualRmsErr, ...
    'zmpMarginMin_m',    zmpMinAll, ...
    'zmpMarginRawMin_m', zmpMinAll, ...
    'zmpMarginRaw',      zmpMinSeries, ...
    'couplingForce_N',   log_fCouple(idx, :), ...
    'beamPos_m',         log_beamPos(idx, :), ...
    'robot1',            trimRobotLog(log_r1, idx, checkFall(r1, cfg.stoppingCriteria)), ...
    'robot2',            trimRobotLog(log_r2, idx, checkFall(r2, cfg.stoppingCriteria)));

end

%% ========================================================================
function phys = buildRobotPhys(cfg, s, footScaleAbs, M, zc)
    g = 9.81;
    phys = struct();
    phys.s = s;
    phys.rtScale = sqrt(s);
    phys.M = M;
    phys.zc = zc;
    phys.g = g;
    phys.omega0 = sqrt(g / max(zc, 0.05));
    phys.L_thigh = 0.40 * s;
    phys.L_shank = 0.42 * s;
    phys.L_leg   = phys.L_thigh + phys.L_shank;
    phys.W_hip = 0.105 * s;
    phys.L_foot = 0.14 * footScaleAbs;
    phys.W_foot = 0.06 * footScaleAbs;
    phys.mt = 0.65 * M;
    phys.lt = 0.35 * zc;
    phys.Ipitch = 0.25 * M * zc^2;
    phys.Iroll  = 0.20 * M * zc^2;
    phys.Iyaw   = 0.12 * M * zc^2;
    phys.bpitch = 1.5 * s^4.5;
    phys.broll  = 1.5 * s^4.5;
    phys.byaw   = 1.2 * s^4.5;
    phys.bworld = cfg.simulation.worldDamping;

    phys.geom = struct( ...
        's',       s, ...
        'zHip0',   0.84 * s, ...
        'zWaist',  0.08 * s, ...
        'L_torso', 0.44 * s, ...
        'W_sh',    0.19 * s, ...
        'L_uArm',  0.28 * s, ...
        'L_fArm',  0.26 * s);

    phys.J_joint = [ ...
        0.45; 0.25; 0.08; 0.45; 0.25; 0.08; ...
        0.30; 0.08; 0.30; 0.08; 0.18; 0.18; ...
        0.35; 0.20; 0.12; 0.10; 0.06; 0.12; 0.10; 0.06] * (s^5);
    phys.b_joint = 2.2 * (s^4.5) * ones(20, 1);

    jl = cfg.jointLimits;
    phys.qMin = deg2rad([ ...
        jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
        jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
        jl.hipRollLowerLimit;    jl.ankleRollLowerLimit; ...
        jl.hipRollLowerLimit;    jl.ankleRollLowerLimit; ...
        -25; -25; -25; -45; -30; -90; 0; -30; -30; 0]);
    phys.qMax = deg2rad([ ...
        jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
        jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
        jl.hipRollUpperLimit;    jl.ankleRollUpperLimit; ...
        jl.hipRollUpperLimit;    jl.ankleRollUpperLimit; ...
        25; 25; 35; 45; 120; 30; 125; 120; 90; 125]);

    c = cfg.controller;
    phys.Kp = [ ...
        c.hipFrontalStiffness; c.kneeStiffness; c.ankleStiffness; ...
        c.hipFrontalStiffness; c.kneeStiffness; c.ankleStiffness; ...
        c.hipRollStiffness;    c.ankleRollStiffness; ...
        c.hipRollStiffness;    c.ankleRollStiffness; ...
        70.0 * s^4; 70.0 * s^4; 140.0 * s^4; 110.0 * s^4; ...
        45.0 * s^4; 45.0 * s^4; 35.0 * s^4; 45.0 * s^4; 45.0 * s^4; 35.0 * s^4];
    phys.Kd = [ ...
        c.hipFrontalDamping; c.kneeDamping; c.ankleDamping; ...
        c.hipFrontalDamping; c.kneeDamping; c.ankleDamping; ...
        c.hipRollDamping;    c.ankleRollDamping; ...
        c.hipRollDamping;    c.ankleRollDamping; ...
        1.5 * s^4.5; 1.5 * s^4.5; 4.0 * s^4.5; 3.0 * s^4.5; ...
        1.5 * s^4.5; 1.5 * s^4.5; 1.0 * s^4.5; 1.5 * s^4.5; 1.5 * s^4.5; 1.0 * s^4.5];
    tl = cfg.torqueLimits;
    phys.Tmax = [ ...
        tl.hipFrontal; tl.knee; tl.ankle; ...
        tl.hipFrontal; tl.knee; tl.ankle; ...
        tl.hipRoll;    tl.ankleRoll; ...
        tl.hipRoll;    tl.ankleRoll; ...
        50.0 * s^4; 50.0 * s^4; 120.0 * s^4; 90.0 * s^4; ...
        50.0 * s^4; 50.0 * s^4; 40.0 * s^4; 50.0 * s^4; 50.0 * s^4; 40.0 * s^4];
end

function ap = buildDualActuatorParams(cfg, s)
    a = cfg.actuator;
    ap = struct();
    ap.s        = s;
    ap.N_gear   = a.gearRatio;
    ap.Kt       = a.Kt;
    ap.Ke       = a.Ke;
    ap.Ra       = a.Ra;
    ap.Vmax     = a.Vmax;
    ap.Imax     = a.Imax;
    ap.Jref     = max(a.Jrotor * a.gearRatio^2, 1e-4);
    ap.bRotor   = a.bRotor;
    ap.bRef     = a.bRotor * a.gearRatio^2;
    ap.eta      = max(a.etaGear, 0.1);
    ap.KseaNom  = a.seaStiffness;
    ap.DseaNom  = a.seaDamping;
    ap.K_vsaMin = fieldOr(a, 'vsaStiffnessMin', 120.0 * s^4);
    ap.K_vsaMax = fieldOr(a, 'vsaStiffnessMax', 700.0 * s^4);
    ap.D_vsaMin = fieldOr(a, 'vsaDampingMin',   1.5 * s^4.5);
    ap.D_vsaMax = fieldOr(a, 'vsaDampingMax',   8.0 * s^4.5);

    vsaCfg = struct();
    if isfield(cfg, 'control') && isfield(cfg.control, 'vsa') && isstruct(cfg.control.vsa)
        vsaCfg = cfg.control.vsa;
    end
    ap.vsa = struct( ...
        'kComErrGain',        fieldOr(vsaCfg, 'kComErrGain', 2.5 / max(s, 1e-3)), ...
        'kVelErrGain',        fieldOr(vsaCfg, 'kVelErrGain', 1.2 / max(sqrt(s), 1e-3)), ...
        'kImpactGain',        fieldOr(vsaCfg, 'kImpactGain', 1.5), ...
        'dampingRatioTarget', fieldOr(vsaCfg, 'dampingRatioTarget', 0.25), ...
        'kMin',               ap.K_vsaMin, ...
        'kMax',               ap.K_vsaMax, ...
        'kNom',               ap.KseaNom, ...
        'dMin',               ap.D_vsaMin, ...
        'dMax',               ap.D_vsaMax);

    hCfg = struct();
    if isfield(a, 'hydraulic') && isstruct(a.hydraulic)
        hCfg = a.hydraulic;
    end
    hydKp = 1.6;
    if isfield(cfg, 'control') && isfield(cfg.control, 'hydraulic') && isfield(cfg.control.hydraulic, 'pressureKp')
        hydKp = cfg.control.hydraulic.pressureKp;
    end
    PsH = fieldOr(hCfg, 'supplyPressure_Pa', fieldOr(a, 'hydMaxPressure_Pa', 2.1e7 * s));
    ApH = fieldOr(hCfg, 'pistonArea_m2',     fieldOr(a, 'hydPistonArea_m2',  3.0e-4 * s^2));
    rH  = fieldOr(hCfg, 'momentArm_m',       fieldOr(a, 'hydMomentArm_m',    0.025 * s));
    ap.hyd = struct( ...
        'Ps',       PsH, ...
        'Ap',       ApH, ...
        'rArm',     rH, ...
        'kv',       fieldOr(hCfg, 'valveGain',      2.2e-4 * s^2.5), ...
        'cLeak',    fieldOr(hCfg, 'leakageCoeff',   fieldOr(a, 'hydLeakageCoeff', 1.0e-12 * s^1.5)), ...
        'beta',     fieldOr(hCfg, 'bulkModulus_Pa', fieldOr(a, 'hydBulkMod_Pa',   1.4e9 * s)), ...
        'V0',       fieldOr(hCfg, 'chamberVol_m3',  ApH * 0.08 * s), ...
        'etaPump',  max(0.1, fieldOr(hCfg, 'pumpEfficiency', fieldOr(a, 'hydEta', 0.82))), ...
        'tauValve', max(1e-4, fieldOr(hCfg, 'tauValve_s',    fieldOr(a, 'hydValveTau_s', 0.012 * sqrt(s)))), ...
        'damping',  fieldOr(hCfg, 'damping_Nms',    3.2 * s^4.5), ...
        'Tmax',     fieldOr(hCfg, 'maxTorque_Nm',   PsH * ApH * rH), ...
        'Kp',       hydKp);

    pCfg = struct();
    if isfield(a, 'pneumatic') && isstruct(a.pneumatic)
        pCfg = a.pneumatic;
    end
    ap.pneu = struct( ...
        'Ps',         fieldOr(pCfg, 'supplyPressure_Pa',   fieldOr(a, 'pneuMaxPressure_Pa', 6.0e5 * s)), ...
        'Fmax',       fieldOr(pCfg, 'maxForce_N',          fieldOr(a, 'pneuK_N',            4200.0 * s^3)), ...
        'rArm',       fieldOr(pCfg, 'momentArm_m',         fieldOr(a, 'pneuMomentArm_m',    0.035 * s)), ...
        'L0',         fieldOr(pCfg, 'restLength_m',        fieldOr(a, 'pneuRestLength_m',   0.22 * s)), ...
        'braidAngle', fieldOr(pCfg, 'braidAngle_rad',      deg2rad(25.0)), ...
        'tauP',       max(1e-4, fieldOr(pCfg, 'tauPressure_s', fieldOr(a, 'pneuTau_s', 0.045 * sqrt(s)))), ...
        'kPass',      fieldOr(pCfg, 'passiveStiffness_Nm', 65.0 * s^4), ...
        'dPass',      fieldOr(pCfg, 'passiveDamping_Nms',  fieldOr(a, 'pneuDamping_Nms',    3.0 * s^4.5)), ...
        'etaComp',    max(0.1, fieldOr(pCfg, 'compressorEff', fieldOr(a, 'pneuEta', 0.68))));
    ap.pneu.Vch = pi * ((0.015 * s)^2) * ap.pneu.L0;
end

function v = fieldOr(st, fname, defaultVal)
    if isfield(st, fname)
        v = st.(fname);
    else
        v = defaultVal;
    end
end

function r = initRobotState(x0, y0, s, nJ, ap, startCrouched)
    r = struct();
    r.q = zeros(nJ, 1);
    r.h0_leg = 0.40 * s * cos(deg2rad(-30)) + 0.42 * s * cos(0.0);
    if startCrouched
        r.q(1:6) = deg2rad([-48; 86; -38; -48; 86; -38]);
        r.q(13)  = deg2rad(16);
        r.dz     = -0.18 * s;
    else
        r.q(1:6) = deg2rad([-30; 30; -10; -30; 30; -10]);
        r.dz     = 0.0;
    end
    r.qd = zeros(nJ, 1);
    r.actState = struct( ...
        'thetaM', r.q, ...
        'omegaM', zeros(nJ, 1), ...
        'pLoad',  zeros(nJ, 1), ...
        'uValve', zeros(nJ, 1), ...
        'pPneu1', 0.22 * ap.pneu.Ps * ones(nJ, 1), ...
        'pPneu2', 0.22 * ap.pneu.Ps * ones(nJ, 1));
    r.xLat = x0; r.y = y0;
    r.vx = 0.0;  r.vy = 0.0; r.vz = 0.0;
    r.qx = deg2rad(-2.5); r.qy = 0.0; r.qz = 0.0;
    r.wx = 0.0;           r.wy = 0.0; r.wz = 0.0;
    r.xStepAnchor = x0;
    r.contact = [1.0; 1.0];
    r.prevContact = [1.0; 1.0];
    r.cpgState = [];
    r.tauAct = zeros(nJ, 1);
    r.I_m = zeros(nJ, 1);
    r.pMech = 0.0;
    r.pElec = 0.0;
    r.zmpX = x0;
    r.zmpY = y0;
    r.zmpM = 0.06 * s;
    r.grfR = [0; 0; 0];
    r.grfL = [0; 0; 0];
    r.strength = 1.0;
    r.t = 0.0;
end

function torso = packTorso(r)
    torso = [r.qx; r.qy; r.qz; r.wx; r.wy; r.wz; r.xLat; r.dz; r.vx; r.vy; r.vz];
end

function [pHand, J_hand] = computeDualArmFk(q, pPelvis, attTorso, sideSign, geom)
    pHand = evalDualArmPos(q, pPelvis, attTorso, sideSign, geom);
    if nargout > 1
        if sideSign > 0
            actIdx = [13, 14, 15, 16, 17];
        else
            actIdx = [13, 14, 18, 19, 20];
        end
        J_hand = zeros(3, 5);
        epsJ = 1e-5;
        for c = 1:5
            qp = q;
            qp(actIdx(c)) = qp(actIdx(c)) + epsJ;
            ph = evalDualArmPos(qp, pPelvis, attTorso, sideSign, geom);
            J_hand(:, c) = (ph - pHand) / epsJ;
        end
    end
end

function pHand = evalDualArmPos(q, pPelvis, attTorso, sideSign, geom)
    qx = attTorso(1); qy = attTorso(2); qz = attTorso(3);
    waistP = q(13); waistY = q(14);
    if sideSign > 0
        shP = q(15); shR = q(16); elbP = q(17);
    else
        shP = q(18); shR = q(19); elbP = q(20);
    end
    thetaP = qx + waistP;
    thetaY = qz + waistY;
    thetaR = qy;

    cY = cos(thetaY); sY = sin(thetaY);
    cP = cos(thetaP); sP = sin(thetaP);
    cR = cos(thetaR); sR = sin(thetaR);
    R_torso = [ ...
        cY * cR - sY * sP * sR, -sY * cP, cY * sR + sY * sP * cR; ...
        sY * cR + cY * sP * sR,  cY * cP, sY * sR - cY * sP * cR; ...
       -cP * sR,                 sP,      cP * cR];

    pWaist = pPelvis + [0; 0; geom.zWaist];
    pShLocal = [sideSign * geom.W_sh; 0; geom.L_torso];
    uArmLocal = [ ...
        sideSign * geom.L_uArm * sin(shR); ...
        geom.L_uArm * sin(shP) * cos(shR); ...
       -geom.L_uArm * cos(shP) * cos(shR)];
    fArmLocal = [ ...
        sideSign * geom.L_fArm * sin(shR); ...
        geom.L_fArm * sin(shP + elbP) * cos(shR); ...
       -geom.L_fArm * cos(shP + elbP) * cos(shR)];
    pHand = pWaist + R_torso * (pShLocal + uArmLocal + fArmLocal);
end

function qIk = solveCarryArmIk(qSeed, pPelvis, attTorso, pTarget, robotIdx, geom, useInitSeed)
    if nargin < 7
        useInitSeed = false;
    end
    s = geom.s;
    qIk = qSeed;
    if robotIdx == 1
        dirSign = 1;
        if useInitSeed
            qIk(13:14) = deg2rad([8; 0]);
            qIk(15:17) = deg2rad([35; -8; 70]);
            qIk(18:20) = deg2rad([35;  8; 70]);
        end
    else
        dirSign = -1;
        if useInitSeed
            qIk(13:14) = deg2rad([6; 0]);
            qIk(15:17) = deg2rad([-30; -8; 55]);
            qIk(18:20) = deg2rad([-30;  8; 55]);
        end
    end
    for iter = 1:10
        [pHR, JR] = computeDualArmFk(qIk, pPelvis, attTorso,  1, geom);
        [pHL, JL] = computeDualArmFk(qIk, pPelvis, attTorso, -1, geom);
        pMid = 0.5 * (pHR + pHL);
        ePos = pTarget - pMid;
        if norm(ePos) < 1e-4 * s
            break;
        end
        J_full = zeros(3, 8);
        J_full(:, 1:2) = 0.5 * (JR(:, 1:2) + JL(:, 1:2));
        J_full(:, 3:5) = 0.5 * JR(:, 3:5);
        J_full(:, 6:8) = 0.5 * JL(:, 3:5);
        dq = (J_full.' * J_full + (0.02 * s)^2 * eye(8)) \ (J_full.' * ePos);
        qIk(13:20) = qIk(13:20) + 0.75 * max(-0.25, min(0.25, dq));
        qIk(13) = max(deg2rad(-15), min(deg2rad(30), qIk(13)));
        qIk(17) = max(deg2rad(5), min(deg2rad(115), qIk(17)));
        qIk(20) = max(deg2rad(5), min(deg2rad(115), qIk(20)));
        if dirSign > 0
            qIk([15 18]) = max(deg2rad(-10), min(deg2rad(95), qIk([15 18])));
        else
            qIk([15 18]) = max(deg2rad(-75), min(deg2rad(35), qIk([15 18])));
        end
    end
end

function qIk = solveCaregiverArmIk(qSeed, pPelvis, attTorso, pTarget, geom, useInitSeed)
    if nargin < 6
        useInitSeed = false;
    end
    s = geom.s;
    qIk = qSeed;
    if useInitSeed
        qIk(18:20) = deg2rad([25; -32; 55]);
    end
    actIdx = [13, 14, 18, 19, 20];
    for iter = 1:8
        [pHL, JL] = computeDualArmFk(qIk, pPelvis, attTorso, -1, geom);
        ePos = pTarget - pHL;
        if norm(ePos) < 1e-4 * s
            break;
        end
        dq = (JL.' * JL + (0.02 * s)^2 * eye(5)) \ (JL.' * ePos);
        qIk(actIdx) = qIk(actIdx) + 0.75 * max(-0.25, min(0.25, dq));
        qIk(13) = max(deg2rad(-15), min(deg2rad(25), qIk(13)));
        qIk(14) = max(deg2rad(-35), min(deg2rad(35), qIk(14)));
        qIk(20) = max(deg2rad(5), min(deg2rad(115), qIk(20)));
    end
end

function qRef = buildDualJointRef(uCpg, cpgInfo, cfg, role, robotIdx, liftBlend, r, pTarget, geom)
    jl = cfg.jointLimits;
    Lp = deg2rad([jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit; ...
                  jl.hipFrontalLowerLimit; jl.kneeLowerLimit; jl.ankleLowerLimit]);
    Up = deg2rad([jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit; ...
                  jl.hipFrontalUpperLimit; jl.kneeUpperLimit; jl.ankleUpperLimit]);
    qRef = zeros(20, 1);
    qRef(1:6) = (Lp + Up) / 2 + uCpg .* (Up - Lp) / 2;
    if strcmpi(role, "IBeam") && liftBlend < 1.0
        qCrouchLeg = deg2rad([-48; 86; -38; -48; 86; -38]);
        qRef(1:6) = (1.0 - liftBlend) * qCrouchLeg + liftBlend * qRef(1:6);
    end

    qRef(11) = cpgInfo.hipYawMod;
    qRef(12) = -cpgInfo.hipYawMod;
    qRef(13) = deg2rad(2.0);
    qRef(14) = -0.5 * cpgInfo.hipYawMod;

    pPelvis = [r.xLat; r.y; geom.zHip0 + r.dz];
    attTorso = [r.qx; r.qy; r.qz];

    if strcmpi(role, "IBeam")
        qArmIk = solveCarryArmIk(r.q, pPelvis, attTorso, pTarget, robotIdx, geom);
        qRef(13:20) = qArmIk(13:20);
    elseif strcmpi(role, "Caregiver")
        qRef(15:17) = [-0.35 * sin(cpgInfo.phaseR); deg2rad(-8); deg2rad(25)];
        qCareIk = solveCaregiverArmIk(r.q, pPelvis, attTorso, pTarget, geom);
        qRef(13:14) = qCareIk(13:14);
        qRef(18:20) = qCareIk(18:20);
    else
        qRef(15:17) = [-0.30 * sin(cpgInfo.phaseR); deg2rad(-8); deg2rad(22)];
        qRef(18:20) = [-0.30 * sin(cpgInfo.phaseL); deg2rad( 8); deg2rad(22)];
    end
end

function [tauCmd, tauBal] = computeRobotControl(r, qRef, xRef, vRef, phys, cfg)
    K_sag = cfg.control.lqrSagittalGain;
    K_lat = cfg.control.lqrLateralGain;
    K_ap  = cfg.control.anklePitchGain;
    K_ar  = cfg.control.ankleRollGain;
    K_yaw = [8.0 * cfg.sizing.torqueScale, 1.5 * (cfg.sizing.scale^4.5)];
    if isfield(cfg.control, 'lqrYawGain') && any(cfg.control.lqrYawGain ~= 0)
        K_yaw = cfg.control.lqrYawGain;
    end

    tauPD = phys.Kp .* (qRef - r.q) - phys.Kd .* r.qd;
    auth = r.strength;

    ePitch = r.qx - deg2rad(-2.5);
    eVy = r.vy - vRef;
    uSag  = -auth * (0.55 * K_sag(1) * ePitch + 1.25 * K_sag(2) * r.wx - 0.55 * K_sag(4) * eVy);
    uAnkP = -auth * (0.60 * K_ap(1)  * ePitch + 1.10 * K_ap(2)  * r.wx - 0.25 * K_sag(4) * eVy);

    eX = r.xLat - xRef;
    uLat  = -auth * (K_lat(1) * r.qy + K_lat(2) * r.wy + 0.45 * abs(K_lat(3)) * eX + 0.45 * abs(K_lat(4)) * r.vx);
    uAnkR = -auth * (K_ar(1)  * r.qy + K_ar(2)  * r.wy + 0.45 * abs(K_lat(3)) * eX + 0.45 * abs(K_lat(4)) * r.vx);
    uYaw  = -auth * (K_yaw(1) * r.qz + K_yaw(2) * r.wz);

    tauBal = zeros(20, 1);
    tauBal([1 4])   = 0.14 * uSag;
    tauBal([3 6])   = 0.16 * uAnkP;
    tauBal([7 9])   = 0.32 * uLat;
    tauBal([8 10])  = 0.25 * uAnkR;
    tauBal([11 12]) = 0.50 * uYaw;

    TmaxEff = auth * phys.Tmax;
    tauCmd = max(-TmaxEff, min(TmaxEff, tauPD + tauBal));
end

function r = stepRobotSub(r, tauCmd, tauBalCmd, tauReact, xRef, vRef, dzDesLift, F_ext, Tz_push, dt, phys, ap, cfg, scenario, pushBraceActive)
    s = phys.s;
    M = phys.M;
    g = phys.g;
    zc = phys.zc;
    r.t = r.t + dt;

    % Contact detection (double-support during lift/stand or active push recovery)
    hR = phys.L_thigh * cos(r.qx + r.q(1)) + phys.L_shank * cos(r.qx + r.q(1) + r.q(2));
    hL = phys.L_thigh * cos(r.qx + r.q(4)) + phys.L_shank * cos(r.qx + r.q(4) + r.q(5));
    if pushBraceActive || (strcmpi(scenario, "IBeamConstruction") && abs(vRef) <= 0.05 * phys.rtScale)
        cR = 1.0;
        cL = 1.0;
    else
        phaseBias = 0.015 * s * sin(2 * pi * r.t / max(cfg.control.gaitPeriod, 0.2));
        cR = double((hR + phaseBias) >= hL - 0.008 * s);
        cL = double(hL >= (hR + phaseBias) - 0.008 * s);
        if cR < 0.5 && cL < 0.5
            cR = 1.0;
        end
    end
    r.contact = [cR; cL];
    wR = cR / (cR + cL);
    wL = cL / (cR + cL);

    % Capture-point lateral foot placement on heel-strike
    rStrike = (cR > 0.5) && (r.prevContact(1) < 0.5);
    lStrike = (cL > 0.5) && (r.prevContact(2) < 0.5);
    if (rStrike && ~lStrike) || (lStrike && ~rStrike)
        dxCap = 0.28 * (r.xLat - xRef) + 1.05 * (r.vx / phys.omega0);
        r.xStepAnchor = max(r.xLat - 0.42 * phys.L_leg, min(r.xLat + 0.42 * phys.L_leg, r.xLat + dxCap));
    elseif cR > 0.5 && cL > 0.5
        r.xStepAnchor = r.xStepAnchor + min(1.0, 5.0 * dt / phys.rtScale) * (r.xLat - r.xStepAnchor);
    end
    r.prevContact = [cR; cL];

    % Unified 6-mode actuator update
    TmaxEff = r.strength * phys.Tmax;
    actMode = cfg.actuator.mode;
    if actMode == 4
        comErr = hypot((r.xLat - xRef) / max(s, 1e-3), r.qx - deg2rad(-2.5)) + abs(r.qy);
        velErr = hypot(r.vx / max(phys.rtScale, 1e-3), (r.vy - vRef) / max(phys.rtScale, 1e-3));
        impactFlag = double(abs(r.vz) > 0.15 * phys.rtScale || pushBraceActive);
        modArg = 1.5 * ap.vsa.kComErrGain * s * comErr + ...
                 1.2 * ap.vsa.kVelErrGain * phys.rtScale * velErr + ...
                 0.4 * ap.vsa.kImpactGain * impactFlag;
        modFrac = tanh(modArg);
        kNomLow = 0.85 * ap.vsa.kNom;
        Ksea = max(ap.K_vsaMin, min(ap.K_vsaMax, kNomLow + (ap.K_vsaMax - kNomLow) * modFrac));
        Dsea = max(ap.D_vsaMin, min(ap.D_vsaMax, 2.0 * ap.vsa.dampingRatioTarget * sqrt(ap.Jref * Ksea)));
    else
        Ksea = ap.KseaNom;
        Dsea = ap.DseaNom;
    end
    [r.tauAct, r.I_m, r.pMech, r.pElec, r.actState] = stepDualActuatorN( ...
        tauCmd, r.q, r.qd, r.actState, actMode, ap, Ksea, Dsea, TmaxEff, dt);

    % Joint update (with arm/waist reaction torque tauReact = J^T * F)
    tauLim = zeros(20, 1);
    hi = r.q > phys.qMax;
    lo = r.q < phys.qMin;
    tauLim(hi) = -1e4 * (s^4) * (r.q(hi) - phys.qMax(hi)) - 10 * (s^4.5) * r.qd(hi);
    tauLim(lo) = -1e4 * (s^4) * (r.q(lo) - phys.qMin(lo)) - 10 * (s^4.5) * r.qd(lo);

    if phys.useArticulated
        if isfield(r, 'dynCache') && isfield(r.dynCache, 'dMR')
            dynSub = humanoid.articulatedDynamics('cachedSubstep', r.q, r.qd, [r.qx; r.qy; r.qz], [wR; wL], ...
                phys.artPhys, 'payloadR', phys.payloadArm, 'payloadL', phys.payloadArm, 'cachedDyn', r.dynCache);
        else
            dynSub = humanoid.articulatedDynamics('compute', r.q, r.qd, [r.qx; r.qy; r.qz], [wR; wL], ...
                phys.artPhys, 'payloadR', phys.payloadArm, 'payloadL', phys.payloadArm);
        end
        A_dyn = dynSub.M + diag(dt * phys.b_joint);
        r.qd = A_dyn \ (dynSub.M * r.qd + dt * (r.tauAct + tauReact + tauLim - dynSub.c - dynSub.g));
    else
        J_eff = phys.J_joint;
        J_eff([1 2 3 7 8])  = J_eff([1 2 3 7 8])  + wR * [6; 3; 2; 10; 4] * (s^5);
        J_eff([4 5 6 9 10]) = J_eff([4 5 6 9 10]) + wL * [6; 3; 2; 10; 4] * (s^5);
        r.qd = (J_eff .* r.qd + dt * (r.tauAct + tauReact + tauLim)) ./ (J_eff + dt * phys.b_joint);
    end
    r.q  = r.q + dt * r.qd;

    % Coupled 3D LIPM + flywheel + external beam/assist force F_ext
    Fx_ext = F_ext(1); Fy_ext = F_ext(2); Fz_ext = F_ext(3);
    M_eff = M + max(0.0, -Fz_ext / g);

    % 3D gait sway & roll/yaw perturbations
    omegaGait = 2 * pi / max(cfg.control.gaitPeriod, 0.2);
    if abs(vRef) > 0.05 * phys.rtScale
        tauGaitRoll = 1.4 * (s^4) * sin(omegaGait * r.t);
        xGaitSway   = 0.008 * s * (cR - cL);
        tauAsymYaw  = 0.010 * (r.tauAct(1) - r.tauAct(4));
    else
        tauGaitRoll = 0.0;
        xGaitSway   = 0.0;
        tauAsymYaw  = 0.005 * (r.tauAct(1) - r.tauAct(4));
    end

    balScale = ones(20, 1);
    nz = abs(tauCmd) > 1e-3;
    balScale(nz) = max(-0.5, min(1.5, r.tauAct(nz) ./ tauCmd(nz)));
    tauBalEff = tauBalCmd .* balScale;

    hStance = wR * hR + wL * hL;
    if strcmpi(scenario, "IBeamConstruction")
        dzTarget = dzDesLift;
    else
        dzTarget = 0.55 * (hStance - r.h0_leg);
    end
    Fz_total = max(0.0, M * g - Fz_ext + 4500.0 * (s^2) * (dzTarget - r.dz) - (650.0 * (s^2.5) + phys.bworld) * r.vz);
    vz_dd = (Fz_total - M * g + Fz_ext - phys.bworld * r.vz) / M_eff;

    tauSagBal = (tauBalEff(1) + tauBalEff(4)) / 0.28 + (tauBalEff(3) + tauBalEff(6)) / 0.32;
    tauSagFoot = -M * g * max(-phys.L_foot, min(phys.L_foot, 0.18 * (r.qx - deg2rad(-2.5))));
    qx_dd = (phys.mt * g * phys.lt * (r.qx - deg2rad(-2.5)) - (phys.bpitch + phys.bworld) * r.wx + ...
             0.42 * tauSagBal + tauSagFoot + 0.28 * zc * Fy_ext) / phys.Ipitch;

    if strcmpi(scenario, "IBeamConstruction") && abs(vRef) <= 0.02 * phys.rtScale
        F_drive_y = -1.2 * M * (r.y - r.yStand0) - (1.8 * M / phys.rtScale) * r.vy - 0.20 * M * g * (r.qx - deg2rad(-2.5));
        fSagMax = 0.85 * M * g * (phys.L_foot / max(zc, 0.1));
        F_drive_y = max(-fSagMax, min(fSagMax, F_drive_y));
    else
        F_drive_y = (2.8 * M / phys.rtScale) * (vRef - r.vy) - 0.45 * M * g * (r.qx - deg2rad(-2.5));
    end
    F_tract_max = cfg.contact.staticFriction * max(Fz_total, 0.2 * M * g);
    F_drive_y = max(-F_tract_max, min(F_tract_max, F_drive_y));
    vy_dd = (F_drive_y - phys.bworld * r.vy + Fy_ext) / M_eff;

    W_eff = phys.W_foot + 0.85 * phys.W_hip * double(cR > 0.5 && cL > 0.5);
    tauLatBal = (tauBalEff(7) + tauBalEff(9)) / 0.70;
    tauAnkR   = tauBalEff(8) + tauBalEff(10);
    xSupCenter = r.xStepAnchor + xGaitSway;
    % Foot sole edge compliance keeps ground CoP inside 85% of active polygon half-width
    xCoP = xSupCenter + max(-0.85 * W_eff, min(0.85 * W_eff, 1.15 * (r.xLat - xSupCenter) - 0.85 * tauAnkR / (M * g)));
    tauFootRoll = -M * g * max(-phys.W_foot, min(phys.W_foot, 0.35 * (r.xLat - xCoP) + 0.70 * zc * r.qy));
    qy_dd = (phys.mt * g * phys.lt * r.qy - (phys.broll + phys.bworld) * r.wy + ...
             0.40 * tauLatBal + 0.30 * tauAnkR + tauFootRoll + tauGaitRoll + 0.32 * zc * Fx_ext) / phys.Iroll;

    F_lipm_x = M * (g / zc) * (r.xLat - xCoP) - 2.6 * M * r.strength * (r.xLat - xRef) - (2.0 * M / phys.rtScale) * r.strength * r.vx;
    vx_dd = (F_lipm_x - phys.bworld * r.vx + Fx_ext) / M_eff;

    tauArmYaw = -0.18 * r.tauAct(14) - 0.10 * (r.tauAct(15) - r.tauAct(18));
    qz_dd = (0.5 * (tauBalEff(11) + tauBalEff(12)) + tauArmYaw + tauAsymYaw + Tz_push - 20.0 * (s^4) * r.qz - (phys.byaw + phys.bworld) * r.wz) / phys.Iyaw;

    r.wx = r.wx + dt * qx_dd; r.wy = r.wy + dt * qy_dd; r.wz = r.wz + dt * qz_dd;
    r.qx = r.qx + dt * r.wx;  r.qy = r.qy + dt * r.wy;  r.qz = r.qz + dt * r.wz;
    r.vx = r.vx + dt * vx_dd; r.vy = r.vy + dt * vy_dd; r.vz = r.vz + dt * vz_dd;
    r.xLat = r.xLat + dt * r.vx;
    r.y    = r.y    + dt * r.vy;
    r.dz   = r.dz   + dt * r.vz;

    % Ground ZMP reflects ground reaction CoP + external moment residual (normalized by nominal weight)
    fzNorm = max(Fz_total, 0.5 * M * g);
    r.grfR = [wR * F_lipm_x; wR * F_drive_y; wR * Fz_total];
    r.grfL = [wL * F_lipm_x; wL * F_drive_y; wL * Fz_total];
    r.zmpX = xCoP + 0.04 * (zc / fzNorm) * Fx_ext;
    r.zmpY = r.y - (zc / max(g + vz_dd, 0.5 * g)) * (F_drive_y / M_eff) + 0.04 * (zc / fzNorm) * Fy_ext;
    r.zmpM = min(W_eff - abs(r.zmpX - xSupCenter), phys.L_foot - abs(r.zmpY - r.y));
end

function [tauAct, I_m, P_mech, P_elec, actState] = stepDualActuatorN( ...
        tauCmd, q, qd, actState, mode, ap, Ksea, Dsea, Tmax, dt)

    nJ = numel(tauCmd);
    pRef = max(0.005 * ap.Vmax * ap.Imax, 1e-3);

    if mode == 1
        tauAct = max(-Tmax, min(Tmax, tauCmd));
        I_m    = zeros(nJ, 1);
        P_mech = sum(abs(tauAct .* qd));
        P_elec = P_mech;
        actState.thetaM = q;
        actState.omegaM = qd;

    elseif mode == 2
        omegaMotor = ap.N_gear * qd;
        sCmd   = 0.5 * (1.0 + tanh((tauCmd .* qd) / pRef));
        etaCmd = (1.0 / ap.eta) + (ap.eta - 1.0 / ap.eta) * sCmd;
        I_cmd  = max(-ap.Imax, min(ap.Imax, tauCmd ./ (ap.N_gear * ap.Kt * etaCmd)));
        V_req  = I_cmd * ap.Ra + ap.Ke * omegaMotor;
        V_m    = max(-ap.Vmax, min(ap.Vmax, V_req));
        I_m    = max(-ap.Imax, min(ap.Imax, (V_m - ap.Ke * omegaMotor) / ap.Ra));
        sOut   = 0.5 * (1.0 + tanh(((ap.N_gear * ap.Kt * I_m) .* qd) / pRef));
        etaOut = (1.0 / ap.eta) + (ap.eta - 1.0 / ap.eta) * sOut;
        tauRaw = ap.N_gear * ap.Kt * etaOut .* I_m - ap.N_gear * ap.bRotor * omegaMotor;
        tauAct = max(-Tmax, min(Tmax, tauRaw));
        P_mech = sum(abs(tauAct .* qd));
        P_elec = sum(max(0.0, V_m .* I_m));
        actState.thetaM = q;
        actState.omegaM = qd;

    elseif mode == 3 || mode == 4
        nActSub = 4;
        dtAct = dt / nActSub;
        thetaM = actState.thetaM;
        omegaM = actState.omegaM;
        kdSea  = 0.25 * sqrt(ap.Jref * max(Ksea, 1e-3));
        tauSea = zeros(nJ, 1);
        I_m    = zeros(nJ, 1);
        V_m    = zeros(nJ, 1);
        for aSub = 1:nActSub
            tauSea      = Ksea * (thetaM - q) + Dsea * (omegaM - qd);
            tauMotorCmd = tauCmd + 0.5 * (tauCmd - tauSea) - kdSea * (omegaM - qd);
            omegaMotor  = ap.N_gear * omegaM;
            sCmd   = 0.5 * (1.0 + tanh((tauMotorCmd .* omegaM) / pRef));
            etaCmd = (1.0 / ap.eta) + (ap.eta - 1.0 / ap.eta) * sCmd;
            I_cmd  = max(-ap.Imax, min(ap.Imax, tauMotorCmd ./ (ap.N_gear * ap.Kt * etaCmd)));
            V_req  = I_cmd * ap.Ra + ap.Ke * omegaMotor;
            V_m    = max(-ap.Vmax, min(ap.Vmax, V_req));
            I_m    = max(-ap.Imax, min(ap.Imax, (V_m - ap.Ke * omegaMotor) / ap.Ra));
            sOut   = 0.5 * (1.0 + tanh(((ap.N_gear * ap.Kt * I_m) .* omegaM) / pRef));
            etaOut = (1.0 / ap.eta) + (ap.eta - 1.0 / ap.eta) * sOut;
            tauMotorOut = ap.N_gear * ap.Kt * etaOut .* I_m;
            omegaMdot   = (tauMotorOut - ap.bRef * omegaM - tauSea) / ap.Jref;
            omegaM = omegaM + dtAct * omegaMdot;
            thetaM = thetaM + dtAct * omegaM;
        end
        actState.thetaM = thetaM;
        actState.omegaM = omegaM;
        tauAct = max(-Tmax, min(Tmax, tauSea));
        P_mech = sum(abs(tauAct .* qd));
        P_elec = sum(max(0.0, V_m .* I_m));

    elseif mode == 5
        h = ap.hyd;
        nActSub = 4;
        dtAct = dt / nActSub;
        pLoad  = actState.pLoad;
        uValve = actState.uValve;
        Tlim   = min(Tmax, h.Tmax);
        tauDes = max(-Tlim, min(Tlim, tauCmd));
        pDes   = tauDes / max(h.Ap * h.rArm, 1e-8);

        Ch = h.V0 / max(2.0 * h.beta, 1.0);
        cOverDt = Ch / dtAct;
        alphaV  = dtAct / h.tauValve;
        gammaV  = alphaV / (1.0 + alphaV);
        qFlowMotion = h.Ap * h.rArm * qd;

        Qvalve = zeros(nJ, 1);
        for aSub = 1:nActSub
            dpRatio = max(0.05, 1.0 - sign(uValve) .* (pLoad / h.Ps));
            gQ = h.kv * sqrt(dpRatio);
            uV0 = (uValve / (1.0 + alphaV)) + gammaV * (h.Kp * (pDes / h.Ps) + qFlowMotion ./ max(gQ, 1e-9));
            denomP = cOverDt + h.cLeak + gQ .* gammaV * (h.Kp / h.Ps);
            pNew   = (cOverDt * pLoad + gQ .* uV0 - qFlowMotion) ./ denomP;
            uNew   = uV0 - gammaV * (h.Kp / h.Ps) * pNew;
            satMask = abs(uNew) > 1.0;
            if any(satMask)
                uNew(satMask) = max(-1.0, min(1.0, uNew(satMask)));
                pNew(satMask) = (cOverDt * pLoad(satMask) + gQ(satMask) .* uNew(satMask) - qFlowMotion(satMask)) ./ ...
                                (cOverDt + h.cLeak);
            end
            pLoad  = max(-h.Ps, min(h.Ps, pNew));
            uValve = uNew;
            Qvalve = gQ .* uValve;
        end
        actState.pLoad  = pLoad;
        actState.uValve = uValve;
        tauAct = max(-Tlim, min(Tlim, h.Ap * h.rArm * pLoad - h.damping * qd));
        I_m    = zeros(nJ, 1);
        P_mech = sum(abs(tauAct .* qd));
        P_elec = sum((h.Ps * (abs(Qvalve) + h.cLeak * abs(pLoad))) / h.etaPump);

    else
        pn = ap.pneu;
        eps0 = 0.125;
        eps1 = max(0.0, min(0.24, eps0 + (pn.rArm * q) / max(pn.L0, 1e-3)));
        eps2 = max(0.0, min(0.24, eps0 - (pn.rArm * q) / max(pn.L0, 1e-3)));

        aB = 3.0 / (tan(pn.braidAngle)^2);
        bB = 1.0 / (sin(pn.braidAngle)^2);
        f1 = max(0.05, (aB * ((1.0 - eps1).^2) - bB) / max(aB - bB, 1e-3));
        f2 = max(0.05, (aB * ((1.0 - eps2).^2) - bB) / max(aB - bB, 1e-3));

        Tscale = max(pn.Fmax * pn.rArm, 1e-3);
        tauDes = max(-Tmax, min(Tmax, tauCmd));
        pAvg   = min(0.65, 0.22 + 0.32 * min(1.0, abs(tauDes) / Tscale));
        deltaP = (tauDes / Tscale - pAvg .* (f1 - f2)) ./ max(f1 + f2, 0.1);
        p1Cmd  = pn.Ps * max(0.05, min(1.0, pAvg + deltaP));
        p2Cmd  = pn.Ps * max(0.05, min(1.0, pAvg - deltaP));

        nActSub = 4;
        dtAct = dt / nActSub;
        alphaP = dtAct / pn.tauP;
        p1 = actState.pPneu1;
        p2 = actState.pPneu2;
        p1Dot = zeros(nJ, 1);
        p2Dot = zeros(nJ, 1);
        for aSub = 1:nActSub
            p1New = (p1 + alphaP * p1Cmd) / (1.0 + alphaP);
            p2New = (p2 + alphaP * p2Cmd) / (1.0 + alphaP);
            p1Dot = (p1New - p1) / dtAct;
            p2Dot = (p2New - p2) / dtAct;
            p1 = p1New;
            p2 = p2New;
        end
        actState.pPneu1 = p1;
        actState.pPneu2 = p2;

        tauMusc = Tscale * ((p1 / pn.Ps) .* f1 - (p2 / pn.Ps) .* f2);
        tauAct  = max(-Tmax, min(Tmax, tauMusc - pn.dPass * qd - 0.08 * pn.kPass * q));
        I_m     = zeros(nJ, 1);
        P_mech  = sum(abs(tauAct .* qd));
        compWork = pn.Vch * 1.8 * (max(0.0, p1Dot) + max(0.0, p2Dot)) + max(0.0, tauAct .* qd);
        P_elec   = sum(compWork / pn.etaComp);
    end
end

function fell = checkFall(r, sc)
    fell = (r.dz <= -sc.heightChange) || (abs(r.xLat) > sc.lateral) || ...
           (max([abs(r.qx), abs(r.qy), abs(r.qz)]) >= deg2rad(sc.angle));
end

function lg = allocRobotLogs(nSteps, nJ)
    lg = struct( ...
        'qx', zeros(nSteps, 1), 'qy', zeros(nSteps, 1), 'qz', zeros(nSteps, 1), ...
        'xLat', zeros(nSteps, 1), 'dz', zeros(nSteps, 1), 'yPos', zeros(nSteps, 1), ...
        'pMech', zeros(nSteps, 1), 'pElec', zeros(nSteps, 1), ...
        'tau', zeros(nSteps, nJ), 'curr', zeros(nSteps, nJ), 'q', zeros(nSteps, nJ), ...
        'zmpX', zeros(nSteps, 1), 'zmpY', zeros(nSteps, 1), 'zmpM', zeros(nSteps, 1), ...
        'grfR', zeros(nSteps, 3), 'grfL', zeros(nSteps, 3));
end

function lg = storeRobotStep(lg, k, r)
    lg.qx(k)     = r.qx;
    lg.qy(k)     = r.qy;
    lg.qz(k)     = r.qz;
    lg.xLat(k)   = r.xLat;
    lg.dz(k)     = r.dz;
    lg.yPos(k)   = r.y;
    lg.pMech(k)  = r.pMech;
    lg.pElec(k)  = r.pElec;
    lg.tau(k,:)  = r.tauAct.';
    lg.curr(k,:) = r.I_m.';
    lg.q(k,:)    = r.q.';
    lg.zmpX(k)   = r.zmpX;
    lg.zmpY(k)   = r.zmpY;
    lg.zmpM(k)   = r.zmpM;
    lg.grfR(k,:) = r.grfR.';
    lg.grfL(k,:) = r.grfL.';
end

function tr = trimRobotLog(lg, idx, fellFlag)
    tr = struct( ...
        'qx', lg.qx(idx), 'qy', lg.qy(idx), 'qz', lg.qz(idx), ...
        'xLat', lg.xLat(idx), 'dz', lg.dz(idx), 'y', lg.yPos(idx), ...
        'jointAngles', lg.q(idx,:), 'jointTorques', lg.tau(idx,:), ...
        'grfRight', lg.grfR(idx,:), 'grfLeft', lg.grfL(idx,:), ...
        'zmpX', lg.zmpX(idx), 'zmpY', lg.zmpY(idx), 'zmpMargin', lg.zmpM(idx), ...
        'fell', fellFlag);
end

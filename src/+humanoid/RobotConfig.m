function cfg = RobotConfig(opts)
%ROBOTCONFIG Create parametric configuration struct for Humanoid GSC 2026.
%   cfg = humanoid.RobotConfig() returns the default configuration struct
%   backward-compatible with reference_example parameters and extended with
%   Froude-scaled sizing, 6/10-DOF flags, actuator/SEA parameters, sensor
%   noise, nested/RL/hybrid control parameters, push disturbance, and task
%   supervisor settings.
%
%   Name-Value Arguments:
%     scale               - Geometric scale factor (>0, default 1.0)
%     footScale           - Independent foot geometry multiplier relative to scale (>0, default 1.0)
%     massScale           - Optional override for mass scaling (default scale^3)
%     inertiaScale        - Optional override for inertia scaling (default scale^5)
%     comHeightScale      - Independent CoM height multiplier relative to scale (>0, default 1.0)
%     nominalMass         - Optional override for nominal mass in kg (default 70*massScale)
%     enableRoll          - Enable 10-DOF hip/ankle roll joints (default true)
%     enableYaw           - Enable 12-DOF hip yaw joints (default false)
%     enableAnkleYaw      - Enable ankle yaw joints (default false)
%     enableToe           - Enable compliant toe pitch joints (default false)
%     enableUpperBody     - Enable 8 upper-body DOFs: waist pitch/yaw + L/R shoulder pitch/roll + elbow pitch (default false)
%     enable3DGRF         - Enable 3D ground reaction force / ZMP logging in Simscape/reduced (default false)
%     actuatorMode        - 'Ideal'|'DC_Motor'|'SEA_Compliant'|'VSA_Compliant'|'Hydraulic'|'Pneumatic_McKibben'
%                           or 1..6 (default 'Ideal')
%     scaleResistance     - Scale armature resistance Ra as s^(-0.5) for exact electrical Froude scaling (default false)
%     archMode            - 'CPG_OpenLoop'|'Nested_Balance_CPG'|'RL_Policy'|'Hybrid_RL_Nested'
%                           or 1|2|3|4 (default 'CPG_OpenLoop')
%     cpgMode             - 'Waypoint'|'AdaptiveOscillator' or 1|2 (default 'Waypoint')
%     taskMode            - 'WalkCycle'|'Jump'|'Reach'|'Baseball'|'DualRobot'|'Leaning' or 1..6 (default 'WalkCycle')
%     enableNoise         - Enable sensor noise (default false)
%     enableVision        - Enable vision target/ball sensing noise (default false)
%     visionNoiseStd      - Optional override for vision position noise std in m (default 0.015*scale)
%     imuBiasAccel_mps2   - IMU accelerometer bias in m/s^2 (default 0.0)
%     imuBiasGyro_radps   - IMU gyro bias in rad/s (default 0.0)
%     quantBits           - Sensor ADC quantization bits (0 = off, default 0)
%     sensorDelaySteps    - Discrete sensor delay in Ts steps (default 0)
%     leanAngleDeg        - Target leaning angle in deg for Leaning task (default 10.0)
%     leanHoldDuration_s  - Hold duration in s for Leaning task (default 2.0*sqrt(scale))
%     terrainSlopeDeg     - Terrain slope angle in deg (+ uphill, default 0)
%     terrainRoughness_m  - Terrain height roughness amplitude in m (default 0)
%     turnRateCmd_radps   - Commanded yaw turn rate in rad/s (default 0)
%     enableStateflowTask - Enable Stateflow task supervisor (default false)
%     crouchDepth         - Optional override for crouch depth in m (default 0.25*scale)
%     tStop               - Optional override for STOPPING phase start time in s (default 6*sqrt(scale))
%     tCrouch             - Optional override for CROUCH phase start time in s (default 8*sqrt(scale))
%     tRecover            - Optional override for RECOVER phase start time in s (default 11*sqrt(scale))
%     nominalSpeed        - Optional override for nominal walking speed in m/s (default 0.95*sqrt(scale))
%     pushFx              - Lateral push force in N (default 0)
%     pushFy              - Sagittal push force in N (default 0)
%     pushAngleDeg        - Horizontal push direction angle in deg (0 = +Fx lateral; overrides Fx/Fy direction when nonzero, default 0)
%     pushTz              - Yaw push torque disturbance in Nm (default 0)
%     pushTime            - Push start time in s (default 5.0)
%     pushDuration        - Push duration in s (default 0.2)
%     Tf                  - Simulation stop time in s (default 20)
%     Ts                  - Control/sensing sample time in s (default 0.025)
%     worldDamping        - Optional override for Bushing Joint damping
%     gaitPeriod          - Optional override for gait period in s
%     waypoints           - Optional 1x12 vector or 3x4 matrix of normalized waypoints
%     seaStiffness        - Optional override for SEA spring stiffness (Nm/rad)
%     seaDamping          - Optional override for SEA damping (Nms/rad)
%     vsaStiffnessMin     - Optional override for VSA minimum stiffness (Nm/rad)
%     vsaStiffnessMax     - Optional override for VSA maximum stiffness (Nm/rad)
%     toeStiffness        - Optional override for compliant toe stiffness (Nm/rad, default 18*scale^4)
%     toeDamping          - Optional override for compliant toe damping (Nms/rad, default 0.6*scale^4.5)
%     rl10WeightsPath     - Optional path to 10-DOF RL weights .mat file
%     jumpTargetHeight    - Target jump apex height in m (default 0.35*scale)
%     reachTarget         - 3x1 reaching target in m (default [0.15; 0.45; 1.15]*scale)
%     baseballPitchSpeed  - Baseball pitch speed in m/s (default 12*sqrt(scale))
%     dualScenario        - 'IBeamConstruction'|'HealthcareAssist' (default 'IBeamConstruction')
%     leanAngleDeg        - Target lean angle in deg for Leaning task (default 10)
%     leanHoldDuration_s  - Lean hold duration in s (default 2*sqrt(scale))
%     dynamicsMode        - 'reduced' (decoupled + LIPM) or 'articulated' (coupled M(q)qdd+Cqd+g, default 'reduced')
%     synthesize          - Run LQR/PD controller synthesis (default true)

arguments
    opts.scale (1,1) double {mustBePositive} = 1.0
    opts.footScale (1,1) double {mustBePositive} = 1.0
    opts.massScale double = []
    opts.inertiaScale double = []
    opts.comHeightScale (1,1) double {mustBePositive} = 1.0
    opts.nominalMass double = []
    opts.enableRoll (1,1) logical = true
    opts.enableYaw (1,1) logical = false
    opts.enableAnkleYaw (1,1) logical = false
    opts.enableToe (1,1) logical = false
    opts.enableUpperBody (1,1) logical = false
    opts.enable3DGRF (1,1) logical = false
    opts.actuatorMode {mustBeValidActuatorMode} = 'Ideal'
    opts.scaleResistance (1,1) logical = false
    opts.archMode {mustBeValidArchMode} = 'CPG_OpenLoop'
    opts.cpgMode {mustBeValidCpgMode} = 'Waypoint'
    opts.taskMode {mustBeValidTaskMode} = 'WalkCycle'
    opts.enableNoise (1,1) logical = false
    opts.enableVision (1,1) logical = false
    opts.visionNoiseStd double = []
    opts.imuBiasAccel_mps2 (1,1) double = 0.0
    opts.imuBiasGyro_radps (1,1) double = 0.0
    opts.quantBits (1,1) double {mustBeNonnegative, mustBeInteger} = 0
    opts.sensorDelaySteps (1,1) double {mustBeNonnegative, mustBeInteger} = 0
    opts.terrainSlopeDeg (1,1) double = 0.0
    opts.terrainRoughness_m (1,1) double {mustBeNonnegative} = 0.0
    opts.turnRateCmd_radps (1,1) double = 0.0
    opts.enableStateflowTask (1,1) logical = false
    opts.crouchDepth double = []
    opts.tStop double = []
    opts.tCrouch double = []
    opts.tRecover double = []
    opts.nominalSpeed double = []
    opts.pushFx (1,1) double = 0.0
    opts.pushFy (1,1) double = 0.0
    opts.pushAngleDeg (1,1) double = 0.0
    opts.pushTz (1,1) double = 0.0
    opts.pushTime (1,1) double {mustBeNonnegative} = 5.0
    opts.pushDuration (1,1) double {mustBePositive} = 0.2
    opts.Tf (1,1) double {mustBePositive} = 20.0
    opts.Ts (1,1) double {mustBePositive} = 0.025
    opts.worldDamping double = []
    opts.gaitPeriod double = []
    opts.waypoints double = []
    opts.seaStiffness double = []
    opts.seaDamping double = []
    opts.vsaStiffnessMin double = []
    opts.vsaStiffnessMax double = []
    opts.toeStiffness double = []
    opts.toeDamping double = []
    opts.rl10WeightsPath string = ""
    opts.jumpTargetHeight double = []
    opts.reachTarget double = []
    opts.baseballPitchSpeed double = []
    opts.dualScenario (1,1) string {mustBeMember(opts.dualScenario, ["IBeamConstruction", "HealthcareAssist"])} = "IBeamConstruction"
    opts.leanAngleDeg (1,1) double = 10.0
    opts.leanHoldDuration_s double = []
    opts.dynamicsMode (1,1) string {mustBeMember(opts.dynamicsMode, ["reduced", "articulated"])} = "reduced"
    opts.synthesize (1,1) logical = true
end

s = opts.scale;
[actModeNum, actModeName]   = parseActuatorMode(opts.actuatorMode);
[archModeNum, archModeName] = parseArchMode(opts.archMode);
[cpgModeNum, cpgModeName]   = parseCpgMode(opts.cpgMode);
[taskModeNum, taskModeName] = parseTaskMode(opts.taskMode);

%% 1. Reference-compatible joint limits (deg)
cfg.jointLimits.hipFrontalUpperLimit       =  30;
cfg.jointLimits.hipFrontalLowerLimit       = -90;
cfg.jointLimits.kneeUpperLimit             =  90;
cfg.jointLimits.kneeLowerLimit             =   5;
cfg.jointLimits.ankleUpperLimit            =  20;
cfg.jointLimits.ankleLowerLimit            = -20;
cfg.jointLimits.shoulderFrontalUpperLimit  = 110;
cfg.jointLimits.shoulderFrontalLowerLimit  = -30;
cfg.jointLimits.shoulderSagittalUpperLimit =  90;
cfg.jointLimits.shoulderSagittalLowerLimit = -30;
cfg.jointLimits.hipRollUpperLimit          =  25;
cfg.jointLimits.hipRollLowerLimit          = -25;
cfg.jointLimits.ankleRollUpperLimit        =  20;
cfg.jointLimits.ankleRollLowerLimit        = -20;
cfg.jointLimits.hipYawUpperLimit           =  25;
cfg.jointLimits.hipYawLowerLimit           = -25;
cfg.jointLimits.ankleYawUpperLimit         =  20;
cfg.jointLimits.ankleYawLowerLimit         = -20;
cfg.jointLimits.toeUpperLimit              =  45;
cfg.jointLimits.toeLowerLimit              = -20;
cfg.jointLimits.waistPitchUpperLimit       =  35;
cfg.jointLimits.waistPitchLowerLimit       = -25;
cfg.jointLimits.waistYawUpperLimit         =  45;
cfg.jointLimits.waistYawLowerLimit         = -45;
cfg.jointLimits.elbowPitchUpperLimit       = 120;
cfg.jointLimits.elbowPitchLowerLimit       =   0;

%% 2. Material properties (density invariant under geometric scaling)
cfg.materialProperties.lowerBodyDensity = 990;   % kg/m^3
cfg.materialProperties.upperBodyDensity = 1900;  % kg/m^3

%% 3. Froude-scaled sizing metadata
% Under Froude similarity (constant g):
%   L ~ s, t ~ s^0.5, m ~ s^3, I ~ s^5, F ~ s^3, tau ~ s^4, K_rot ~ s^4, D_rot ~ s^4.5
if isempty(opts.massScale)
    massScaleVal = s^3;
else
    validateattributes(opts.massScale, {'double'}, {'scalar', 'positive'});
    massScaleVal = opts.massScale;
end
if isempty(opts.inertiaScale)
    inertiaScaleVal = s^5;
else
    validateattributes(opts.inertiaScale, {'double'}, {'scalar', 'positive'});
    inertiaScaleVal = opts.inertiaScale;
end
if isempty(opts.nominalMass)
    nomMassKg = 70.0 * massScaleVal;
else
    validateattributes(opts.nominalMass, {'double'}, {'scalar', 'positive'});
    nomMassKg = opts.nominalMass;
end

cfg.sizing.scale              = s;
cfg.sizing.massScale          = massScaleVal;
cfg.sizing.inertiaScale       = inertiaScaleVal;
cfg.sizing.footScale          = s * opts.footScale;
cfg.sizing.footScaleRel       = opts.footScale;
cfg.sizing.comHeightScale     = opts.comHeightScale;
cfg.sizing.timeScale          = sqrt(s);
cfg.sizing.forceScale         = s^3;
cfg.sizing.torqueScale        = s^4;
cfg.sizing.nominalHeight_m    = 1.54 * s;
cfg.sizing.nominalComHeight_m = 0.92 * s * opts.comHeightScale;
cfg.sizing.nominalMass_kg     = nomMassKg;

%% 4. Simulation parameters
if isempty(opts.worldDamping)
    % Lower artificial skyhook damping when active 10-DOF lateral/roll balance is enabled
    if opts.enableRoll
        baseWorldDamping = 0.5;
    else
        baseWorldDamping = 3.0;
    end
    cfg.simulation.worldDamping = baseWorldDamping * s^2.5;
else
    validateattributes(opts.worldDamping, {'double'}, {'scalar', 'nonnegative'});
    cfg.simulation.worldDamping = opts.worldDamping;
end
cfg.simulation.initialHeight = 1.54 * s;
cfg.simulation.Ts            = opts.Ts;
cfg.simulation.Tf            = opts.Tf;
cfg.simulation.dynamicsMode  = char(opts.dynamicsMode);

%% 5. Spatial contact force parameters (Froude-scaled stiffness/damping/geometry)
cfg.contact.stiffness        = 1e5 * s^2;      % N/m  (F/dx ~ s^3 / s = s^2)
cfg.contact.damping          = 1e5 * s^2.5;    % Ns/m (F/v  ~ s^3 / s^0.5 = s^2.5)
cfg.contact.transitionWidth  = 1e-3 * s;       % m
cfg.contact.staticFriction   = 1.0;
cfg.contact.dynamicFriction  = 0.9;
cfg.contact.criticalVelocity = 1e-3 * sqrt(s); % m/s
cfg.contact.contactRadius    = 0.01 * s;       % m

%% 6. Joint PD controller & torque limits (Froude-scaled)
cfg.controller.hipFrontalStiffness = 80.0 * s^4;    % Nm/rad
cfg.controller.hipFrontalDamping   =  1.0 * s^4.5;  % Nms/rad
cfg.controller.kneeStiffness       = 80.0 * s^4;
cfg.controller.kneeDamping         =  1.0 * s^4.5;
cfg.controller.ankleStiffness      = 80.0 * s^4;
cfg.controller.ankleDamping        =  1.0 * s^4.5;
cfg.controller.hipRollStiffness    = 90.0 * s^4;
cfg.controller.hipRollDamping      =  2.0 * s^4.5;
cfg.controller.ankleRollStiffness  = 60.0 * s^4;
cfg.controller.ankleRollDamping    =  1.5 * s^4.5;
cfg.controller.hipYawStiffness     = 70.0 * s^4;
cfg.controller.hipYawDamping       =  1.5 * s^4.5;
cfg.controller.ankleYawStiffness   = 55.0 * s^4;
cfg.controller.ankleYawDamping     =  1.2 * s^4.5;
if isempty(opts.toeStiffness)
    toeStiffVal = 18.0 * s^4;
else
    validateattributes(opts.toeStiffness, {'double'}, {'scalar', 'positive'});
    toeStiffVal = opts.toeStiffness;
end
if isempty(opts.toeDamping)
    toeDampVal = 0.6 * s^4.5;
else
    validateattributes(opts.toeDamping, {'double'}, {'scalar', 'nonnegative'});
    toeDampVal = opts.toeDamping;
end
cfg.controller.toeStiffness        = toeStiffVal;
cfg.controller.toeDamping          = toeDampVal;
cfg.controller.waistPitchStiffness = 140.0 * s^4;
cfg.controller.waistPitchDamping   =   4.0 * s^4.5;
cfg.controller.waistYawStiffness   = 110.0 * s^4;
cfg.controller.waistYawDamping     =   3.0 * s^4.5;
cfg.controller.shoulderStiffness   =  45.0 * s^4;
cfg.controller.shoulderDamping     =   1.5 * s^4.5;
cfg.controller.elbowStiffness      =  35.0 * s^4;
cfg.controller.elbowDamping        =   1.0 * s^4.5;

cfg.torqueLimits.hipFrontal = 100.0 * s^4; % Nm
cfg.torqueLimits.knee       = 100.0 * s^4;
cfg.torqueLimits.ankle      = 100.0 * s^4;
cfg.torqueLimits.hipRoll    =  80.0 * s^4;
cfg.torqueLimits.ankleRoll  =  60.0 * s^4;
cfg.torqueLimits.hipYaw     =  50.0 * s^4;
cfg.torqueLimits.ankleYaw   =  35.0 * s^4;
cfg.torqueLimits.toe        =  30.0 * s^4;
cfg.torqueLimits.waistPitch = 120.0 * s^4;
cfg.torqueLimits.waistYaw   =  90.0 * s^4;
cfg.torqueLimits.shoulder   =  50.0 * s^4;
cfg.torqueLimits.elbow      =  40.0 * s^4;

%% 7. Stopping criteria
cfg.stoppingCriteria.heightChange    = 0.5 * s;       % m
cfg.stoppingCriteria.lateral         = 1.0 * s;       % m
cfg.stoppingCriteria.angle           = 30;            % deg
cfg.stoppingCriteria.timeoutTime     = 2.0 * sqrt(s); % s
cfg.stoppingCriteria.timeoutDistance = 1.0 * s;       % m

%% 8. Reward weights (reference_example compatible)
cfg.reward.forwardRewardWeight   = 1.0;
cfg.reward.timestepRewardWeight  = 1.0;
cfg.reward.powerPenaltyWeight    = 5e-4 / (s^3.5);
cfg.reward.verticalPenaltyWeight = 25.0 / (s^2);
if archModeNum == 3 || archModeNum == 4
    cfg.reward.lateralPenaltyWeight = 5.0 / (s^2);
else
    cfg.reward.lateralPenaltyWeight = 2.5 / (s^2);
end

%% 9. Display parameters (reference_example compatible)
cfg.display.tileColour    = [0.956, 0.941, 0.941];
cfg.display.floorColour   = [0.756, 0.741, 0.741];
cfg.display.tileThickness = 0.005 * s;
cfg.display.planeWidth    = 2.0 * s;
cfg.display.planeLength   = 50.0 * s;
cfg.display.planeHeight   = 1.0 * s;

%% 10. Degrees of freedom (6 / 10 / 12+ leg DOFs + optional 8-DOF upper body)
cfg.dofs.enableRoll       = double(opts.enableRoll);
cfg.dofs.enableYaw        = double(opts.enableYaw);
cfg.dofs.enableAnkleYaw   = double(opts.enableAnkleYaw);
cfg.dofs.enableToe        = double(opts.enableToe);
cfg.dofs.enableUpperBody  = double(opts.enableUpperBody);
cfg.dofs.hipRollLimits    = [-25, 25];
cfg.dofs.ankleRollLimits  = [-20, 20];
cfg.dofs.hipYawLimits     = [-25, 25];
cfg.dofs.ankleYawLimits   = [-20, 20];
cfg.dofs.toeLimits        = [-20, 45];
cfg.dofs.toeStiffness     = toeStiffVal;
cfg.dofs.toeDamping       = toeDampVal;
cfg.dofs.numActiveLegDofs = 6 + 4 * double(opts.enableRoll) + 2 * double(opts.enableYaw) + ...
                            2 * double(opts.enableAnkleYaw) + 2 * double(opts.enableToe);
cfg.dofs.numUpperBodyDofs = 8 * double(opts.enableUpperBody);
cfg.dofs.numTotalDofs     = cfg.dofs.numActiveLegDofs + cfg.dofs.numUpperBodyDofs;

cfg.kinematics = struct( ...
    'enableRoll',       cfg.dofs.enableRoll, ...
    'enableYaw',        cfg.dofs.enableYaw, ...
    'enableAnkleYaw',   cfg.dofs.enableAnkleYaw, ...
    'enableToe',        cfg.dofs.enableToe, ...
    'enableUpperBody',  cfg.dofs.enableUpperBody, ...
    'enable3DGRF',      double(opts.enable3DGRF), ...
    'numLegDofs',       cfg.dofs.numActiveLegDofs, ...
    'numUpperBodyDofs', cfg.dofs.numUpperBodyDofs, ...
    'numTotalDofs',     cfg.dofs.numTotalDofs);

%% 11. Actuator, SEA & VSA parameters
cfg.actuator.mode      = actModeNum;
cfg.actuator.modeName  = actModeName;
cfg.actuator.gearRatio = 50;
cfg.actuator.Kt        = 0.12 * s^2;      % Nm/A
cfg.actuator.Ke        = 0.12 * s^2;      % V/(rad/s)
if opts.scaleResistance
    cfg.actuator.Ra    = 0.4 * s^(-0.5);  % Ohm (Froude-consistent I*Ra ~ s^1.5)
else
    cfg.actuator.Ra    = 0.4;             % Ohm
end
cfg.actuator.scaleResistance = double(opts.scaleResistance);
cfg.actuator.Vmax      = 48.0 * s^1.5;    % V
cfg.actuator.Imax      = 25.0 * s^2;      % A
cfg.actuator.Jrotor    = 1.5e-4 * s^5;    % kg*m^2
cfg.actuator.bRotor    = 1.0e-4 * s^4.5;  % Nms/rad
cfg.actuator.etaGear   = 0.90;            % gearbox efficiency
if isempty(opts.seaStiffness)
    cfg.actuator.seaStiffness = 350.0 * s^4;   % Nm/rad
else
    validateattributes(opts.seaStiffness, {'double'}, {'scalar', 'positive'});
    cfg.actuator.seaStiffness = opts.seaStiffness;
end
if isempty(opts.seaDamping)
    cfg.actuator.seaDamping = 3.5 * s^4.5;     % Nms/rad
else
    validateattributes(opts.seaDamping, {'double'}, {'scalar', 'nonnegative'});
    cfg.actuator.seaDamping = opts.seaDamping;
end
if isempty(opts.vsaStiffnessMin)
    cfg.actuator.vsaStiffnessMin = 120.0 * s^4;
else
    validateattributes(opts.vsaStiffnessMin, {'double'}, {'scalar', 'positive'});
    cfg.actuator.vsaStiffnessMin = opts.vsaStiffnessMin;
end
if isempty(opts.vsaStiffnessMax)
    cfg.actuator.vsaStiffnessMax = 700.0 * s^4;
else
    validateattributes(opts.vsaStiffnessMax, {'double'}, {'scalar', 'positive'});
    cfg.actuator.vsaStiffnessMax = opts.vsaStiffnessMax;
end
cfg.actuator.vsaStiffnessNom = cfg.actuator.seaStiffness;
cfg.actuator.vsaDampingMin   = 1.5 * s^4.5;
cfg.actuator.vsaDampingMax   = 8.0 * s^4.5;
cfg.actuator.vsaModGain      = 1.8;

% Hydraulic actuator parameters (mode=5, Froude-scaled: P ~ s, A ~ s^2, L ~ s, tau ~ sqrt(s))
cfg.actuator.hydMaxPressure_Pa = 2.1e7 * s;       % Pa (210 bar at s=1)
cfg.actuator.hydPistonArea_m2  = 3.0e-4 * s^2;    % m^2
cfg.actuator.hydMomentArm_m    = 0.025 * s;       % m
cfg.actuator.hydBulkMod_Pa     = 1.4e9 * s;       % Pa
cfg.actuator.hydValveTau_s     = 0.012 * sqrt(s); % s
cfg.actuator.hydChamberLen_m   = 0.08 * s;        % m
cfg.actuator.hydLeakageCoeff   = 1.0e-12 * s^1.5; % m^3/(s*Pa)
cfg.actuator.hydEta            = 0.82;

hydChamberVol_m3 = cfg.actuator.hydPistonArea_m2 * cfg.actuator.hydChamberLen_m;
hydMaxTorque_Nm  = cfg.actuator.hydMaxPressure_Pa * cfg.actuator.hydPistonArea_m2 * cfg.actuator.hydMomentArm_m;
cfg.actuator.hydraulic = struct( ...
    'supplyPressure_Pa', double(cfg.actuator.hydMaxPressure_Pa), ...
    'pistonArea_m2',     double(cfg.actuator.hydPistonArea_m2), ...
    'momentArm_m',       double(cfg.actuator.hydMomentArm_m), ...
    'valveGain',         double(2.2e-4 * (s^2.5)), ...
    'leakageCoeff',      double(cfg.actuator.hydLeakageCoeff), ...
    'bulkModulus_Pa',    double(cfg.actuator.hydBulkMod_Pa), ...
    'chamberVol_m3',     double(hydChamberVol_m3), ...
    'pumpEfficiency',    double(cfg.actuator.hydEta), ...
    'tauValve_s',        double(cfg.actuator.hydValveTau_s), ...
    'damping_Nms',       double(3.2 * (s^4.5)), ...
    'maxTorque_Nm',      double(hydMaxTorque_Nm));

% Pneumatic McKibben muscle parameters (mode=6, Froude-scaled: P ~ s, F ~ s^3, L ~ s, tau ~ sqrt(s))
cfg.actuator.pneuMaxPressure_Pa = 6.0e5 * s;       % Pa (6 bar at s=1)
cfg.actuator.pneuRestLength_m   = 0.22 * s;        % m
cfg.actuator.pneuK_N            = 4200.0 * s^3;    % N
cfg.actuator.pneuMomentArm_m    = 0.035 * s;       % m
cfg.actuator.pneuMaxStrain      = 0.25;            % dimensionless
cfg.actuator.pneuTau_s          = 0.045 * sqrt(s); % s
cfg.actuator.pneuDamping_Nms    = 3.0 * s^4.5;     % Nms/rad
cfg.actuator.pneuEta            = 0.68;

cfg.actuator.pneumatic = struct( ...
    'supplyPressure_Pa',  double(cfg.actuator.pneuMaxPressure_Pa), ...
    'maxForce_N',         double(cfg.actuator.pneuK_N), ...
    'momentArm_m',        double(cfg.actuator.pneuMomentArm_m), ...
    'restLength_m',       double(cfg.actuator.pneuRestLength_m), ...
    'braidAngle_rad',     double(deg2rad(25.0)), ...
    'tauPressure_s',      double(cfg.actuator.pneuTau_s), ...
    'passiveStiffness_Nm',double(65.0 * (s^4)), ...
    'passiveDamping_Nms', double(cfg.actuator.pneuDamping_Nms), ...
    'compressorEff',      double(cfg.actuator.pneuEta));

%% 12. Sensor & vision noise parameters
cfg.sensors.enableNoise        = double(opts.enableNoise);
cfg.sensors.angleNoiseStd      = deg2rad(0.15);     % rad
cfg.sensors.velNoiseStd        = 0.02 / sqrt(s);    % rad/s
cfg.sensors.imuAngleNoiseStd   = deg2rad(0.25);     % rad
cfg.sensors.imuRateNoiseStd    = 0.015 / sqrt(s);   % rad/s
cfg.sensors.imuBiasAccel_mps2  = double(opts.imuBiasAccel_mps2);
cfg.sensors.imuBiasGyro_radps  = double(opts.imuBiasGyro_radps) / sqrt(s);
cfg.sensors.quantBits          = double(opts.quantBits);
cfg.sensors.sensorDelaySteps   = double(opts.sensorDelaySteps);
cfg.sensors.noiseSeed          = 42;
if isempty(opts.visionNoiseStd)
    visNoiseVal = 0.015 * s;
else
    validateattributes(opts.visionNoiseStd, {'double'}, {'scalar', 'nonnegative'});
    visNoiseVal = opts.visionNoiseStd;
end
cfg.sensors.enableVision     = double(opts.enableVision);
cfg.sensors.visionNoiseStd   = visNoiseVal;       % m
cfg.sensors.visionNoiseStd_m = visNoiseVal;       % m

cfg.noise = struct( ...
    'enableNoise',    cfg.sensors.enableNoise, ...
    'enableVision',   cfg.sensors.enableVision, ...
    'visionNoiseStd', visNoiseVal, ...
    'noiseSeed',      cfg.sensors.noiseSeed);

%% 13. Control architecture, CPG waypoints, LQR placeholders & Stateflow schedule
cfg.control.archMode     = archModeNum;
cfg.control.archModeName = archModeName;
cfg.control.cpgMode      = cpgModeNum;
cfg.control.cpgModeName  = cpgModeName;
cfg.control.taskMode     = taskModeNum;

repoRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg.control.rlWeightsPath = fullfile(repoRoot, 'models', 'rl_actor_weights.mat');
if strlength(opts.rl10WeightsPath) == 0
    cfg.control.rl10WeightsPath = fullfile(repoRoot, 'models', 'rl_actor_10dof_weights.mat');
else
    cfg.control.rl10WeightsPath = char(opts.rl10WeightsPath);
end

if isempty(opts.gaitPeriod)
    cfg.control.gaitPeriod = 1.3537 * sqrt(s); % Froude-scaled pre-trained GA period
else
    validateattributes(opts.gaitPeriod, {'double'}, {'scalar', 'positive'});
    cfg.control.gaitPeriod = opts.gaitPeriod;
end

if isempty(opts.waypoints)
    % Pre-trained GA waypoints from reference_example/sm_humanoid_walker_ga_train.m
    xDefault = [ 0.9182,  0.9441,  0.6705, -0.2348, ...
                -0.2725, -1.0000, -0.9120,  0.5830, ...
                -0.1476,  0.5914, -0.5010, -0.7179];
    wpVal = reshape(xDefault, 4, 3).';
else
    if isequal(size(opts.waypoints), [3, 4])
        wpVal = opts.waypoints;
    elseif numel(opts.waypoints) == 12
        wpVal = reshape(opts.waypoints(:), 4, 3).';
    else
        error('humanoid:RobotConfig:InvalidWaypoints', ...
            'waypoints must be a 3x4 matrix or 12-element vector.');
    end
end
nPoints = size(wpVal, 2);
cfg.control.waypoints.value   = wpVal;
cfg.control.waypoints.trigger = (0:(nPoints-1)) / nPoints;

% Initial placeholders (populated by synthesizeControllers)
cfg.control.lqrSagittalGain       = zeros(1, 4);
cfg.control.lqrLateralGain        = zeros(1, 4);
cfg.control.lqrYawGain            = zeros(1, 2);
cfg.control.anklePitchGain        = zeros(1, 2);
cfg.control.ankleRollGain         = zeros(1, 2);
cfg.control.lipmNaturalFreq       = sqrt(9.81 / cfg.sizing.nominalComHeight_m);
cfg.control.capturePointTimeConst = sqrt(cfg.sizing.nominalComHeight_m / 9.81);
cfg.control.capturePointGain      = [1.0, cfg.control.capturePointTimeConst];
cfg.control.brakingGain           = zeros(1, 2);
cfg.control.upperBody             = struct();
cfg.control.vsa                   = struct();
cfg.control.adaptiveCpg           = struct();
cfg.control.hydraulic             = struct();
cfg.control.pneumatic             = struct();
cfg.control.ankleYaw              = struct();
cfg.control.toe                   = struct();
cfg.control.turnRate              = struct();
cfg.control.slope                 = struct();

if isempty(opts.tStop)
    tStopVal = 6.0 * sqrt(s);
else
    validateattributes(opts.tStop, {'double'}, {'scalar', 'nonnegative'});
    tStopVal = opts.tStop;
end
if isempty(opts.tCrouch)
    tCrouchVal = 8.0 * sqrt(s);
else
    validateattributes(opts.tCrouch, {'double'}, {'scalar', 'nonnegative'});
    tCrouchVal = opts.tCrouch;
end
if isempty(opts.tRecover)
    tRecoverVal = 11.0 * sqrt(s);
else
    validateattributes(opts.tRecover, {'double'}, {'scalar', 'nonnegative'});
    tRecoverVal = opts.tRecover;
end
if isempty(opts.crouchDepth)
    crouchDepthVal = 0.25 * s;
else
    validateattributes(opts.crouchDepth, {'double'}, {'scalar', 'nonnegative'});
    crouchDepthVal = opts.crouchDepth;
end
if isempty(opts.nominalSpeed)
    nomSpeedVal = 0.95 * sqrt(s);
else
    validateattributes(opts.nominalSpeed, {'double'}, {'scalar', 'nonnegative'});
    nomSpeedVal = opts.nominalSpeed;
end

cfg.control.enableStateflowTask = double(opts.enableStateflowTask);
cfg.control.taskSchedule = struct( ...
    'tStop',       tStopVal, ...
    'tCrouch',     tCrouchVal, ...
    'tRecover',    tRecoverVal, ...
    'crouchDepth', crouchDepthVal);

%% 14. Push disturbance (supports multi-directional angle & yaw torque)
if opts.pushAngleDeg ~= 0.0
    if opts.pushFy == 0.0
        fMag = opts.pushFx;
    else
        fMag = hypot(opts.pushFx, opts.pushFy);
    end
    fxEff = fMag * cosd(opts.pushAngleDeg);
    fyEff = fMag * sind(opts.pushAngleDeg);
else
    fxEff = opts.pushFx;
    fyEff = opts.pushFy;
end
cfg.disturbance.enable       = double(fxEff ~= 0 || fyEff ~= 0 || opts.pushTz ~= 0);
cfg.disturbance.tStart       = opts.pushTime;
cfg.disturbance.duration     = opts.pushDuration;
cfg.disturbance.Fx           = fxEff;
cfg.disturbance.Fy           = fyEff;
cfg.disturbance.Tz           = opts.pushTz;
cfg.disturbance.pushAngleDeg = opts.pushAngleDeg;

%% 15. Task specification
if isempty(opts.jumpTargetHeight)
    jumpH = 0.35 * s;
else
    validateattributes(opts.jumpTargetHeight, {'double'}, {'scalar', 'positive'});
    jumpH = opts.jumpTargetHeight;
end
if isempty(opts.reachTarget)
    reachTgt = [0.15; 0.45; 1.15] * s;
else
    validateattributes(opts.reachTarget, {'double'}, {'numel', 3});
    reachTgt = opts.reachTarget(:);
end
if isempty(opts.baseballPitchSpeed)
    ballSpd = 12.0 * sqrt(s);
else
    validateattributes(opts.baseballPitchSpeed, {'double'}, {'scalar', 'positive'});
    ballSpd = opts.baseballPitchSpeed;
end

cfg.terrain = struct( ...
    'terrainSlopeDeg',    opts.terrainSlopeDeg, ...
    'slopeRad',           deg2rad(opts.terrainSlopeDeg), ...
    'terrainRoughness_m', opts.terrainRoughness_m, ...
    'seed',               101);

if isempty(opts.leanHoldDuration_s)
    leanHoldVal = 2.0 * sqrt(s);
else
    validateattributes(opts.leanHoldDuration_s, {'double'}, {'scalar', 'positive'});
    leanHoldVal = opts.leanHoldDuration_s;
end

cfg.task.mode                  = taskModeNum;
cfg.task.modeName              = taskModeName;
cfg.task.enableStateflow       = double(opts.enableStateflowTask);
cfg.task.tStop                 = cfg.control.taskSchedule.tStop;
cfg.task.tCrouch               = cfg.control.taskSchedule.tCrouch;
cfg.task.tRecover              = cfg.control.taskSchedule.tRecover;
cfg.task.crouchDepth           = cfg.control.taskSchedule.crouchDepth;
cfg.task.nominalSpeed          = nomSpeedVal; % m/s
cfg.task.turnRateCmd_radps     = opts.turnRateCmd_radps;
cfg.task.terrainSlopeDeg       = opts.terrainSlopeDeg;
cfg.task.terrainRoughness_m    = opts.terrainRoughness_m;
cfg.task.jumpTargetHeight_m    = jumpH;
cfg.task.jumpPreloadTime_s     = 0.6 * sqrt(s);
cfg.task.jumpTakeoffTime_s     = 1.0 * sqrt(s);
cfg.task.reachTarget_m         = reachTgt;
cfg.task.baseballPitchSpeed_mps = ballSpd;
cfg.task.baseballBallStart_m   = [0.15; 8.0; 1.10] * s;
cfg.task.baseballStrikeZone_m  = [0.18; 0.35; 1.05] * s;
cfg.task.dualScenario          = char(opts.dualScenario);
cfg.task.dualBeamMass_kg       = 18.0 * massScaleVal;
cfg.task.dualBeamLength_m      = 2.0 * s;
cfg.task.dualPatientWeakness   = 0.35;
cfg.task.leanAngleDeg          = double(opts.leanAngleDeg);
cfg.task.leanHoldDuration_s    = double(leanHoldVal);

%% 16. Synthesize LQR / PD balance gains
if opts.synthesize
    cfg = humanoid.synthesizeControllers(cfg);
end

end

%% Local helpers & validators
function mustBeValidActuatorMode(val)
    parseActuatorMode(val);
end

function mustBeValidArchMode(val)
    parseArchMode(val);
end

function mustBeValidCpgMode(val)
    parseCpgMode(val);
end

function mustBeValidTaskMode(val)
    parseTaskMode(val);
end

function [num, name] = parseActuatorMode(val)
    names = {'Ideal', 'DC_Motor', 'SEA_Compliant', 'VSA_Compliant', 'Hydraulic', 'Pneumatic_McKibben'};
    if isnumeric(val) && isscalar(val) && ismember(val, 1:6)
        num  = double(val);
        name = names{num};
    elseif (ischar(val) || (isstring(val) && isscalar(val)))
        idx = find(strcmpi(char(val), names), 1);
        if isempty(idx)
            error('humanoid:RobotConfig:InvalidActuatorMode', ...
                'actuatorMode must be Ideal|DC_Motor|SEA_Compliant|VSA_Compliant|Hydraulic|Pneumatic_McKibben or 1..6.');
        end
        num  = idx;
        name = names{idx};
    else
        error('humanoid:RobotConfig:InvalidActuatorMode', ...
            'actuatorMode must be Ideal|DC_Motor|SEA_Compliant|VSA_Compliant|Hydraulic|Pneumatic_McKibben or 1..6.');
    end
end

function [num, name] = parseArchMode(val)
    names = {'CPG_OpenLoop', 'Nested_Balance_CPG', 'RL_Policy', 'Hybrid_RL_Nested'};
    if isnumeric(val) && isscalar(val) && ismember(val, [1, 2, 3, 4])
        num  = double(val);
        name = names{num};
    elseif (ischar(val) || (isstring(val) && isscalar(val)))
        idx = find(strcmpi(char(val), names), 1);
        if isempty(idx)
            error('humanoid:RobotConfig:InvalidArchMode', ...
                'archMode must be CPG_OpenLoop|Nested_Balance_CPG|RL_Policy|Hybrid_RL_Nested or 1|2|3|4.');
        end
        num  = idx;
        name = names{idx};
    else
        error('humanoid:RobotConfig:InvalidArchMode', ...
            'archMode must be CPG_OpenLoop|Nested_Balance_CPG|RL_Policy|Hybrid_RL_Nested or 1|2|3|4.');
    end
end

function [num, name] = parseCpgMode(val)
    names = {'Waypoint', 'AdaptiveOscillator'};
    if isnumeric(val) && isscalar(val) && ismember(val, [1, 2])
        num  = double(val);
        name = names{num};
    elseif (ischar(val) || (isstring(val) && isscalar(val)))
        idx = find(strcmpi(char(val), names), 1);
        if isempty(idx)
            error('humanoid:RobotConfig:InvalidCpgMode', ...
                'cpgMode must be Waypoint|AdaptiveOscillator or 1|2.');
        end
        num  = idx;
        name = names{idx};
    else
        error('humanoid:RobotConfig:InvalidCpgMode', ...
            'cpgMode must be Waypoint|AdaptiveOscillator or 1|2.');
    end
end

function [num, name] = parseTaskMode(val)
    names = {'WalkCycle', 'Jump', 'Reach', 'Baseball', 'DualRobot', 'Leaning'};
    if isnumeric(val) && isscalar(val) && ismember(val, 1:6)
        num  = double(val);
        name = names{num};
    elseif (ischar(val) || (isstring(val) && isscalar(val)))
        idx = find(strcmpi(char(val), names), 1);
        if isempty(idx)
            error('humanoid:RobotConfig:InvalidTaskMode', ...
                'taskMode must be WalkCycle|Jump|Reach|Baseball|DualRobot|Leaning or 1..6.');
        end
        num  = idx;
        name = names{idx};
    else
        error('humanoid:RobotConfig:InvalidTaskMode', ...
            'taskMode must be WalkCycle|Jump|Reach|Baseball|DualRobot|Leaning or 1..6.');
    end
end

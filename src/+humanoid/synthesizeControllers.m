function [cfg, designInfo] = synthesizeControllers(cfg)
%SYNTHESIZECONTROLLERS Synthesize LQR sagittal/lateral & ankle balance gains.
%   [cfg, designInfo] = humanoid.synthesizeControllers(cfg) synthesizes LQR
%   gains on Froude-scaled linearized inverted-pendulum models (sagittal
%   and lateral) using Control System Toolbox (lqr) when licensed, or a
%   pure-MATLAB Hamiltonian Schur/ordschur CARE solver fallback with
%   Newton-Kleinman refinement when Control System Toolbox is unavailable.
%
%   Populates:
%     cfg.control.lqrSagittalGain       (1x4) [K_pitch, K_pitchDot, K_y, K_vy]
%     cfg.control.lqrLateralGain        (1x4) [K_roll,  K_rollDot,  K_x, K_vx]
%     cfg.control.lqrYawGain            (1x2) [K_yaw,   K_yawDot]
%     cfg.control.anklePitchGain        (1x2) [Kp_anklePitch, Kd_anklePitch]
%     cfg.control.ankleRollGain         (1x2) [Kp_ankleRoll,  Kd_ankleRoll]
%     cfg.control.lipmNaturalFreq       (1x1) sqrt(g / zc) (rad/s)
%     cfg.control.capturePointTimeConst (1x1) sqrt(zc / g) (s)
%     cfg.control.capturePointGain      (1x2) [1, sqrt(zc / g)]
%     cfg.control.brakingGain           (1x2) [|K_sag(4)|, |K_lat(4)|]
%     cfg.control.upperBody             (struct) waist/arm impedance & angular-momentum gains
%     cfg.control.vsa                   (struct) VSA stiffness modulation parameters
%     cfg.control.adaptiveCpg           (struct) adaptive Hopf oscillator parameters
%     cfg.control.hydraulic             (struct) hydraulic pressure/impedance gains
%     cfg.control.pneumatic             (struct) pneumatic McKibben impedance/coactivation gains
%     cfg.control.ankleYaw              (struct) ankle yaw compliance/tracking gains
%     cfg.control.toe                   (struct) toe pitch compliance/push-off gains
%     cfg.control.turnRate              (struct) yaw turn-rate tracking & lean gains
%     cfg.control.slope                 (struct) terrain slope pitch compensation gains
%
%   The linearized models use physical mass/COM/inertia properties from
%   cfg.sizing so closed-loop poles and gains follow Froude dynamic
%   similarity across robot scales.

arguments
    cfg (1,1) struct
end

s  = cfg.sizing.scale;
M  = cfg.sizing.nominalMass_kg;
zc = cfg.sizing.nominalComHeight_m;
g  = 9.81;

% Torso/upper-body effective inverted-pendulum parameters (Froude-consistent)
mt     = 0.65 * M;
lt     = 0.35 * zc;
Ipitch = 0.25 * M * zc^2;
Iroll  = 0.20 * M * zc^2;
bpitch = 1.5 * s^4.5;
broll  = 1.5 * s^4.5;
bcom   = 0.5 * s^2.5;

%% 1. Sagittal 4-state LIPM + torso pitch LQR: x = [pitch; pitchDot; yErr; vyErr]
A_sag = [ ...
    0,               1,             0,  0; ...
    mt*g*lt/Ipitch, -bpitch/Ipitch, 0,  0; ...
    0,               0,             0,  1; ...
    g,               0,             0, -bcom/M];
B_sag = [0; 1/Ipitch; 0; -1/(M*zc)];

% Scale-invariant Q and R so gains follow Froude scaling automatically
Q_sag = diag([180.0, 12.0 * s, 25.0 / (s^2), 18.0 / s]);
R_sag = 0.015 / (s^8);

[K_sag, ~, poles_sag, solverUsed] = solveLqrWithFallback(A_sag, B_sag, Q_sag, R_sag);

%% 2. Lateral 4-state LIPM + torso roll LQR: x = [roll; rollDot; xLat; vxLat]
A_lat = [ ...
    0,             1,           0,  0; ...
    mt*g*lt/Iroll, -broll/Iroll, 0,  0; ...
    0,             0,           0,  1; ...
    -g,            0,           0, -bcom/M];
B_lat = [0; 1/Iroll; 0; 1/(M*zc)];

Q_lat = diag([160.0, 10.0 * s, 30.0 / (s^2), 15.0 / s]);
R_lat = 0.020 / (s^8);

[K_lat, ~, poles_lat] = solveLqrWithFallback(A_lat, B_lat, Q_lat, R_lat);

%% 3. Ankle pitch & ankle roll 2-state LIPM LQR: x = [theta; thetaDot]
Iap = M * zc^2;
ba  = max(cfg.controller.ankleDamping, 0.5 * s^4.5);
A_ap = [0, 1; g/zc, -ba/Iap];
B_ap = [0; 1/Iap];
Q_ap = diag([200.0, 6.0 * s]);
R_ap = 0.008 / (s^8);
[K_ap, ~, poles_ap] = solveLqrWithFallback(A_ap, B_ap, Q_ap, R_ap);

Iar = 0.85 * M * zc^2;
bar = max(cfg.controller.ankleRollDamping, 0.5 * s^4.5);
A_ar = [0, 1; g/zc, -bar/Iar];
B_ar = [0; 1/Iar];
Q_ar = diag([150.0, 4.5 * s]);
R_ar = 0.010 / (s^8);
[K_ar, ~, poles_ar] = solveLqrWithFallback(A_ar, B_ar, Q_ar, R_ar);

%% 4. Yaw 2-state rotational LQR: x = [yaw; yawDot]
Iyaw  = 0.12 * M * zc^2;
byaw  = 1.2 * s^4.5;
A_yaw = [0, 1; 0, -byaw/Iyaw];
B_yaw = [0; 1/Iyaw];
Q_yaw = diag([90.0, 6.0 * s]);
R_yaw = 0.015 / (s^8);
[K_yaw, ~, poles_yaw] = solveLqrWithFallback(A_yaw, B_yaw, Q_yaw, R_yaw);

%% 5. LIPM capture-point, upper-body impedance, VSA & adaptive CPG params
omega0  = sqrt(g / zc);
tauLipm = 1.0 / omega0;

rtScale = sqrt(s);
omegaNom = 2.0 * pi / max(cfg.control.gaitPeriod, 0.2);

% Optional ankle yaw and toe LQR / PD gains when enabled
hasAnkleYaw = isfield(cfg, 'dofs') && isfield(cfg.dofs, 'enableAnkleYaw') && cfg.dofs.enableAnkleYaw > 0.5;
hasToe      = isfield(cfg, 'dofs') && isfield(cfg.dofs, 'enableToe') && cfg.dofs.enableToe > 0.5;

upperBody = struct( ...
    'waistPitchGain',    double([cfg.controller.waistPitchStiffness, cfg.controller.waistPitchDamping]), ...
    'waistYawGain',      double([cfg.controller.waistYawStiffness,   cfg.controller.waistYawDamping]), ...
    'shoulderPitchGain', double([cfg.controller.shoulderStiffness,   cfg.controller.shoulderDamping]), ...
    'shoulderRollGain',  double([cfg.controller.shoulderStiffness,   cfg.controller.shoulderDamping]), ...
    'elbowPitchGain',    double([cfg.controller.elbowStiffness,      cfg.controller.elbowDamping]), ...
    'angMomPitchGain',   double([0.55, 0.18 * rtScale]), ...
    'angMomRollGain',    double([0.65, 0.22 * rtScale]), ...
    'angMomYawGain',     double([0.50, 0.15 * rtScale]));

vsa = struct( ...
    'kComErrGain',        double(2.5 / max(s, 1e-3)), ...
    'kVelErrGain',        double(1.2 / rtScale), ...
    'kImpactGain',        double(1.5), ...
    'dampingRatioTarget', double(0.25), ...
    'kMin',               double(cfg.actuator.vsaStiffnessMin), ...
    'kMax',               double(cfg.actuator.vsaStiffnessMax), ...
    'kNom',               double(cfg.actuator.vsaStiffnessNom), ...
    'dMin',               double(cfg.actuator.vsaDampingMin), ...
    'dMax',               double(cfg.actuator.vsaDampingMax));

adaptiveCpg = struct( ...
    'omegaNom',           double(omegaNom), ...
    'mu',                 double(8.0 / rtScale), ...
    'gamma',              double(3.5), ...
    'touchdownResetGain', double(0.45), ...
    'maxResetStepRad',    double(0.35), ...
    'pushModGain',        double(0.30), ...
    'phaseLockGain',      double(1.25 / rtScale), ...
    'freqAdaptGain',      double(0.35), ...
    'ampNominal',         double(1.0), ...
    'freqMin',            double(0.75 * omegaNom), ...
    'freqMax',            double(1.30 * omegaNom));

% Hydraulic & pneumatic McKibben impedance parameters (Froude-consistent)
hydArea = 3.0e-4 * s^2;
hydArm  = 0.025 * s;
hydPmax = 2.1e7 * s;
hydTau  = 0.012 * sqrt(s);
if isfield(cfg, 'actuator')
    if isfield(cfg.actuator, 'hydraulic') && isstruct(cfg.actuator.hydraulic)
        hyd = cfg.actuator.hydraulic;
        if isfield(hyd, 'pistonArea_m2'),     hydArea = hyd.pistonArea_m2;     end
        if isfield(hyd, 'momentArm_m'),       hydArm  = hyd.momentArm_m;       end
        if isfield(hyd, 'supplyPressure_Pa'), hydPmax = hyd.supplyPressure_Pa; end
        if isfield(hyd, 'tauValve_s'),        hydTau  = hyd.tauValve_s;        end
    else
        if isfield(cfg.actuator, 'hydPistonArea_m2'),  hydArea = cfg.actuator.hydPistonArea_m2;  end
        if isfield(cfg.actuator, 'hydMomentArm_m'),    hydArm  = cfg.actuator.hydMomentArm_m;    end
        if isfield(cfg.actuator, 'hydMaxPressure_Pa'), hydPmax = cfg.actuator.hydMaxPressure_Pa; end
        if isfield(cfg.actuator, 'hydValveTau_s'),     hydTau  = cfg.actuator.hydValveTau_s;     end
    end
end
hydraulic = struct( ...
    'impedanceStiffness',  double(110.0 * s^4), ...
    'impedanceDamping',    double(3.2 * s^4.5), ...
    'pressureKp',          double(2.5), ...
    'pressureLeadTau_s',   double(0.0), ...
    'flowFeedforwardGain', double(1.0), ...
    'sagBalBoost',         double(1.05), ...
    'rollBalBoost',        double(1.25), ...
    'rollRateBoost',       double(1.15), ...
    'valveBandwidth_rad',  double(1.0 / max(hydTau, 1e-4)), ...
    'maxForce_N',          double(hydPmax * hydArea), ...
    'maxTorque_Nm',        double(hydPmax * hydArea * hydArm));

pneuK   = 4200.0 * s^3;
pneuArm = 0.035 * s;
pneuD   = 3.0 * s^4.5;
pneuTau = 0.045 * sqrt(s);
if isfield(cfg, 'actuator')
    if isfield(cfg.actuator, 'pneumatic') && isstruct(cfg.actuator.pneumatic)
        pn = cfg.actuator.pneumatic;
        if isfield(pn, 'maxForce_N'),         pneuK   = pn.maxForce_N;         end
        if isfield(pn, 'momentArm_m'),        pneuArm = pn.momentArm_m;        end
        if isfield(pn, 'passiveDamping_Nms'), pneuD   = pn.passiveDamping_Nms; end
        if isfield(pn, 'tauPressure_s'),      pneuTau = pn.tauPressure_s;      end
    else
        if isfield(cfg.actuator, 'pneuK_N'),         pneuK   = cfg.actuator.pneuK_N;         end
        if isfield(cfg.actuator, 'pneuMomentArm_m'), pneuArm = cfg.actuator.pneuMomentArm_m; end
        if isfield(cfg.actuator, 'pneuDamping_Nms'), pneuD   = cfg.actuator.pneuDamping_Nms; end
        if isfield(cfg.actuator, 'pneuTau_s'),       pneuTau = cfg.actuator.pneuTau_s;       end
    end
end
pneumatic = struct( ...
    'impedanceStiffness',    double(65.0 * s^4), ...
    'impedanceDamping',      double(max(pneuD, 2.2 * s^4.5)), ...
    'coactivationBase',      double(0.16), ...
    'coactivationGain',      double(0.45), ...
    'pressureKp',            double(1.8), ...
    'pressureLeadTau_s',     double(0.35 * pneuTau), ...
    'geomCompGain',          double(1.0), ...
    'sagBalBoost',           double(1.05), ...
    'rollBalBoost',          double(1.35), ...
    'rollRateBoost',         double(1.15), ...
    'pressureBandwidth_rad', double(1.0 / max(pneuTau, 1e-4)), ...
    'maxTorque_Nm',          double(pneuK * pneuArm));

% Ankle yaw & compliant toe pitch gains (LQR synthesized when enabled)
kAnkYaw = 55.0 * s^4;
dAnkYaw = 1.2 * s^4.5;
if isfield(cfg, 'controller')
    if isfield(cfg.controller, 'ankleYawStiffness'), kAnkYaw = cfg.controller.ankleYawStiffness; end
    if isfield(cfg.controller, 'ankleYawDamping'),   dAnkYaw = cfg.controller.ankleYawDamping;   end
end
if hasAnkleYaw
    A_ay = [0, 1; 0, -dAnkYaw/max(0.08*M*zc^2, 1e-6)];
    B_ay = [0; 1/max(0.08*M*zc^2, 1e-6)];
    [K_ay, ~, poles_ay] = solveLqrWithFallback(A_ay, B_ay, diag([60.0, 3.5*s]), 0.015/(s^8));
else
    K_ay = [kAnkYaw, dAnkYaw];
    poles_ay = [];
end
ankleYaw = struct( ...
    'stiffness',    double(kAnkYaw), ...
    'damping',      double(dAnkYaw), ...
    'gain',         double(reshape(K_ay, 1, 2)), ...
    'trackingGain', double(0.65));

kToe = 18.0 * s^4;
dToe = 0.6 * s^4.5;
if isfield(cfg, 'controller')
    if isfield(cfg.controller, 'toeStiffness'), kToe = cfg.controller.toeStiffness; end
    if isfield(cfg.controller, 'toeDamping'),   dToe = cfg.controller.toeDamping;   end
end
if hasToe
    I_toe = max(0.04 * M * zc^2, 1e-6);
    A_toe = [0, 1; -kToe/I_toe, -dToe/I_toe];
    B_toe = [0; 1/I_toe];
    [K_toeLqr, ~, poles_toe] = solveLqrWithFallback(A_toe, B_toe, diag([30.0, 1.5*s]), 0.02/(s^8));
else
    K_toeLqr = [kToe, dToe];
    poles_toe = [];
end
toe = struct( ...
    'stiffness',         double(kToe), ...
    'damping',           double(dToe), ...
    'gain',              double([kToe, dToe]), ...
    'lqrGain',           double(reshape(K_toeLqr, 1, 2)), ...
    'pushOffGain',       double(25.0 * s^4), ...
    'pushOffAngleRad',   double(deg2rad(22.0)), ...
    'rolloverStiffness', double(22.0 * s^4));

% Steering turn-rate tracking & terrain slope compensation
nomSpd = 0.95 * rtScale;
if isfield(cfg, 'task') && isfield(cfg.task, 'nominalSpeed')
    nomSpd = cfg.task.nominalSpeed;
end
turnRate = struct( ...
    'yawGain',             double(reshape(K_yaw, 1, 2)), ...
    'headingKp',           double(K_yaw(1)), ...
    'rateKp',              double(K_yaw(2)), ...
    'hipYawFeedforward',   double(0.35 * rtScale), ...
    'ankleYawFeedforward', double(0.20 * rtScale), ...
    'latLeanFeedforward',  double(nomSpd / g));

slopeDeg = 0.0;
if isfield(cfg, 'terrain') && isfield(cfg.terrain, 'terrainSlopeDeg')
    slopeDeg = cfg.terrain.terrainSlopeDeg;
elseif isfield(cfg, 'task') && isfield(cfg.task, 'terrainSlopeDeg')
    slopeDeg = cfg.task.terrainSlopeDeg;
end
slope = struct( ...
    'slopeRad',               double(deg2rad(slopeDeg)), ...
    'pitchCompGain',          double(0.85), ...
    'anklePitchCompGain',     double(1.00), ...
    'hipPitchCompGain',       double(0.45), ...
    'speedSlopeScale',        double(0.25), ...
    'gravityFeedforwardGain', double(M * g * zc));

%% Populate cfg.control
cfg.control.lqrSagittalGain       = double(reshape(K_sag, 1, 4));
cfg.control.lqrLateralGain        = double(reshape(K_lat, 1, 4));
cfg.control.lqrYawGain            = double(reshape(K_yaw, 1, 2));
cfg.control.anklePitchGain        = double(reshape(K_ap,  1, 2));
cfg.control.ankleRollGain         = double(reshape(K_ar,  1, 2));
cfg.control.lipmNaturalFreq       = double(omega0);
cfg.control.capturePointTimeConst = double(tauLipm);
cfg.control.capturePointGain      = double([1.0, tauLipm]);
cfg.control.brakingGain           = double([abs(K_sag(4)), abs(K_lat(4))]);
cfg.control.upperBody             = upperBody;
cfg.control.vsa                   = vsa;
cfg.control.adaptiveCpg           = adaptiveCpg;
cfg.control.hydraulic             = hydraulic;
cfg.control.pneumatic             = pneumatic;
cfg.control.ankleYaw              = ankleYaw;
cfg.control.toe                   = toe;
cfg.control.turnRate              = turnRate;
cfg.control.slope                 = slope;

if nargout > 1
    designInfo = struct( ...
        'solverUsed', solverUsed, ...
        'A_sag', A_sag, 'B_sag', B_sag, 'Q_sag', Q_sag, 'R_sag', R_sag, 'poles_sag', poles_sag, ...
        'A_lat', A_lat, 'B_lat', B_lat, 'Q_lat', Q_lat, 'R_lat', R_lat, 'poles_lat', poles_lat, ...
        'A_ap',  A_ap,  'B_ap',  B_ap,  'Q_ap',  Q_ap,  'R_ap',  R_ap,  'poles_ap',  poles_ap, ...
        'A_ar',  A_ar,  'B_ar',  B_ar,  'Q_ar',  Q_ar,  'R_ar',  R_ar,  'poles_ar',  poles_ar, ...
        'A_yaw', A_yaw, 'B_yaw', B_yaw, 'Q_yaw', Q_yaw, 'R_yaw', R_yaw, 'poles_yaw', poles_yaw, ...
        'poles_ankYaw', poles_ay, 'poles_toe', poles_toe, ...
        'lipmNaturalFreq', omega0, 'capturePointTimeConst', tauLipm);
end

end

%% Local helpers
function [K, P, poles, solverTag] = solveLqrWithFallback(A, B, Q, R)
    if license('test', 'Control_Toolbox') && exist('lqr', 'file') == 2 && exist('ss', 'file') == 2
        try
            n = size(A, 1);
            [K, P, poles] = lqr(ss(A, B, eye(n), 0), Q, R);
            solverTag = "lqr";
            return;
        catch
            % Fall back to pure-MATLAB CARE solver if license checkout fails at runtime
        end
    end
    [K, P, poles] = solveCareSchur(A, B, Q, R);
    solverTag = "care_schur";
end

function [K, P, poles] = solveCareSchur(A, B, Q, R)
    %SOLVECARESCHUR Solve continuous-time ARE via balanced Hamiltonian Schur/ordschur.
    n = size(A, 1);
    Qs = 0.5 * (Q + Q');
    Rs = 0.5 * (R + R');
    G  = B * (Rs \ B');
    G  = 0.5 * (G + G');

    H = [A, -G; -Qs, -A'];
    [Tb, Hb] = balance(H, 'noperm');
    [U, T] = schur(Hb, 'real');
    [U, T] = ordschur(U, T, 'lhp');

    lhpEigs = eig(T(1:n, 1:n));
    if any(real(lhpEigs) >= 0)
        error('humanoid:synthesizeControllers:CAREFailed', ...
            'Hamiltonian matrix does not have n strictly stable eigenvalues.');
    end

    V = Tb * U(:, 1:n);
    V1 = V(1:n, :);
    V2 = V(n+1:2*n, :);
    P = V2 / V1;
    P = 0.5 * (P + P');

    % Newton-Kleinman polish for machine-precision CARE residual across scales
    if n <= 12
        qScale = max(1.0, norm(Qs, 'fro'));
        In = eye(n);
        for iter = 1:3
            Res = A' * P + P * A - P * G * P + Qs;
            if norm(Res, 'fro') <= 1e-13 * qScale
                break;
            end
            Acl = A - G * P;
            Mlyap = kron(In, Acl') + kron(Acl', In);
            dP = reshape(Mlyap \ (-Res(:)), n, n);
            P = P + 0.5 * (dP + dP');
        end
    end

    K = Rs \ (B' * P);
    poles = eig(A - B * K);
    if any(real(poles) >= 0)
        error('humanoid:synthesizeControllers:UnstableClosedLoop', ...
            'Synthesized CARE gain did not stabilize (A - B*K).');
    end
end

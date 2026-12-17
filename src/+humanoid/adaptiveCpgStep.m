function [uCpg, cpgState, cpgInfo] = adaptiveCpgStep(cpgState, dt, contact, torsoMeas, cfg, opts)
%ADAPTIVECPGSTEP Phase-coupled adaptive Hopf/Matsuoka CPG oscillator bank.
%   [uCpg, cpgState, cpgInfo] = humanoid.adaptiveCpgStep(cpgState, dt, contact, torsoMeas, cfg, opts)
%   advances a two-leg phase-coupled adaptive Hopf oscillator bank combined
%   with mutual-inhibition Matsuoka half-center neurons, sensory phase
%   resetting at foot touchdown, and push-disturbance modulation.
%
%   Inputs:
%     cpgState  - Oscillator state struct (pass [] to auto-initialize)
%     dt        - Discrete integration step in seconds (default 0.025)
%     contact   - 2-element [cR, cL] foot contact flags (default [1; 0])
%     torsoMeas - Torso state vector [qx; qy; qz; wx; wy; wz; xLat; dz; vx; vy; vz]
%     cfg       - humanoid.RobotConfig struct (optional; defaults used if empty)
%
%   Name-Value Options:
%     speedScale       - Normalized gait speed multiplier in [0, 2] (default 1.0)
%     crouchFrac       - Normalized crouch blend in [0, 1] (default 0.0)
%     pushForce        - Optional [Fx; Fy] external disturbance in N (default [0; 0])
%     phaseResetGain   - Touchdown sensory phase reset gain in [0, 1] (default 0.65)
%     freqAdaptGain    - Adaptive Hopf frequency learning rate (default 0.35)
%     couplingStrength - Anti-phase Hopf coupling gain (default 4.0)
%
%   Outputs:
%     uCpg     - 6x1 normalized sagittal pitch commands in [-1, 1]:
%                [R_HipP; R_Knee; R_AnkleP; L_HipP; L_Knee; L_AnkleP]
%     cpgState - Updated oscillator state struct for next step
%     cpgInfo  - Diagnostic struct (phases, frequencies, reset flags,
%                Matsuoka output, push modulation, hip yaw & roll references)

arguments
    cpgState = []
    dt (1,1) double {mustBePositive} = 0.025
    contact double = [1.0; 0.0]
    torsoMeas double = zeros(11, 1)
    cfg struct = struct()
    opts.speedScale (1,1) double {mustBeNonnegative} = 1.0
    opts.crouchFrac (1,1) double {mustBeNonnegative, mustBeLessThanOrEqual(opts.crouchFrac, 1)} = 0.0
    opts.pushForce double = [0.0; 0.0]
    opts.phaseResetGain (1,1) double {mustBeNonnegative, mustBeLessThanOrEqual(opts.phaseResetGain, 1)} = 0.65
    opts.freqAdaptGain (1,1) double {mustBeNonnegative} = 0.35
    opts.couplingStrength (1,1) double {mustBeNonnegative} = 4.0
end

%% 1. Extract configuration & sanitize inputs
[scale, gaitPeriod, wp, cpgParams] = extractCfgParams(cfg, opts);
omegaNom      = 2.0 * pi / max(gaitPeriod, 0.2);
resetGain     = cpgParams.resetGain;
maxResetStep  = cpgParams.maxResetStepRad;
freqGain      = cpgParams.freqGain;
coupleK       = cpgParams.coupleK;
muGain        = cpgParams.mu;
pushModGain   = cpgParams.pushModGain;
phaseLockGain = cpgParams.phaseLockGain;
freqMin       = cpgParams.freqMin;
freqMax       = cpgParams.freqMax;
ampNom        = cpgParams.ampNominal;

cVec = double(contact(:));
if numel(cVec) < 2
    cVec = [1.0; 0.0];
end
cR = double(cVec(1) > 0.5);
cL = double(cVec(2) > 0.5);

tVec = zeros(11, 1);
tmIn = double(torsoMeas(:));
nCopy = min(11, numel(tmIn));
tVec(1:nCopy) = tmIn(1:nCopy);

qx   = tVec(1);
qy   = tVec(2);
wx   = tVec(4);
wy   = tVec(5);
vx   = tVec(9);
vy   = tVec(10);

pf = double(opts.pushForce(:));
if numel(pf) < 2
    pf = [0.0; 0.0];
end
pushMagN = hypot(pf(1), pf(2));

%% 2. Initialize CPG state if empty or incomplete
if isempty(cpgState) || ~isstruct(cpgState) || ~isfield(cpgState, 'phi')
    cpgState = struct( ...
        'phi',           [0.0; pi], ...
        'r',             [1.0; 1.0], ...
        'omega',         [omegaNom; omegaNom], ...
        'matsuokaX',     zeros(8, 1), ...
        'prevContact',   [cR; cL], ...
        'pushMod',       [0.0; 0.0], ...
        'stepPeriodEst', gaitPeriod, ...
        'lastTdTime',    [0.0; -0.5 * gaitPeriod], ...
        't',             0.0);
end

%% 3. Push-disturbance & balance sensory reflex estimation
rtScale = sqrt(scale);
nomSpeed = 0.95 * rtScale * opts.speedScale;
if isfield(cfg, 'task') && isfield(cfg.task, 'nominalSpeed')
    nomSpeed = cfg.task.nominalSpeed * opts.speedScale;
end

% Dimensionless disturbance intensity from attitude/velocity errors & push force
sagErr = (qx - deg2rad(-3.0)) + 0.12 * wx * rtScale + 0.18 * (vy - nomSpeed) / max(rtScale, 0.1);
latErr = qy + 0.12 * wy * rtScale + 0.35 * vx / max(rtScale, 0.1);
pushNorm = pushMagN / max(70.0 * 9.81 * (scale^3) * 0.25, 1.0);
distIntensity = min(1.5, hypot(sagErr, latErr) * 1.5 + pushNorm);

% Smooth leaky integrator for push modulation (fast attack, slower decay)
tauPush = max(0.25 * rtScale, dt);
alphaPush = 1.0 - exp(-dt / tauPush);
targetMod = [max(-0.35, min(0.35, 1.5 * pushModGain * sagErr)); ...
             max(-0.35, min(0.35, 1.5 * pushModGain * latErr))];
cpgState.pushMod = (1.0 - alphaPush) * cpgState.pushMod + alphaPush * targetMod;

%% 4. Sub-stepped Hopf oscillator + Matsuoka neural dynamics
nSub = max(1, ceil(dt / 0.005));
h = dt / nSub;

phi = double(cpgState.phi(:));
r   = double(cpgState.r(:));
omg = double(cpgState.omega(:));
mX  = double(cpgState.matsuokaX(:));

% Target Hopf amplitude modulated by speed and disturbance intensity
muTarget = max(0.05, min(1.25, ampNom * opts.speedScale * (1.0 - 0.8 * opts.crouchFrac) + 0.22 * distIntensity));
alphaR = muGain;

% Sensory forcing for adaptive frequency Hopf oscillator (Righetti-style)
F_sens = 0.65 * sagErr + 0.45 * (cR - cL) * 0.35;
freqBoost = 1.0 + 0.28 * min(1.0, distIntensity);
omegaTarget = max(freqMin, min(freqMax, omegaNom * freqBoost));
lambdaF = phaseLockGain;

% Matsuoka half-center parameters (normalized to gait period)
tauU = max(0.05, 0.11 * gaitPeriod);
tauV = max(0.10, 0.26 * gaitPeriod);
betaM = 2.5;
gammaM = 2.5;
cTonic = 1.0;

for sIdx = 1:nSub
    % Coupled Hopf oscillator bank (anti-phase psi_12 = pi)
    dr1 = alphaR * (muTarget^2 - r(1)^2) * r(1);
    dr2 = alphaR * (muTarget^2 - r(2)^2) * r(2);

    dphi1 = omg(1) + coupleK * sin(phi(2) - phi(1) - pi);
    dphi2 = omg(2) + coupleK * sin(phi(1) - phi(2) + pi);

    % Adaptive frequency update with restoring anchor toward omegaTarget
    domg1 = -freqGain * F_sens * sin(phi(1)) - lambdaF * (omg(1) - omegaTarget);
    domg2 = -freqGain * F_sens * sin(phi(2)) - lambdaF * (omg(2) - omegaTarget);

    r(1)   = max(0.02, min(1.5, r(1) + h * dr1));
    r(2)   = max(0.02, min(1.5, r(2) + h * dr2));
    phi(1) = phi(1) + h * dphi1;
    phi(2) = phi(2) + h * dphi2;
    omg(1) = max(freqMin, min(freqMax, omg(1) + h * domg1));
    omg(2) = max(freqMin, min(freqMax, omg(2) + h * domg2));

    % Matsuoka half-center shaping per leg: [u1, v1, u2, v2] for R (1:4) and L (5:8)
    for leg = 1:2
        idx = (leg - 1) * 4 + (1:4);
        u1 = mX(idx(1)); v1 = mX(idx(2));
        u2 = mX(idx(3)); v2 = mX(idx(4));
        y1 = max(0.0, u1);
        y2 = max(0.0, u2);
        fDrive = 0.85 * r(leg) * cos(phi(leg));

        du1 = (-u1 - betaM * v1 - gammaM * y2 + cTonic + fDrive) / tauU;
        dv1 = (-v1 + y1) / tauV;
        du2 = (-u2 - betaM * v2 - gammaM * y1 + cTonic - fDrive) / tauU;
        dv2 = (-v2 + y2) / tauV;

        mX(idx) = mX(idx) + h * [du1; dv1; du2; dv2];
    end
end

%% 5. Sensory phase-resetting on foot touchdown (rising contact edge)
tNext = cpgState.t + dt;
tdR = (cR > 0.5) && (cpgState.prevContact(1) < 0.5);
tdL = (cL > 0.5) && (cpgState.prevContact(2) < 0.5);
resetTriggered = false;

if tNext > 0.12 * gaitPeriod && opts.speedScale > 0.15
    if tdR && ~tdL
        % Right heel-strike corresponds to phi_R = 0
        eR = atan2(sin(0.0 - phi(1)), cos(0.0 - phi(1)));
        stepR = max(-maxResetStep, min(maxResetStep, resetGain * eR));
        eL_anti = atan2(sin(pi - phi(2)), cos(pi - phi(2)));
        stepL = max(-0.5 * maxResetStep, min(0.5 * maxResetStep, 0.25 * resetGain * eL_anti));
        phi(1) = phi(1) + stepR;
        phi(2) = phi(2) + stepL;
        dtStep = tNext - cpgState.lastTdTime(1);
        if dtStep > 0.45 * gaitPeriod && dtStep < 1.8 * gaitPeriod
            cpgState.stepPeriodEst = 0.7 * cpgState.stepPeriodEst + 0.3 * dtStep;
        end
        cpgState.lastTdTime(1) = tNext;
        resetTriggered = true;
    elseif tdL && ~tdR
        % Left heel-strike corresponds to phi_L = 0 in left-leg local phase (phi_R = pi)
        eL = atan2(sin(0.0 - phi(2)), cos(0.0 - phi(2)));
        stepL = max(-maxResetStep, min(maxResetStep, resetGain * eL));
        eR_anti = atan2(sin(pi - phi(1)), cos(pi - phi(1)));
        stepR = max(-0.5 * maxResetStep, min(0.5 * maxResetStep, 0.25 * resetGain * eR_anti));
        phi(2) = phi(2) + stepL;
        phi(1) = phi(1) + stepR;
        dtStep = tNext - cpgState.lastTdTime(2);
        if dtStep > 0.45 * gaitPeriod && dtStep < 1.8 * gaitPeriod
            cpgState.stepPeriodEst = 0.7 * cpgState.stepPeriodEst + 0.3 * dtStep;
        end
        cpgState.lastTdTime(2) = tNext;
        resetTriggered = true;
    end
end

phi = mod(phi, 2.0 * pi);

%% 6. Map oscillator phase + Matsuoka shaping to joint commands
uR_wp = evalPeriodicWaypoints(wp, phi(1));
uL_wp = evalPeriodicWaypoints(wp, phi(2));

% Matsuoka flexor-extensor rhythmic output (bounded smooth modulation)
mOutR = tanh(0.6 * (max(0.0, mX(1)) - max(0.0, mX(3))));
mOutL = tanh(0.6 * (max(0.0, mX(5)) - max(0.0, mX(7))));

% Blend amplitude & Matsuoka smoothness with standing & crouching poses
uStand  = [0.0; -0.4117647; -0.5; 0.0; -0.4117647; -0.5];
uCrouch = [-0.45; 0.75; -0.35; -0.45; 0.75; -0.35] * opts.crouchFrac;
spEff   = min(1.0, max(0.0, opts.speedScale * (1.0 - opts.crouchFrac)));

% Smooth startup ramp on left leg for first half-cycle matching reference gait
if tNext < 0.5 * gaitPeriod
    lBlend = min(1.0, max(0.0, tNext / (0.5 * gaitPeriod)));
    uL_wp = lBlend * uL_wp + (1.0 - lBlend) * uStand(4:6);
end

uR_osc = 0.88 * uR_wp + 0.12 * [mOutR; -0.5 * mOutR; 0.3 * mOutR];
uL_osc = 0.88 * uL_wp + 0.12 * [mOutL; -0.5 * mOutL; 0.3 * mOutL];

% Push reflex bias: counter-pitch hip/ankle adjustment + lateral push reflex
latMag = abs(cpgState.pushMod(2));
pushReflexR = [ 0.30 * cpgState.pushMod(1) - 0.08 * latMag; ...
               -0.15 * abs(cpgState.pushMod(1)) + 0.10 * latMag; ...
               -0.25 * cpgState.pushMod(1) - 0.06 * latMag];
pushReflexL = [ 0.30 * cpgState.pushMod(1) - 0.08 * latMag; ...
               -0.15 * abs(cpgState.pushMod(1)) + 0.10 * latMag; ...
               -0.25 * cpgState.pushMod(1) - 0.06 * latMag];

% Lateral hip/ankle roll bias driven by cpgState.pushMod(2) and rhythmic weight shift
rollRhythm = 0.06 * spEff * (r(1) * sin(phi(1)) - r(2) * sin(phi(2)));
rollReflex = max(-0.25, min(0.25, -0.45 * cpgState.pushMod(2)));
hipRollRef  = [rollReflex + rollRhythm; rollReflex - rollRhythm];
ankRollRef  = [-0.75 * rollReflex - 0.5 * rollRhythm; -0.75 * rollReflex + 0.5 * rollRhythm];

uR = spEff * (r(1) * uR_osc + (1.0 - r(1)) * uStand(1:3)) + (1.0 - spEff) * uStand(1:3) + pushReflexR;
uL = spEff * (r(2) * uL_osc + (1.0 - r(2)) * uStand(4:6)) + (1.0 - spEff) * uStand(4:6) + pushReflexL;
uCpg = max(-1.0, min(1.0, [uR; uL] + uCrouch));

%% 7. Update state & build diagnostics
cpgState.phi         = phi;
cpgState.r           = r;
cpgState.omega       = omg;
cpgState.matsuokaX   = mX;
cpgState.prevContact = [cR; cL];
cpgState.t           = tNext;

if nargout > 2
    cpgInfo = struct( ...
        'phaseR',         phi(1), ...
        'phaseL',         phi(2), ...
        'ampR',           r(1), ...
        'ampL',           r(2), ...
        'freqHz',         mean(omg) / (2.0 * pi), ...
        'stepPeriodEst',  cpgState.stepPeriodEst, ...
        'resetTriggered', resetTriggered, ...
        'distIntensity',  distIntensity, ...
        'pushModulation', cpgState.pushMod, ...
        'matsuokaOut',    [mOutR; mOutL], ...
        'hipYawMod',      0.18 * spEff * (r(1) * sin(phi(1)) - r(2) * sin(phi(2))), ...
        'hipRollMod',     hipRollRef, ...
        'ankleRollMod',   ankRollRef, ...
        'rollMod4',       [hipRollRef(1); ankRollRef(1); hipRollRef(2); ankRollRef(2)]);
end

end

%% Local helpers
function [scale, gaitPeriod, wp, cpgParams] = extractCfgParams(cfg, opts)
    scale = 1.0;
    if isfield(cfg, 'sizing') && isfield(cfg.sizing, 'scale')
        scale = max(cfg.sizing.scale, 1e-3);
    end
    rtScale = sqrt(scale);

    gaitPeriod = 1.3537 * rtScale;
    if isfield(cfg, 'control') && isfield(cfg.control, 'gaitPeriod')
        gaitPeriod = cfg.control.gaitPeriod;
    end
    omegaNom = 2.0 * pi / max(gaitPeriod, 0.2);

    if isfield(cfg, 'control') && isfield(cfg.control, 'waypoints') && isfield(cfg.control.waypoints, 'value')
        wp = double(cfg.control.waypoints.value);
    else
        xDefault = [ 0.9182,  0.9441,  0.6705, -0.2348, ...
                    -0.2725, -1.0000, -0.9120,  0.5830, ...
                    -0.1476,  0.5914, -0.5010, -0.7179];
        wp = reshape(xDefault, 4, 3).';
    end

    cpgParams = struct( ...
        'resetGain',       opts.phaseResetGain, ...
        'maxResetStepRad', 0.35, ...
        'freqGain',        opts.freqAdaptGain, ...
        'coupleK',         opts.couplingStrength, ...
        'mu',              8.0 / max(rtScale, 0.2), ...
        'pushModGain',     0.30, ...
        'phaseLockGain',   1.25 / max(rtScale, 0.2), ...
        'freqMin',         0.75 * omegaNom, ...
        'freqMax',         1.30 * omegaNom, ...
        'ampNominal',      1.0);

    if isfield(cfg, 'control') && isfield(cfg.control, 'adaptiveCpg')
        cpgCfg = cfg.control.adaptiveCpg;
        if isfield(cpgCfg, 'touchdownResetGain'), cpgParams.resetGain       = cpgCfg.touchdownResetGain; end
        if isfield(cpgCfg, 'maxResetStepRad'),    cpgParams.maxResetStepRad = cpgCfg.maxResetStepRad;    end
        if isfield(cpgCfg, 'gamma'),              cpgParams.coupleK         = cpgCfg.gamma;              end
        if isfield(cpgCfg, 'mu'),                 cpgParams.mu              = cpgCfg.mu;                 end
        if isfield(cpgCfg, 'pushModGain'),        cpgParams.pushModGain     = cpgCfg.pushModGain;        end
        if isfield(cpgCfg, 'phaseLockGain'),      cpgParams.phaseLockGain   = cpgCfg.phaseLockGain;      end
        if isfield(cpgCfg, 'freqAdaptGain'),      cpgParams.freqGain        = cpgCfg.freqAdaptGain;      end
        if isfield(cpgCfg, 'freqMin'),            cpgParams.freqMin         = cpgCfg.freqMin;            end
        if isfield(cpgCfg, 'freqMax'),            cpgParams.freqMax         = cpgCfg.freqMax;            end
        if isfield(cpgCfg, 'ampNominal'),         cpgParams.ampNominal      = cpgCfg.ampNominal;         end
    end
    if isfield(cfg, 'control') && isfield(cfg.control, 'cpg')
        cpgCfg = cfg.control.cpg;
        if isfield(cpgCfg, 'phaseResetGain'),   cpgParams.resetGain = cpgCfg.phaseResetGain;   end
        if isfield(cpgCfg, 'freqAdaptGain'),    cpgParams.freqGain  = cpgCfg.freqAdaptGain;    end
        if isfield(cpgCfg, 'couplingStrength'), cpgParams.coupleK   = cpgCfg.couplingStrength; end
    end
end

function u = evalPeriodicWaypoints(wp, phaseRad)
    % Smooth C1 cosine-blended periodic interpolation across N waypoints
    nPts = size(wp, 2);
    uPhase = mod(phaseRad, 2.0 * pi) / (2.0 * pi) * nPts;
    i0 = floor(uPhase);
    frac = uPhase - i0;
    sBlend = 0.5 - 0.5 * cos(pi * frac);
    idx0 = mod(i0, nPts) + 1;
    idx1 = mod(i0 + 1, nPts) + 1;
    u = (1.0 - sBlend) * wp(:, idx0) + sBlend * wp(:, idx1);
end

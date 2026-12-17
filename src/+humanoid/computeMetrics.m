function metrics = computeMetrics(simOut, cfg)
%COMPUTEMETRICS Compute locomotion, energy, stability, and termination metrics.
%   metrics = humanoid.computeMetrics(simOut, cfg) extracts logged signals
%   from a Simulink.SimulationOutput (logsout/yout/tout), a plain struct,
%   or a containers.Map containing time-series or numeric arrays, and
%   returns a structured summary:
%     distance_m     - Net forward travel in meters
%     survivalTime_s - Simulated survival duration in seconds
%     meanSpeed_mps  - Mean forward speed (distance_m / survivalTime_s)
%     mechEnergy_J   - Integrated absolute mechanical power (J)
%     elecEnergy_J   - Integrated positive electrical input energy (J)
%     mechCoT        - Mechanical Cost of Transport = E_mech / (M*g*dist)
%     elecCoT        - Electrical Cost of Transport = E_elec / (M*g*dist)
%     peakTorque_Nm  - Peak absolute joint torque (Nm)
%     peakCurrent_A  - Peak absolute motor current (A)
%     rmsPitch_deg   - RMS torso pitch angle (deg)
%     rmsRoll_deg    - RMS torso roll angle (deg)
%     rmsYaw_deg        - RMS torso yaw angle (deg)
%     maxLateral_m      - Peak lateral excursion |x| (m)
%     zmpMarginMin_m    - Minimum ZMP stability margin (m, NaN if not logged)
%     jumpHeight_m      - Peak jump height (m, NaN unless Jump task/logged)
%     reachError_m      - Final 3D reaching error (m, NaN unless Reach task/logged)
%     baseballHitError_m- Bat-ball intercept miss distance (m, NaN unless Baseball task/logged)
%     dualCoordError_m  - Dual-robot RMS coordination error (m, NaN unless DualRobot task/logged)
%     yawTrackError_deg - RMS yaw tracking error (deg, NaN when turnRateCmd_radps == 0)
%     toeDeflectionRms_deg - RMS compliant toe deflection (deg, NaN when enableToe == false)
%     leanError_deg     - RMS torso lean tracking error (deg, NaN unless Leaning task/logged)
%     fell              - Logical true if robot fell or stopped early abnormally
%     stopReason        - String describing termination cause

arguments
    simOut
    cfg (1,1) struct = humanoid.RobotConfig()
end

%% 1. Extract signals flexibly from SimulationOutput, struct, or containers.Map
[tBase, sigMap] = extractAllSignals(simOut);

[tY, y]       = pickSignal(sigMap, {'forwardPosition', 'ForwardPosition', 'forward_pos', 'y_pos', 'y'}, tBase);
[~, xLat]     = pickSignal(sigMap, {'lateralPosition', 'LateralPosition', 'lateral_pos', 'x_pos', 'x'}, tBase);
[~, dz]       = pickSignal(sigMap, {'verticalDisplacement', 'VerticalDisplacement', 'dz', 'torsoDz'}, tBase);
[~, pitch]    = pickSignal(sigMap, {'torsoPitch', 'pitch', 'qx', 'pitch_rad'}, tBase);
[~, roll]     = pickSignal(sigMap, {'torsoRoll', 'roll', 'qy', 'roll_rad'}, tBase);
[tYaw, yaw]   = pickSignal(sigMap, {'torsoYaw', 'yaw', 'qz', 'yaw_rad'}, tBase);
[tPm, pMech]  = pickSignal(sigMap, {'mechPower', 'P_mech', 'mechanicalPower', 'powerMech', 'power'}, tBase);
[tPe, pElec]  = pickSignal(sigMap, {'elecPower', 'P_elec', 'electricalPower', 'powerElec'}, tBase);
[~, tau]      = pickSignal(sigMap, {'jointTorques', 'torques', 'tau', 'actuation', 'Actuation'}, tBase);
[~, curr]     = pickSignal(sigMap, {'motorCurrents', 'currents', 'I_motor', 'current'}, tBase);
[~, isDone]   = pickSignal(sigMap, {'isdone', 'isDone', 'stopFlag'}, tBase);
[~, zmpMarg]  = pickSignal(sigMap, {'zmpMargin', 'zmp_margin', 'zmpMarginMin'}, tBase);
[~, zmpMargRaw] = pickSignal(sigMap, {'zmpMarginRaw', 'zmp_margin_raw'}, tBase);
[~, zmpX]     = pickSignal(sigMap, {'zmpX', 'zmp_x'}, tBase);
[~, zmpY]     = pickSignal(sigMap, {'zmpY', 'zmp_y'}, tBase);
[~, xSupSig]  = pickSignal(sigMap, {'xSupCenter', 'xStepAnchor', 'supportCenterX'}, tBase);
[~, wEffSig]  = pickSignal(sigMap, {'supportHalfWidth', 'wEff'}, tBase);
[~, jumpSig]  = pickSignal(sigMap, {'jumpHeight', 'jumpHeight_m', 'jump_height'}, tBase);
[~, reachSig] = pickSignal(sigMap, {'reachError', 'reachError_m', 'reach_error'}, tBase);
[~, ballSig]  = pickSignal(sigMap, {'baseballHitError', 'baseballHitError_m', 'hitError'}, tBase);
[~, dualSig]  = pickSignal(sigMap, {'dualCoordError', 'dualCoordError_m', 'coordError'}, tBase);
[~, toeSig]   = pickSignal(sigMap, {'toeDeflection', 'toeAngles', 'qToe', 'toe_angles'}, tBase);
[~, leanSig]  = pickSignal(sigMap, {'leanError', 'leanError_deg', 'lean_error'}, tBase);

if isempty(yaw)
    [tAtt, attMat] = pickSignal(sigMap, {'torsoAttitude', 'torsoOrientation', 'attitude'}, tBase);
    if ~isempty(attMat) && size(attMat, 2) >= 3
        tYaw = tAtt;
        yaw = attMat(:, 3);
    end
end

% Determine simulation time span
if ~isempty(tBase)
    t0 = tBase(1);
    tEnd = tBase(end);
elseif ~isempty(tY)
    t0 = tY(1);
    tEnd = tY(end);
else
    t0 = 0;
    tEnd = 0;
end
survivalTime_s = max(0, double(tEnd - t0));
if ~isfinite(survivalTime_s)
    survivalTime_s = 0.0;
end

%% 2. Distance & speed
if ~isempty(y)
    yVec = double(y(:));
    distance_m = yVec(end) - yVec(1);
    if ~isfinite(distance_m)
        distance_m = 0.0;
    end
else
    yVec = [];
    distance_m = 0.0;
end
if survivalTime_s > 0
    meanSpeed_mps = distance_m / survivalTime_s;
else
    meanSpeed_mps = 0.0;
end

%% 3. Energy & Cost of Transport
mechEnergy_J = integratePower(tPm, pMech, false);

if ~isempty(pElec) && numel(tPe) >= 2
    elecEnergy_J = integratePower(tPe, pElec, true);
elseif cfg.actuator.mode == 1
    % Ideal actuator has unity electromechanical efficiency when elecPower is omitted
    elecEnergy_J = mechEnergy_J;
elseif cfg.actuator.mode == 5
    % Hydraulic pump input power fallback using pumpEfficiency
    hydEff = 0.82;
    if isfield(cfg.actuator, 'hydraulic') && isfield(cfg.actuator.hydraulic, 'pumpEfficiency')
        hydEff = cfg.actuator.hydraulic.pumpEfficiency;
    elseif isfield(cfg.actuator, 'hydEta')
        hydEff = cfg.actuator.hydEta;
    end
    elecEnergy_J = mechEnergy_J / max(hydEff, 0.1);
elseif cfg.actuator.mode == 6
    % Pneumatic compressor input power fallback using compressorEff
    pneuEff = 0.68;
    if isfield(cfg.actuator, 'pneumatic') && isfield(cfg.actuator.pneumatic, 'compressorEff')
        pneuEff = cfg.actuator.pneumatic.compressorEff;
    elseif isfield(cfg.actuator, 'pneuEta')
        pneuEff = cfg.actuator.pneuEta;
    end
    elecEnergy_J = mechEnergy_J / max(pneuEff, 0.1);
else
    elecEnergy_J = mechEnergy_J / max(cfg.actuator.etaGear, 0.1);
end

M = cfg.sizing.nominalMass_kg;
g = 9.81;
if distance_m > 0.01
    denom = M * g * distance_m;
    mechCoT = mechEnergy_J / denom;
    elecCoT = elecEnergy_J / denom;
else
    mechCoT = Inf;
    elecCoT = Inf;
end

%% 4. Peak torque & current
if ~isempty(tau)
    tauVals = abs(double(tau(:)));
    tauVals = tauVals(isfinite(tauVals));
    if isempty(tauVals)
        peakTorque_Nm = 0.0;
    else
        peakTorque_Nm = max(tauVals);
    end
else
    peakTorque_Nm = 0.0;
end

if ~isempty(curr)
    currVals = abs(double(curr(:)));
    currVals = currVals(isfinite(currVals));
    if isempty(currVals)
        peakCurrent_A = 0.0;
    else
        peakCurrent_A = max(currVals);
    end
else
    peakCurrent_A = 0.0;
end

%% 5. Attitude RMS & lateral excursion
[rmsPitch_deg, maxPitch_deg] = attitudeStats(pitch);
[rmsRoll_deg,  maxRoll_deg]  = attitudeStats(roll);
[rmsYaw_deg,   maxYaw_deg]   = attitudeStats(yaw);

if ~isempty(xLat)
    xVals = abs(double(xLat(:)));
    xVals = xVals(isfinite(xVals));
    if isempty(xVals)
        maxLateral_m = 0.0;
    else
        maxLateral_m = max(xVals);
    end
else
    maxLateral_m = 0.0;
end

%% 5b. ZMP margin & task-specific metrics
zmpMarginMin_m = extractScalarMeta(simOut, {'zmpMarginRawMin_m', 'zmpMarginMin_m', 'zmpMarginMin'});
if ~isfinite(zmpMarginMin_m)
    if ~isempty(zmpMargRaw)
        zmr = double(zmpMargRaw(:));
        zmr = zmr(isfinite(zmr));
        if ~isempty(zmr)
            zmpMarginMin_m = min(zmr);
        end
    elseif ~isempty(zmpX) && ~isempty(xLat) && numel(zmpX) == numel(xLat)
        if isfield(cfg, 'sizing') && isfield(cfg.sizing, 'footScale')
            fScale = cfg.sizing.footScale;
        else
            fScale = cfg.sizing.scale;
        end
        wFoot = 0.06 * fScale;
        lFoot = 0.14 * fScale;
        if ~isempty(wEffSig) && numel(wEffSig) == numel(zmpX)
            wHalf = double(wEffSig(:));
        else
            wHalf = wFoot;
        end
        if ~isempty(xSupSig) && numel(xSupSig) == numel(zmpX)
            xRefSup = double(xSupSig(:));
        else
            xRefSup = double(xLat(:));
        end
        latMarg = wHalf - abs(double(zmpX(:)) - xRefSup);
        if ~isempty(zmpY) && ~isempty(yVec) && numel(zmpY) == numel(yVec)
            sagMarg = lFoot - abs(double(zmpY(:)) - yVec);
            combMarg = min(latMarg, sagMarg);
        else
            combMarg = latMarg;
        end
        combMarg = combMarg(isfinite(combMarg));
        if ~isempty(combMarg)
            zmpMarginMin_m = min(combMarg);
        end
    elseif ~isempty(zmpMarg)
        zm = double(zmpMarg(:));
        zm = zm(isfinite(zm));
        if ~isempty(zm)
            zmpMarginMin_m = min(zm);
        end
    end
end

jumpHeight_m = extractScalarMeta(simOut, {'jumpHeight_m', 'jumpHeight'});
if ~isfinite(jumpHeight_m)
    if ~isempty(jumpSig)
        jv = double(jumpSig(:));
        jv = jv(isfinite(jv));
        if ~isempty(jv)
            jumpHeight_m = max(jv);
        end
    elseif isfield(cfg, 'task') && isfield(cfg.task, 'mode') && cfg.task.mode == 2 && ~isempty(dz)
        dzv = double(dz(:));
        dzv = dzv(isfinite(dzv));
        if ~isempty(dzv)
            jumpHeight_m = max(dzv);
        end
    end
end

reachError_m = extractScalarMeta(simOut, {'reachError_m', 'reachError'});
if ~isfinite(reachError_m) && ~isempty(reachSig)
    rv = double(reachSig(:));
    rv = rv(isfinite(rv));
    if ~isempty(rv)
        reachError_m = rv(end);
    end
end

baseballHitError_m = extractScalarMeta(simOut, {'baseballHitError_m', 'baseballHitError'});
if ~isfinite(baseballHitError_m) && ~isempty(ballSig)
    bv = double(ballSig(:));
    bv = bv(isfinite(bv));
    if ~isempty(bv)
        baseballHitError_m = min(bv);
    end
end

dualCoordError_m = extractScalarMeta(simOut, {'dualCoordError_m', 'dualCoordError'});
if ~isfinite(dualCoordError_m) && ~isempty(dualSig)
    dv = double(dualSig(:));
    dv = dv(isfinite(dv));
    if ~isempty(dv)
        dualCoordError_m = sqrt(mean(dv.^2));
    end
end

% Phase 3 metrics: yawTrackError_deg & toeDeflectionRms_deg (NaN when inactive)
turnRateCmd = 0.0;
if isfield(cfg, 'task') && isfield(cfg.task, 'turnRateCmd_radps') && isfinite(cfg.task.turnRateCmd_radps)
    turnRateCmd = double(cfg.task.turnRateCmd_radps);
end
yawTrackActive = abs(turnRateCmd) > 1e-9;
yawTrackError_deg = NaN;
maxYawErr_deg = maxYaw_deg;
if yawTrackActive
    yawTrackError_deg = extractScalarMeta(simOut, {'yawTrackError_deg', 'yawTrackError'});
    if ~isempty(yaw) && numel(tYaw) == numel(yaw)
        yCol = unwrap(double(yaw(:)));
        tCol = double(tYaw(:));
        validY = isfinite(yCol) & isfinite(tCol);
        if nnz(validY) >= 1
            yVal = yCol(validY);
            tVal = tCol(validY);
            yawRef = yVal(1) + turnRateCmd * (tVal - tVal(1));
            yawErrDeg = rad2deg(yVal - yawRef);
            maxYawErr_deg = max(abs(yawErrDeg));
            if ~isfinite(yawTrackError_deg)
                yawTrackError_deg = sqrt(mean(yawErrDeg.^2));
            end
        end
    end
end

enableToe = isfield(cfg, 'dofs') && isfield(cfg.dofs, 'enableToe') && cfg.dofs.enableToe > 0.5;
toeDeflectionRms_deg = NaN;
if enableToe
    toeDeflectionRms_deg = extractScalarMeta(simOut, {'toeDeflectionRms_deg', 'toeDeflectionRms'});
    if ~isfinite(toeDeflectionRms_deg)
        toeVals = [];
        if ~isempty(toeSig)
            toeVals = double(toeSig(:));
        elseif isstruct(simOut) && isfield(simOut, 'meta') && isstruct(simOut.meta)
            if isfield(simOut.meta, 'toeAngles') && ~isempty(simOut.meta.toeAngles)
                toeVals = double(simOut.meta.toeAngles(:));
            elseif isfield(simOut.meta, 'jointAngles') && ~isempty(simOut.meta.jointAngles)
                jMat = double(simOut.meta.jointAngles);
                nYawD = 2 * double(isfield(cfg.dofs, 'enableYaw') && cfg.dofs.enableYaw > 0.5);
                nAnkY = 2 * double(isfield(cfg.dofs, 'enableAnkleYaw') && cfg.dofs.enableAnkleYaw > 0.5);
                toeIdx = 10 + nYawD + nAnkY + (1:2);
                if size(jMat, 2) >= toeIdx(2)
                    toeSub = jMat(:, toeIdx);
                    toeVals = toeSub(:);
                end
            end
        end
        toeVals = toeVals(isfinite(toeVals));
        if ~isempty(toeVals)
            toeDeflectionRms_deg = rad2deg(sqrt(mean(toeVals.^2)));
        end
    end
end

leanError_deg = NaN;
isLeaningTask = isfield(cfg, 'task') && isfield(cfg.task, 'mode') && cfg.task.mode == 6;
if isLeaningTask || ~isempty(leanSig)
    leanError_deg = extractScalarMeta(simOut, {'leanError_deg', 'leanError'});
    if ~isfinite(leanError_deg) && ~isempty(leanSig)
        lv = double(leanSig(:));
        lv = lv(isfinite(lv));
        if ~isempty(lv)
            leanError_deg = sqrt(mean(lv.^2));
        end
    end
    if ~isfinite(leanError_deg) && isLeaningTask && ~isempty(pitch)
        pDeg = rad2deg(double(pitch(:)));
        pDeg = pDeg(isfinite(pDeg));
        if ~isempty(pDeg)
            tgtLean = 10.0;
            if isfield(cfg.task, 'leanAngleDeg') && isfinite(cfg.task.leanAngleDeg)
                tgtLean = double(cfg.task.leanAngleDeg);
            end
            % Measure RMS tracking error over the active hold portion (second half of run)
            nHalf = max(1, floor(numel(pDeg) / 2));
            leanError_deg = sqrt(mean((pDeg(nHalf:end) - tgtLean).^2));
        end
    end
end

%% 6. Fall / stop reason classification
sc = cfg.stoppingCriteria;
Tf = cfg.simulation.Tf;
stoppedEarly = (survivalTime_s < (Tf - max(2*cfg.simulation.Ts, 0.05)));

fellVert  = ~isempty(dz) && any(double(dz(:)) <= -sc.heightChange);
fellLat   = ~isempty(xLat) && any(abs(double(xLat(:))) > sc.lateral);
if yawTrackActive
    fellAngle = (maxPitch_deg >= sc.angle) || (maxRoll_deg >= sc.angle) || (maxYawErr_deg >= sc.angle);
else
    fellAngle = (maxPitch_deg >= sc.angle) || (maxRoll_deg >= sc.angle) || (maxYaw_deg >= sc.angle);
end
doneFlag  = ~isempty(isDone) && any(double(isDone(:)) > 0.5);

if isempty(tBase) && isempty(tY)
    fell = true;
    stopReason = "empty_trajectory";
elseif fellVert
    fell = true;
    stopReason = "fell_vertical";
elseif fellLat
    fell = true;
    stopReason = "fell_lateral";
elseif fellAngle
    fell = true;
    stopReason = "fell_angle";
elseif stoppedEarly || doneFlag
    % Timeout stall applies only to forward walking runs where robot2 did not fall
    isWalkTask = ~isfield(cfg, 'task') || ~isfield(cfg.task, 'mode') || (cfg.task.mode == 1);
    r2Fell = false;
    if isstruct(simOut) && isfield(simOut, 'meta') && isstruct(simOut.meta) && ...
            isfield(simOut.meta, 'robot2') && isstruct(simOut.meta.robot2) && isfield(simOut.meta.robot2, 'fell')
        r2Fell = logical(simOut.meta.robot2.fell);
    end
    if isWalkTask && ~r2Fell && ~isempty(yVec) && numel(tY) == numel(yVec) && numel(tY) >= 2 && (tY(end) - tY(1)) > sc.timeoutTime
        idxBack = find(tY <= (tY(end) - sc.timeoutTime), 1, 'last');
        if ~isempty(idxBack) && (yVec(end) - yVec(idxBack) < sc.timeoutDistance)
            fell = false;
            stopReason = "timeout_stall";
        else
            fell = true;
            stopReason = "stopped_early";
        end
    else
        fell = true;
        stopReason = "stopped_early";
    end
else
    fell = false;
    stopReason = "completed";
end

% Check SimulationMetadata stop description if available
if stopReason == "stopped_early" && isobject(simOut) && isprop(simOut, 'SimulationMetadata')
    try
        info = simOut.SimulationMetadata.ExecutionInfo;
        if isfield(info, 'StopEventDescription') && ~isempty(info.StopEventDescription)
            stopReason = string(info.StopEventDescription);
        end
    catch
    end
end

%% 7. Assemble output struct
metrics = struct( ...
    'distance_m',         double(distance_m), ...
    'survivalTime_s',     double(survivalTime_s), ...
    'meanSpeed_mps',      double(meanSpeed_mps), ...
    'mechEnergy_J',       double(mechEnergy_J), ...
    'elecEnergy_J',       double(elecEnergy_J), ...
    'mechCoT',            double(mechCoT), ...
    'elecCoT',            double(elecCoT), ...
    'peakTorque_Nm',      double(peakTorque_Nm), ...
    'peakCurrent_A',      double(peakCurrent_A), ...
    'rmsPitch_deg',       double(rmsPitch_deg), ...
    'rmsRoll_deg',        double(rmsRoll_deg), ...
    'rmsYaw_deg',         double(rmsYaw_deg), ...
    'maxLateral_m',       double(maxLateral_m), ...
    'zmpMarginMin_m',     double(zmpMarginMin_m), ...
    'jumpHeight_m',       double(jumpHeight_m), ...
    'reachError_m',       double(reachError_m), ...
    'baseballHitError_m',  double(baseballHitError_m), ...
    'dualCoordError_m',    double(dualCoordError_m), ...
    'yawTrackError_deg',   double(yawTrackError_deg), ...
    'toeDeflectionRms_deg',double(toeDeflectionRms_deg), ...
    'leanError_deg',       double(leanError_deg), ...
    'fell',                logical(fell), ...
    'stopReason',          string(stopReason));

end

%% Local helpers
function energy = integratePower(tVec, pRaw, positiveOnly)
    energy = 0.0;
    if isempty(pRaw) || numel(tVec) < 2
        return;
    end
    tCol = double(tVec(:));
    pMat = double(pRaw);
    if isrow(pMat) && numel(tCol) == numel(pMat)
        pMat = pMat(:);
    end
    if size(pMat, 1) ~= numel(tCol)
        return;
    end
    if positiveOnly
        pSum = sum(max(0.0, pMat), 2);
    else
        pSum = sum(abs(pMat), 2);
    end
    valid = isfinite(tCol) & isfinite(pSum);
    if nnz(valid) < 2
        return;
    end
    energy = trapz(tCol(valid), pSum(valid));
end

function [rmsDeg, maxDeg] = attitudeStats(angleRad)
    if isempty(angleRad)
        rmsDeg = 0.0;
        maxDeg = 0.0;
        return;
    end
    vals = double(angleRad(:));
    vals = vals(isfinite(vals));
    if isempty(vals)
        rmsDeg = 0.0;
        maxDeg = 0.0;
        return;
    end
    rmsDeg = rad2deg(sqrt(mean(vals.^2)));
    maxDeg = max(abs(rad2deg(vals)));
end

function [tBase, sigMap] = extractAllSignals(simOut)
    sigMap = containers.Map('KeyType', 'char', 'ValueType', 'any');
    tBase = [];

    if isa(simOut, 'Simulink.SimulationOutput')
        if isprop(simOut, 'tout') || isfield(simOut, 'tout')
            try
                tBase = double(simOut.tout(:));
            catch
            end
        end
        if isprop(simOut, 'logsout')
            try
                collectDataset(simOut.logsout, sigMap, tBase);
            catch
            end
        end
        if isprop(simOut, 'yout')
            try
                collectDataset(simOut.yout, sigMap, tBase);
            catch
            end
        end
    elseif isa(simOut, 'containers.Map')
        tBase = extractTimeFromMap(simOut);
        collectMap(simOut, sigMap, tBase);
    elseif isstruct(simOut)
        if isfield(simOut, 'tout')
            tBase = double(simOut.tout(:));
        elseif isfield(simOut, 't')
            tBase = double(simOut.t(:));
        elseif isfield(simOut, 'time')
            tBase = double(simOut.time(:));
        end
        if isfield(simOut, 'logsout')
            collectDataset(simOut.logsout, sigMap, tBase);
        end
        if isfield(simOut, 'yout')
            collectDataset(simOut.yout, sigMap, tBase);
        end
        flds = fieldnames(simOut);
        for k = 1:numel(flds)
            fn = flds{k};
            if ismember(fn, {'tout', 't', 'time', 'logsout', 'yout'})
                continue;
            end
            storeNamedEntry(fn, simOut.(fn), sigMap, tBase);
        end
    else
        error('humanoid:computeMetrics:InvalidInput', ...
            'simOut must be a Simulink.SimulationOutput, struct, or containers.Map.');
    end
end

function tBase = extractTimeFromMap(mp)
    tBase = [];
    timeKeys = {'tout', 't', 'time', 'Tout', 'Time'};
    for i = 1:numel(timeKeys)
        k = timeKeys{i};
        if isKey(mp, k)
            v = mp(k);
            if isnumeric(v)
                tBase = double(v(:));
                return;
            end
        end
    end
end

function collectDataset(ds, sigMap, tBase)
    if isempty(ds)
        return;
    end
    if isa(ds, 'Simulink.SimulationData.Dataset')
        n = ds.numElements;
        for i = 1:n
            elem = ds.getElement(i);
            name = '';
            if isprop(elem, 'Name') && ~isempty(elem.Name)
                name = char(elem.Name);
            end
            if isa(elem, 'Simulink.SimulationData.Signal')
                v = elem.Values;
                storeValues(name, v, sigMap, tBase);
            else
                storeValues(name, elem, sigMap, tBase);
            end
        end
    elseif isa(ds, 'containers.Map')
        if isempty(tBase)
            tBase = extractTimeFromMap(ds);
        end
        collectMap(ds, sigMap, tBase);
    elseif isstruct(ds)
        collectStruct(ds, sigMap, tBase);
    end
end

function collectMap(mp, sigMap, tBase)
    ks = keys(mp);
    for i = 1:numel(ks)
        k = char(ks{i});
        if ismember(lower(k), {'tout', 't', 'time'})
            continue;
        end
        storeNamedEntry(k, mp(ks{i}), sigMap, tBase);
    end
end

function collectStruct(st, sigMap, tBase)
    flds = fieldnames(st);
    for i = 1:numel(flds)
        fn = flds{i};
        storeNamedEntry(fn, st.(fn), sigMap, tBase);
    end
end

function storeNamedEntry(name, val, sigMap, tBase)
    key = lower(char(name));
    if isa(val, 'timeseries')
        putSignal(sigMap, key, double(val.Time(:)), squeezeTimeData(val.Data));
    elseif isa(val, 'containers.Map')
        collectMap(val, sigMap, tBase);
    elseif isstruct(val) && isfield(val, 'Time') && isfield(val, 'Data')
        putSignal(sigMap, key, double(val.Time(:)), squeezeNumeric(val.Data, numel(val.Time)));
    elseif isstruct(val) && isfield(val, 't') && isfield(val, 'data')
        putSignal(sigMap, key, double(val.t(:)), squeezeNumeric(val.data, numel(val.t)));
    elseif isstruct(val)
        collectStruct(val, sigMap, tBase);
    elseif (isnumeric(val) || islogical(val)) && ~isempty(tBase)
        putSignal(sigMap, key, tBase, squeezeNumeric(val, numel(tBase)));
    end
end

function storeValues(name, val, sigMap, tBase)
    if isa(val, 'timeseries')
        if ~isempty(name)
            putSignal(sigMap, lower(name), double(val.Time(:)), squeezeTimeData(val.Data));
        end
    elseif isstruct(val)
        collectStruct(val, sigMap, tBase);
    end
end

function sigMap = putSignal(sigMap, key, tVec, dataMat)
    sigMap(key) = struct('t', tVec, 'data', dataMat);
end

function d = squeezeTimeData(raw)
    d = double(raw);
    if ndims(d) == 3 && size(d, 2) == 1
        d = permute(d, [3, 1, 2]);
    elseif ndims(d) == 3 && size(d, 1) == 1
        d = permute(d, [3, 2, 1]);
    elseif isrow(d)
        d = d(:);
    end
end

function d = squeezeNumeric(raw, nT)
    d = double(raw);
    if nT > 0 && size(d, 1) ~= nT && size(d, 2) == nT
        d = d.';
    end
end

function [t, data] = pickSignal(sigMap, candidates, tDefault)
    t = tDefault;
    data = [];
    for i = 1:numel(candidates)
        key = lower(candidates{i});
        if isKey(sigMap, key)
            entry = sigMap(key);
            if ~isempty(entry.t)
                t = entry.t;
            end
            data = entry.data;
            return;
        end
    end
end

function val = extractScalarMeta(simOut, fieldCandidates)
    val = NaN;
    if isstruct(simOut) && isfield(simOut, 'meta') && isstruct(simOut.meta)
        m = simOut.meta;
        for i = 1:numel(fieldCandidates)
            fn = fieldCandidates{i};
            if isfield(m, fn) && isnumeric(m.(fn)) && isscalar(m.(fn)) && isfinite(m.(fn))
                val = double(m.(fn));
                return;
            end
        end
    end
end

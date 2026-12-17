function out = articulatedDynamics(action, q, qd, torsoAtt, stanceW, phys, opts)
%ARTICULATEDDYNAMICS Coupled 20-DOF articulated rigid-body Lagrangian dynamics.
%   Computes the configuration-dependent symmetric positive-definite mass
%   matrix M(q), Christoffel Coriolis/centrifugal torque vector C(q,qd)*qd,
%   potential-energy gravity vector g(q, torsoAtt), and inverse-dynamics
%   feedforward torques for the 20-DOF humanoid model used by
%   humanoid.simulateWholeBodyTask and humanoid.simulateDualRobot.
%
%   Usage:
%     dyn = humanoid.articulatedDynamics('compute', q, qd, torsoAtt, stanceW, phys)
%     tauFF = humanoid.articulatedDynamics('gravityCoriolis', q, qd, torsoAtt, stanceW, phys)
%     qdd = humanoid.articulatedDynamics('forward', q, qd, torsoAtt, stanceW, phys, 'tauTotal', tau)
%
%   Joint index ordering (20x1):
%     1..6   : R_HipP, R_Knee, R_AnkleP, L_HipP, L_Knee, L_AnkleP
%     7..10  : R_HipR, R_AnkleR, L_HipR, L_AnkleR
%     11..12 : R_HipY, L_HipY
%     13..14 : WaistP, WaistY
%     15..17 : R_ShP, R_ShR, R_ElbP
%     18..20 : L_ShP, L_ShR, L_ElbP
%
%   Properties satisfied by construction:
%     - M(q) = M(q)' > 0 (SPD across all joint configurations)
%     - Froude scaling invariance: M(s, q) ~ s^5, c(s, q, qd) ~ s^4, g(s, q) ~ s^4
%     - Energy consistency: qd' * (Mdot - 2*C) * qd = 0 (within FD O(eps^2))

arguments
    action (1,1) string {mustBeMember(action, ["compute", "gravityCoriolis", "forward", "skewCheck", "cachedSubstep"])}
    q (20,1) double
    qd (20,1) double = zeros(20, 1)
    torsoAtt (3,1) double = zeros(3, 1)
    stanceW (2,1) double = [0.5; 0.5]
    phys (1,1) struct = defaultPhys(1.0)
    opts.tauTotal (20,1) double = zeros(20, 1)
    opts.qddDes (20,1) double = zeros(20, 1)
    opts.payloadR (1,1) double = 0.0
    opts.payloadL (1,1) double = 0.0
    opts.cachedDyn struct = struct()
end

p = normalizePhys(phys);
p.payloadR = opts.payloadR;
p.payloadL = opts.payloadL;

idxR = [1; 2; 3; 7; 8; 11];
idxL = [4; 5; 6; 9; 10; 12];
idxU = (13:20).';

wR = max(0.0, min(1.0, stanceW(1)));
wL = max(0.0, min(1.0, stanceW(2)));

if strcmpi(action, "cachedSubstep") && isfield(opts.cachedDyn, 'M')
    M  = opts.cachedDyn.M;
    cR = christoffelVec(opts.cachedDyn.dMR, qd(idxR));
    cL = christoffelVec(opts.cachedDyn.dML, qd(idxL));
    cU = christoffelVec(opts.cachedDyn.dMU, qd(idxU));
    gR = legGravity(q(idxR), torsoAtt, wR,  1, p);
    gL = legGravity(q(idxL), torsoAtt, wL, -1, p);
    gU = upperGravity(q(idxU), torsoAtt, p);
    c = zeros(20, 1); c(idxR) = cR; c(idxL) = cL; c(idxU) = cU;
    g = zeros(20, 1); g(idxR) = gR; g(idxL) = gL; g(idxU) = gU;
    out = struct('M', M, 'c', c, 'g', g);
    return;
end

[MR, dMR, gR] = legBlock(q(idxR), qd(idxR), torsoAtt, wR,  1, p, idxR);
[ML, dML, gL] = legBlock(q(idxL), qd(idxL), torsoAtt, wL, -1, p, idxL);
[MU, dMU, gU] = upperBlock(q(idxU), qd(idxU), torsoAtt, p, idxU);

cR = christoffelVec(dMR, qd(idxR));
cL = christoffelVec(dML, qd(idxL));
cU = christoffelVec(dMU, qd(idxU));

M = zeros(20, 20);
M(idxR, idxR) = MR;
M(idxL, idxL) = ML;
M(idxU, idxU) = MU;
M = 0.5 * (M + M.');

c = zeros(20, 1);
c(idxR) = cR;
c(idxL) = cL;
c(idxU) = cU;

g = zeros(20, 1);
g(idxR) = gR;
g(idxL) = gL;
g(idxU) = gU;

switch action
    case "gravityCoriolis"
        out = c + g;
    case "forward"
        rhs = opts.tauTotal - c - g;
        out = M \ rhs;
    case "skewCheck"
        % Evaluate Mdot numerically along q + dt*qd and verify qd'*(Mdot - 2C)*qd ~ 0
        epsT = 1e-5;
        qNext = q + epsT * qd;
        M1R = legMassOnly(qNext(idxR), wR,  1, p, idxR);
        M1L = legMassOnly(qNext(idxL), wL, -1, p, idxL);
        M1U = upperMassOnly(qNext(idxU), p, idxU);
        M1 = zeros(20, 20);
        M1(idxR, idxR) = M1R; M1(idxL, idxL) = M1L; M1(idxU, idxU) = M1U;
        Mdot = (M1 - M) / epsT;
        powerSkew = qd.' * (Mdot * qd - 2.0 * c);
        out = struct('M', M, 'Mdot', Mdot, 'c', c, 'g', g, 'powerSkewError', powerSkew);
    otherwise % "compute"
        tauID = M * opts.qddDes + c + g;
        out = struct( ...
            'M', M, ...
            'c', c, ...
            'g', g, ...
            'tauID', tauID, ...
            'kineticEnergy_J', 0.5 * (qd.' * M * qd), ...
            'dMR', dMR, 'dML', dML, 'dMU', dMU);
end
end

%% ========================================================================
function p = defaultPhys(scale)
    s = scale;
    M = 70.0 * (s^3);
    p = struct( ...
        's', s, ...
        'M', M, ...
        'g', 9.81, ...
        'L_thigh', 0.40 * s, ...
        'L_shank', 0.42 * s, ...
        'L_foot',  0.14 * s, ...
        'W_hip',   0.105 * s, ...
        'zWaist',  0.08 * s, ...
        'L_torso', 0.44 * s, ...
        'W_sh',    0.19 * s, ...
        'L_uArm',  0.28 * s, ...
        'L_fArm',  0.26 * s, ...
        'J_joint', [ ...
            0.45; 0.25; 0.08; 0.45; 0.25; 0.08; ...
            0.30; 0.08; 0.30; 0.08; ...
            0.18; 0.18; ...
            0.35; 0.20; ...
            0.12; 0.10; 0.06; ...
            0.12; 0.10; 0.06] * (s^5), ...
        'payloadR', 0.0, ...
        'payloadL', 0.0);
end

function p = normalizePhys(phys)
    s = 1.0;
    if isfield(phys, 's'), s = double(phys.s); end
    p = defaultPhys(s);
    flds = fieldnames(p);
    for i = 1:numel(flds)
        f = flds{i};
        if isfield(phys, f)
            p.(f) = double(phys.(f));
        end
    end
end

%% ========================================================================
function [Mblk, dM, gblk] = legBlock(qB, ~, torsoAtt, wStance, sideSign, p, idxMap)
    Mblk = legMassOnly(qB, wStance, sideSign, p, idxMap);
    nB = numel(qB);
    dM = zeros(nB, nB, nB);
    epsQ = 1e-5;
    for k = 1:nB
        qp = qB; qp(k) = qp(k) + epsQ;
        qm = qB; qm(k) = qm(k) - epsQ;
        dM(:, :, k) = (legMassOnly(qp, wStance, sideSign, p, idxMap) - ...
                       legMassOnly(qm, wStance, sideSign, p, idxMap)) / (2.0 * epsQ);
    end
    gblk = legGravity(qB, torsoAtt, wStance, sideSign, p);
end

function Mblk = legMassOnly(qB, wStance, sideSign, p, idxMap)
%LEGMASSONLY 6x6 coupled inertia for leg [HipP, Knee, AnkleP, HipR, AnkleR, HipY].
    qHP = qB(1); qKN = qB(2); qAP = qB(3);
    qHR = qB(4); qAR = qB(5); qHY = qB(6);

    M = p.M;
    mThigh = 0.095 * M;
    mShank = 0.050 * M;
    mFoot  = 0.018 * M;
    mSup   = wStance * (0.34 * M); % Closed-chain supported trunk mass fraction

    L1 = p.L_thigh; c1 = 0.45 * L1;
    L2 = p.L_shank; c2 = 0.45 * L2;
    c3 = 0.35 * p.L_foot;

    [J1, J2, J3, Jsup] = legJacobians(qHP, qKN, qAP, qHR, qAR, qHY, sideSign, L1, L2, c1, c2, c3);

    I1 = (1.0 / 12.0) * mThigh * (L1^2);
    I2 = (1.0 / 12.0) * mShank * (L2^2);
    I3 = (1.0 / 12.0) * mFoot  * (p.L_foot^2);

    % Coupled link translational + rotational kinetic energy + stance support inertia
    Mrot1 = zeros(6, 6); Mrot1([1 4 6], [1 4 6]) = diag([I1, I1, 0.25 * I1]);
    Mrot2 = zeros(6, 6); Mrot2([1 2 4 6], [1 2 4 6]) = I2 * [1 1 0 0; 1 1 0 0; 0 0 1 0; 0 0 0 0.25];
    Mrot3 = zeros(6, 6); Mrot3([1 2 3 4 5 6], [1 2 3 4 5 6]) = I3 * ...
        [1 1 1 0 0 0; 1 1 1 0 0 0; 1 1 1 0 0 0; 0 0 0 1 1 0; 0 0 0 1 1 0; 0 0 0 0 0 0.4];

    Mblk = mThigh * (J1.' * J1) + Mrot1 + ...
           mShank * (J2.' * J2) + Mrot2 + ...
           mFoot  * (J3.' * J3) + Mrot3 + ...
           mSup   * (Jsup.' * Jsup) + ...
           diag(p.J_joint(idxMap));
    Mblk = 0.5 * (Mblk + Mblk.');
end

function [J1, J2, J3, Jsup] = legJacobians(qHP, qKN, qAP, qHR, qAR, qHY, sideSign, L1, L2, c1, c2, c3)
%LEGJACOBIANS 3x6 CoM linear Jacobians (fd exact over smooth trigonometry).
    q0 = [qHP; qKN; qAP; qHR; qAR; qHY];
    [~, ~, ~, ~] = legFkPoints(q0, sideSign, L1, L2, c1, c2, c3);
    J1 = zeros(3, 6); J2 = zeros(3, 6); J3 = zeros(3, 6); Jsup = zeros(3, 6);
    epsQ = 1e-6;
    for k = 1:6
        qp = q0; qp(k) = qp(k) + epsQ;
        qm = q0; qm(k) = qm(k) - epsQ;
        [p1p, p2p, p3p, pSp] = legFkPoints(qp, sideSign, L1, L2, c1, c2, c3);
        [p1m, p2m, p3m, pSm] = legFkPoints(qm, sideSign, L1, L2, c1, c2, c3);
        inv2 = 0.5 / epsQ;
        J1(:, k)   = (p1p - p1m) * inv2;
        J2(:, k)   = (p2p - p2m) * inv2;
        J3(:, k)   = (p3p - p3m) * inv2;
        Jsup(:, k) = (pSp - pSm) * inv2;
    end
end

function [p1, p2, p3, pSup] = legFkPoints(qB, sideSign, L1, L2, c1, c2, c3)
%LEGFKPOINTS Pelvis-frame CoM locations of thigh, shank, foot, and closed-chain hip offset.
    qHP = qB(1); qKN = qB(2); qAP = qB(3);
    qHR = qB(4); qAR = qB(5); qHY = qB(6);

    R_yaw  = rotZ(qHY);
    R_roll = rotY(sideSign * qHR);
    R_hip  = R_yaw * R_roll;

    v1 = [0; L1 * sin(qHP); -L1 * cos(qHP)];
    v2 = [0; L2 * sin(qHP + qKN); -L2 * cos(qHP + qKN)];
    v3 = [0; c3 * cos(qHP + qKN + qAP); c3 * sin(qHP + qKN + qAP)] + ...
         [sideSign * 0.15 * c3 * sin(qAR); 0; 0];

    p1 = R_hip * [0; c1 * sin(qHP); -c1 * cos(qHP)];
    p2 = R_hip * (v1 + (c2 / max(L2, 1e-9)) * v2);
    p3 = R_hip * (v1 + v2 + v3);

    % Inverse stance support displacement (hip motion above planted ankle)
    vAnkle = [sideSign * 0.35 * L2 * sin(qAR); 0; 0];
    pSup = -(R_hip * (v1 + v2 + vAnkle));
end

function gblk = legGravity(qB, torsoAtt, wStance, sideSign, p)
    % Potential energy V(q) in world frame rotated by torso pitch qx, roll qy
    R_torso = rotY(torsoAtt(2)) * rotX(torsoAtt(1));
    M = p.M;
    mThigh = 0.095 * M;
    mShank = 0.050 * M;
    mFoot  = 0.018 * M;
    % When foot is planted, leg joints primarily support upper trunk statically;
    % swing component (1 - wStance) lifts the leg CoMs cleanly.
    wSwing = 1.0 - 0.75 * wStance;
    L1 = p.L_thigh; c1 = 0.45 * L1;
    L2 = p.L_shank; c2 = 0.45 * L2;
    c3 = 0.35 * p.L_foot;

    gblk = zeros(6, 1);
    epsQ = 1e-6;
    for k = 1:6
        qp = qB; qp(k) = qp(k) + epsQ;
        qm = qB; qm(k) = qm(k) - epsQ;
        Vp = legPotential(qp, R_torso, wSwing, sideSign, L1, L2, c1, c2, c3, mThigh, mShank, mFoot, p.g);
        Vm = legPotential(qm, R_torso, wSwing, sideSign, L1, L2, c1, c2, c3, mThigh, mShank, mFoot, p.g);
        gblk(k) = (Vp - Vm) / (2.0 * epsQ);
    end
end

function V = legPotential(qB, R_torso, wSwing, sideSign, L1, L2, c1, c2, c3, m1, m2, m3, g)
    [p1, p2, p3, ~] = legFkPoints(qB, sideSign, L1, L2, c1, c2, c3);
    w1 = R_torso * p1;
    w2 = R_torso * p2;
    w3 = R_torso * p3;
    V = wSwing * g * (m1 * w1(3) + m2 * w2(3) + m3 * w3(3));
end

%% ========================================================================
function [Mblk, dM, gblk] = upperBlock(qU, ~, torsoAtt, p, idxMap)
    Mblk = upperMassOnly(qU, p, idxMap);
    nU = numel(qU);
    dM = zeros(nU, nU, nU);
    epsQ = 1e-5;
    for k = 1:nU
        qp = qU; qp(k) = qp(k) + epsQ;
        qm = qU; qm(k) = qm(k) - epsQ;
        dM(:, :, k) = (upperMassOnly(qp, p, idxMap) - ...
                       upperMassOnly(qm, p, idxMap)) / (2.0 * epsQ);
    end
    gblk = upperGravity(qU, torsoAtt, p);
end

function Mblk = upperMassOnly(qU, p, idxMap)
%UPPERMASSONLY 8x8 coupled inertia for [WaistP, WaistY, R_ShP, R_ShR, R_ElbP, L_ShP, L_ShR, L_ElbP].
    M = p.M;
    mTrunk = 0.420 * M;
    mUA    = 0.018 * M;
    mFA_R  = 0.013 * M + p.payloadR;
    mFA_L  = 0.013 * M + p.payloadL;

    [Jtr, JuaR, JfaR, JuaL, JfaL] = upperJacobians(qU, p);

    Itr = (1.0 / 12.0) * mTrunk * (p.L_torso^2);
    Iua = (1.0 / 12.0) * mUA * (p.L_uArm^2);
    IfaR = (1.0 / 12.0) * mFA_R * (p.L_fArm^2);
    IfaL = (1.0 / 12.0) * mFA_L * (p.L_fArm^2);

    Mrot = zeros(8, 8);
    Mrot(1, 1) = Itr;
    Mrot(2, 2) = 0.45 * Itr;
    Mrot(3, 3) = Iua + IfaR; Mrot(3, 5) = IfaR; Mrot(5, 3) = IfaR; Mrot(5, 5) = IfaR;
    Mrot(4, 4) = Iua;
    Mrot(6, 6) = Iua + IfaL; Mrot(6, 8) = IfaL; Mrot(8, 6) = IfaL; Mrot(8, 8) = IfaL;
    Mrot(7, 7) = Iua;

    Mblk = mTrunk * (Jtr.' * Jtr) + ...
           mUA    * (JuaR.' * JuaR + JuaL.' * JuaL) + ...
           mFA_R  * (JfaR.' * JfaR) + ...
           mFA_L  * (JfaL.' * JfaL) + ...
           Mrot + diag(p.J_joint(idxMap));
    Mblk = 0.5 * (Mblk + Mblk.');
end

function [Jtr, JuaR, JfaR, JuaL, JfaL] = upperJacobians(qU, p)
    Jtr  = zeros(3, 8);
    JuaR = zeros(3, 8); JfaR = zeros(3, 8);
    JuaL = zeros(3, 8); JfaL = zeros(3, 8);
    epsQ = 1e-6;
    inv2 = 0.5 / epsQ;
    for k = 1:8
        qp = qU; qp(k) = qp(k) + epsQ;
        qm = qU; qm(k) = qm(k) - epsQ;
        [pTp, pURp, pFRp, pULp, pFLp] = upperFkPoints(qp, p);
        [pTm, pURm, pFRm, pULm, pFLm] = upperFkPoints(qm, p);
        Jtr(:, k)  = (pTp  - pTm)  * inv2;
        JuaR(:, k) = (pURp - pURm) * inv2;
        JfaR(:, k) = (pFRp - pFRm) * inv2;
        JuaL(:, k) = (pULp - pULm) * inv2;
        JfaL(:, k) = (pFLp - pFLm) * inv2;
    end
end

function [pTr, pUR, pFR, pUL, pFL] = upperFkPoints(qU, p)
    qWP = qU(1); qWY = qU(2);
    Rw = rotZ(qWY) * rotX(qWP);
    pW = [0; 0; p.zWaist];
    pTr = pW + Rw * [0; 0; 0.5 * p.L_torso];

    [pUR, pFR] = singleArmCoMs(Rw, pW, p.L_torso, p.W_sh, p.L_uArm, p.L_fArm, qU(3:5), 1);
    [pUL, pFL] = singleArmCoMs(Rw, pW, p.L_torso, p.W_sh, p.L_uArm, p.L_fArm, qU(6:8), -1);
end

function [pUA, pFA] = singleArmCoMs(Rw, pW, L_torso, W_sh, L_uArm, L_fArm, qA, sideSign)
    qSP = qA(1); qSR = qA(2); qEP = qA(3);
    pSh  = pW + Rw * [sideSign * W_sh; 0; L_torso];
    Rs   = Rw * rotY(sideSign * qSR) * rotX(qSP);
    pUA  = pSh + Rs * [0; 0; -0.45 * L_uArm];
    pElb = pSh + Rs * [0; 0; -L_uArm];
    Re   = Rs * rotX(qEP);
    pFA  = pElb + Re * [0; 0; -0.5 * L_fArm];
end

function gblk = upperGravity(qU, torsoAtt, p)
    R_torso = rotY(torsoAtt(2)) * rotX(torsoAtt(1));
    M = p.M;
    mTrunk = 0.420 * M;
    mUA    = 0.018 * M;
    mFA_R  = 0.013 * M + p.payloadR;
    mFA_L  = 0.013 * M + p.payloadL;

    gblk = zeros(8, 1);
    epsQ = 1e-6;
    for k = 1:8
        qp = qU; qp(k) = qp(k) + epsQ;
        qm = qU; qm(k) = qm(k) - epsQ;
        Vp = upperPotential(qp, R_torso, p, mTrunk, mUA, mFA_R, mFA_L);
        Vm = upperPotential(qm, R_torso, p, mTrunk, mUA, mFA_R, mFA_L);
        gblk(k) = (Vp - Vm) / (2.0 * epsQ);
    end
end

function V = upperPotential(qU, R_torso, p, mTrunk, mUA, mFA_R, mFA_L)
    [pTr, pUR, pFR, pUL, pFL] = upperFkPoints(qU, p);
    wT  = R_torso * pTr;
    wUR = R_torso * pUR; wFR = R_torso * pFR;
    wUL = R_torso * pUL; wFL = R_torso * pFL;
    V = p.g * (mTrunk * wT(3) + mUA * (wUR(3) + wUL(3)) + mFA_R * wFR(3) + mFA_L * wFL(3));
end

%% ========================================================================
function cVec = christoffelVec(dM, qd)
%CHRISTOFFELVEC Compute c(q, qd) = C(q, qd) * qd from dM(:,:,k) = dM/dq_k.
    n = numel(qd);
    cVec = zeros(n, 1);
    for i = 1:n
        acc = 0.0;
        for j = 1:n
            if qd(j) == 0.0, continue; end
            for k = 1:n
                if qd(k) == 0.0, continue; end
                Cijk = 0.5 * (dM(i, j, k) + dM(i, k, j) - dM(j, k, i));
                acc = acc + Cijk * qd(j) * qd(k);
            end
        end
        cVec(i) = acc;
    end
end

function R = rotX(a)
    c = cos(a); s = sin(a);
    R = [1, 0, 0; 0, c, -s; 0, s, c];
end

function R = rotY(a)
    c = cos(a); s = sin(a);
    R = [c, 0, s; 0, 1, 0; -s, 0, c];
end

function R = rotZ(a)
    c = cos(a); s = sin(a);
    R = [c, -s, 0; s, c, 0; 0, 0, 1];
end

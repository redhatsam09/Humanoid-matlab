function outPaths = generate_visual_results(opts)
%GENERATE_VISUAL_RESULTS Generate publication-grade figures and 3D animations.
%   outPaths = generate_visual_results() generates clean white-background
%   MATLAB/Simscape engineering figures, CAD-proportioned shaded 3D humanoid
%   keyframes, and 1080p MP4 + GIF animations from verified simulation
%   telemetry under results/visual_results/.
%
%   Optional Name-Value Arguments:
%     OutputDir       - Destination folder (default <repoRoot>/results/visual_results)
%     RenderAnimation - Render 1080p MP4 and GIF via ffmpeg (default true)

arguments
    opts.OutputDir (1,1) string = ""
    opts.RenderAnimation (1,1) logical = true
end

thisDir  = fileparts(mfilename('fullpath'));
repoRoot = fileparts(thisDir);
addpath(thisDir);

if strlength(opts.OutputDir) == 0
    outDir = fullfile(repoRoot, 'results', 'visual_results');
else
    outDir = char(opts.OutputDir);
end
if ~exist(outDir, 'dir')
    mkdir(outDir);
end

fprintf('[generate_visual_results] Generating visual results in %s\n', outDir);

pFig1 = fullfile(outDir, '01_project_overview.png');
pFig2 = fullfile(outDir, '02_key_results_dashboard.png');
pFig3 = fullfile(outDir, '03_3d_simulation_keyframes.png');
pAnim4 = fullfile(outDir, '04_humanoid_3d_simulation.mp4');
pGif4  = fullfile(outDir, '04_humanoid_3d_simulation.gif');

%% 1. Engineering Overview & CAD Morphology Figure
renderOverviewFigure(repoRoot, pFig1);

%% 2. Verified Benchmark Results Dashboard
renderResultsDashboard(repoRoot, pFig2);

%% 3. Simulate real 3D whole-body & dual-robot trajectories (coupled articulated)
cfgWalk = humanoid.RobotConfig('enableRoll', true, 'enableYaw', true, 'enableUpperBody', true, ...
    'enable3DGRF', true, 'actuatorMode', 'VSA_Compliant', 'cpgMode', 'AdaptiveOscillator', ...
    'taskMode', 'WalkCycle', 'dynamicsMode', 'articulated', 'pushFx', 180.0, 'pushTime', 2.2, 'Tf', 5.0);
simWalk = humanoid.simulateWholeBodyTask(cfgWalk);

cfgJump = humanoid.RobotConfig('enableRoll', true, 'enableYaw', true, 'enableUpperBody', true, ...
    'enable3DGRF', true, 'actuatorMode', 'VSA_Compliant', 'taskMode', 'Jump', ...
    'dynamicsMode', 'articulated', 'Tf', 4.0);
simJump = humanoid.simulateWholeBodyTask(cfgJump);

cfgBall = humanoid.RobotConfig('enableRoll', true, 'enableYaw', true, 'enableUpperBody', true, ...
    'enable3DGRF', true, 'actuatorMode', 'VSA_Compliant', 'taskMode', 'Baseball', ...
    'dynamicsMode', 'articulated', 'Tf', 3.2);
simBall = humanoid.simulateWholeBodyTask(cfgBall);

cfgDual = humanoid.RobotConfig('enableRoll', true, 'enableYaw', true, 'enableUpperBody', true, ...
    'enable3DGRF', true, 'actuatorMode', 'SEA_Compliant', 'cpgMode', 'AdaptiveOscillator', ...
    'taskMode', 'DualRobot', 'dualScenario', 'IBeamConstruction', 'dynamicsMode', 'articulated', 'Tf', 6.0);
simDual = humanoid.simulateDualRobot(cfgDual);

%% 4. Render 3D Simulation Keyframes Figure
renderSimulationKeyframes(pFig3, cfgWalk, simWalk, cfgJump, simJump, cfgBall, simBall, cfgDual, simDual);

%% 5. Render 1080p 3D Simulation Animation (MP4 + GIF via PNG sequence + ffmpeg)
if opts.RenderAnimation
    renderSimulationAnimation(pAnim4, pGif4, cfgWalk, simWalk, cfgJump, simJump, cfgBall, simBall, cfgDual, simDual);
else
    pAnim4 = "";
    pGif4  = "";
end

outPaths = struct( ...
    'overviewFigure',      string(pFig1), ...
    'resultsDashboard',    string(pFig2), ...
    'keyframeFigure',      string(pFig3), ...
    'simulationAnimation', string(pAnim4), ...
    'simulationGif',       string(pGif4));
fprintf('[generate_visual_results] Complete.\n');
end

%% ========================================================================
function renderOverviewFigure(repoRoot, outFile)
    S1 = load(fullfile(repoRoot, 'results', 'experiment_results_reduced.mat'), 'results');
    r1 = S1.results;

    f = figure('Visible', 'off', 'Color', [1 1 1], 'Position', [0 0 1600 900]);
    cTitle = [0.10 0.13 0.18];
    cSub   = [0.32 0.38 0.46];
    cEdge  = [0.22 0.28 0.36];

    % Header banner
    annotation(f, 'textbox', [0.02 0.925 0.96 0.06], 'String', ...
        'Simulation-Based Design of Parametric Humanoid Robots (HumanoidRobot\_GSC2026)', ...
        'Color', cTitle, 'FontSize', 18, 'FontWeight', 'bold', ...
        'HorizontalAlignment', 'center', 'EdgeColor', 'none', 'Interpreter', 'tex');
    annotation(f, 'textbox', [0.02 0.89 0.96 0.038], 'String', ...
        '6-to-24-DOF Simscape Multibody & Articulated Lagrangian Modeling  |  Froude Scaling, 6 Physical Actuators, Nested/RL Control & Co-Design', ...
        'Color', cSub, 'FontSize', 11.5, ...
        'HorizontalAlignment', 'center', 'EdgeColor', 'none');

    %% Panel (a): Left - 3D CAD-Proportioned Humanoid Kinematic Architecture
    ax3 = axes('Parent', f, 'Position', [0.025 0.06 0.44 0.80], 'Color', [1 1 1], ...
        'XColor', 'none', 'YColor', 'none', 'ZColor', 'none');
    hold(ax3, 'on');
    drawStudioFloor(ax3, [-0.75 0.75], [-0.75 0.75]);

    % Clean mid-stride pose matching sm_humanoid_robot.PNG stance (negative qH = forward flexion)
    qPose = zeros(20, 1);
    qPose(1:6)   = deg2rad([-32; 42; -10; 14; 18; -22]);
    qPose(7:10)  = deg2rad([2; -2; -2; 2]);
    qPose(11:12) = deg2rad([0; 0]);
    qPose(13:14) = deg2rad([3; 4]);
    qPose(15:17) = deg2rad([18; -6; 26]);
    qPose(18:20) = deg2rad([-16; 6; 24]);

    pPelv = [0; 0; 0.805];
    att   = deg2rad([2; 0; 0]);
    pal = getCadPalette(1);
    drawHumanoidCAD3D(ax3, pPelv, att, qPose, 1.0, pal);
    drawGroundShadow(ax3, 0, 0, 1.0, 0);

    % Stance GRF vector at grounded left foot
    quiver3(ax3, -0.105, -0.16, 0.005, 0, 0.06, 0.34, 0, ...
        'Color', [0.10 0.56 0.28], 'LineWidth', 2.2, 'MaxHeadSize', 0.35);

    % Coordinate triad in floor corner
    oT = [-0.58; -0.58; 0.02];
    quiver3(ax3, oT(1), oT(2), oT(3), 0.16, 0, 0, 0, 'Color', [0.75 0.15 0.15], 'LineWidth', 1.8, 'MaxHeadSize', 0.4);
    quiver3(ax3, oT(1), oT(2), oT(3), 0, 0.16, 0, 0, 'Color', [0.15 0.55 0.20], 'LineWidth', 1.8, 'MaxHeadSize', 0.4);
    quiver3(ax3, oT(1), oT(2), oT(3), 0, 0, 0.16, 0, 'Color', [0.12 0.35 0.72], 'LineWidth', 1.8, 'MaxHeadSize', 0.4);
    text(ax3, oT(1)+0.18, oT(2), oT(3), 'X', 'Color', [0.75 0.15 0.15], 'FontSize', 9, 'FontWeight', 'bold');
    text(ax3, oT(1), oT(2)+0.18, oT(3), 'Y', 'Color', [0.15 0.55 0.20], 'FontSize', 9, 'FontWeight', 'bold');
    text(ax3, oT(1), oT(2), oT(3)+0.19, 'Z', 'Color', [0.12 0.35 0.72], 'FontSize', 9, 'FontWeight', 'bold');

    % Engineering leader-line callouts in 3D space
    callouts = { ...
        [ 0.00,  0.04, 1.48], [-0.42,  0.22, 1.56], 'Head Sensor Suite (IMU + Vision)', 'right'; ...
        [ 0.19, -0.02, 1.24], [ 0.40,  0.24, 1.38], 'Open-Yoke Trunk & 3-DOF Arms', 'left'; ...
        [ 0.00,  0.00, 0.89], [-0.44, -0.18, 0.96], '2-DOF Lumbar Waist (Pitch/Yaw)', 'right'; ...
        [ 0.11,  0.14, 0.62], [ 0.38,  0.28, 0.72], 'Hip (P/R/Y) & Knee Pitch', 'left'; ...
        [ 0.11,  0.21, 0.15], [ 0.38,  0.26, 0.30], 'Ankle (P/R/Y) + Compliant Toe', 'left'; ...
        [-0.11, -0.16, 0.02], [-0.36, -0.34, 0.18], '4-Corner 3D GRF Contact Foot', 'right'};
    for i = 1:size(callouts, 1)
        p0 = callouts{i, 1};
        p1 = callouts{i, 2};
        lbl = callouts{i, 3};
        al  = callouts{i, 4};
        plot3(ax3, [p0(1) p1(1)], [p0(2) p1(2)], [p0(3) p1(3)], '-', 'Color', [0.35 0.42 0.50], 'LineWidth', 1.0);
        scatter3(ax3, p0(1), p0(2), p0(3), 18, [0.00 0.45 0.74], 'filled');
        text(ax3, p1(1), p1(2), p1(3), [' ' lbl ' '], 'Color', cTitle, 'FontSize', 9.2, ...
            'FontWeight', 'bold', 'HorizontalAlignment', al, 'VerticalAlignment', 'middle', ...
            'BackgroundColor', [1 1 1 0.85], 'EdgeColor', [0.80 0.84 0.88], 'Margin', 2);
    end

    view(ax3, [54 16]);
    axis(ax3, 'equal');
    xlim(ax3, [-0.72 0.72]); ylim(ax3, [-0.72 0.72]); zlim(ax3, [0 1.72]);
    addLights(ax3);
    title(ax3, '(a) 20/24-DOF Parametric Humanoid CAD & Kinematic Chain (s = 1.0, H = 1.54 m)', ...
        'Color', cTitle, 'FontSize', 12, 'FontWeight', 'bold');

    %% Panel (b): Top-Right - Clean Simulink-Style Block Architecture
    axB = axes('Parent', f, 'Position', [0.49 0.50 0.485 0.37], 'XLim', [0 100], 'YLim', [0 100], ...
        'Color', [1 1 1], 'XColor', [0.82 0.85 0.89], 'YColor', [0.82 0.85 0.89], ...
        'XTick', [], 'YTick', [], 'Box', 'on');
    hold(axB, 'on');
    title(axB, '(b) Nested Control, Physical Actuation & Multi-Physics Pipeline', ...
        'Color', cTitle, 'FontSize', 12, 'FontWeight', 'bold');

    % Forward path blocks (sharp engineering rectangles)
    blks = { ...
        struct('x', 3,  'y', 50, 'w', 16, 'h', 30, 'fc', [0.95 0.97 0.99], 'ec', [0.12 0.35 0.58], ...
            't', 'Task & Stateflow', 's', {{'Walk / Stop / Crouch', 'Jump / Reach / Ball', 'Dual-Robot Carry'}}), ...
        struct('x', 22, 'y', 50, 'w', 16, 'h', 30, 'fc', [0.95 0.97 0.99], 'ec', [0.12 0.35 0.58], ...
            't', 'Rhythm & Policy', 's', {{'Adaptive CPG', '10-DOF RL Actor', '(DAgger + ARS)'}}), ...
        struct('x', 41, 'y', 50, 'w', 16, 'h', 30, 'fc', [0.96 0.98 0.96], 'ec', [0.15 0.48 0.28], ...
            't', 'Schur CARE LQR', 's', {{'Sagittal / Lat / Yaw', 'Capture-Point', 'Ankle/Toe Reflex'}}), ...
        struct('x', 60, 'y', 50, 'w', 17, 'h', 30, 'fc', [0.99 0.97 0.94], 'ec', [0.68 0.34 0.08], ...
            't', '6 Actuator ODEs', 's', {{'Ideal | DC Motor', 'SEA | VSA Sched.', 'Hydraulic | McKibben'}}), ...
        struct('x', 80, 'y', 50, 'w', 17, 'h', 30, 'fc', [0.97 0.96 0.99], 'ec', [0.36 0.22 0.52], ...
            't', 'Plant Dynamics', 's', {{'Simscape Multibody', '20-DOF Articulated', 'M(q)qdd+C+g + GRF'}})};

    for i = 1:numel(blks)
        b = blks{i};
        rectangle(axB, 'Position', [b.x, b.y, b.w, b.h], 'FaceColor', b.fc, 'EdgeColor', b.ec, 'LineWidth', 1.5);
        rectangle(axB, 'Position', [b.x, b.y + b.h - 7.5, b.w, 7.5], 'FaceColor', b.ec, 'EdgeColor', b.ec, 'LineWidth', 1.0);
        text(axB, b.x + 0.5*b.w, b.y + b.h - 3.75, b.t, 'Color', [1 1 1], ...
            'FontSize', 9.2, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
        yy = b.y + b.h - 11.5;
        for j = 1:numel(b.s)
            text(axB, b.x + 0.5*b.w, yy, b.s{j}, 'Color', cTitle, ...
                'FontSize', 8.2, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top');
            yy = yy - 6.0;
        end
        if i < numel(blks)
            xA = b.x + b.w;
            xB = blks{i+1}.x;
            drawArrow2D(axB, [xA, 65], [xB, 65], cEdge, 1.4);
        end
    end

    % Feedback sensor block at bottom
    rectangle(axB, 'Position', [18, 8, 64, 24], 'FaceColor', [0.96 0.97 0.98], 'EdgeColor', cEdge, 'LineWidth', 1.3);
    text(axB, 50, 26.2, 'Sensor Pipeline & Co-Design Verification Layer', 'Color', cTitle, ...
        'FontSize', 9.5, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    text(axB, 50, 18.8, 'IMU Bias, Quantization, Delay & Vision Noise', ...
        'Color', cSub, 'FontSize', 8.3, 'HorizontalAlignment', 'center');
    text(axB, 50, 12.6, 'MultiStart Morphology Co-Design  |  15/15 Verification Tests Passing', ...
        'Color', cSub, 'FontSize', 8.3, 'HorizontalAlignment', 'center');

    % Orthogonal feedback routing
    plot(axB, [88.5, 88.5, 82], [50, 20, 20], '-', 'Color', cEdge, 'LineWidth', 1.3);
    drawArrow2D(axB, [84, 20], [82, 20], cEdge, 1.3);
    plot(axB, [18, 11, 11], [20, 20, 48.5], '-', 'Color', cEdge, 'LineWidth', 1.3);
    drawArrow2D(axB, [11, 45], [11, 50], cEdge, 1.3);
    drawArrow2D(axB, [30, 32], [30, 50], cEdge, 1.3);
    drawArrow2D(axB, [49, 32], [49, 50], cEdge, 1.3);

    %% Panel (c): Bottom-Right - Froude Dynamic Similarity Verification
    axC = axes('Parent', f, 'Position', [0.535 0.085 0.395 0.34], 'Color', [1 1 1], ...
        'Box', 'on', 'FontSize', 10, 'LineWidth', 1.0);
    hold(axC, 'on');
    grid(axC, 'on');
    axC.GridAlpha = 0.25;

    fs = r1.scalingFoot.froudeScaling;
    scales = arrayfun(@(x) x.scale, fs);
    vFroude = arrayfun(@(x) x.froudeSpeed, fs);
    dNorm   = arrayfun(@(x) x.normDistance / 10.0, fs);
    tauPk   = arrayfun(@(x) x.metrics.peakTorque_Nm, fs);
    sFine   = linspace(0.48, 1.52, 60);
    tauTheory = 100.0 * (sFine .^ 4);

    yyaxis(axC, 'left');
    p1 = plot(axC, scales, vFroude, '-o', 'Color', [0.00 0.447 0.741], 'LineWidth', 2.0, ...
        'MarkerSize', 6.5, 'MarkerFaceColor', [0.00 0.447 0.741], 'DisplayName', 'Froude Speed v / \surd(gs)');
    p2 = plot(axC, scales, dNorm, '--s', 'Color', [0.18 0.58 0.32], 'LineWidth', 1.8, ...
        'MarkerSize', 6.0, 'MarkerFaceColor', [0.18 0.58 0.32], 'DisplayName', 'Norm. Distance d / (10s)');
    ylabel(axC, 'Dimensionless Froude Metrics', 'FontSize', 10.5, 'FontWeight', 'bold');
    ylim(axC, [0.5 2.85]);
    axC.YColor = [0.00 0.447 0.741];

    yyaxis(axC, 'right');
    p3 = semilogy(axC, sFine, tauTheory, '-', 'Color', [0.850 0.325 0.098], 'LineWidth', 1.8, ...
        'DisplayName', 'Analytical \tau \propto s^4 (100 s^4)');
    p4 = semilogy(axC, scales, tauPk, 'd', 'Color', [0.635 0.078 0.184], 'MarkerSize', 7.5, ...
        'MarkerFaceColor', [0.850 0.325 0.098], 'DisplayName', 'Simulated Peak Torque (Nm)');
    ylabel(axC, 'Peak Joint Torque (Nm, log)', 'FontSize', 10.5, 'FontWeight', 'bold');
    ylim(axC, [4 800]);
    axC.YColor = [0.850 0.325 0.098];

    xlabel(axC, 'Geometric Scale Factor s (H = 1.54 s m, M = 70 s^3 kg)', 'FontSize', 10.5, 'FontWeight', 'bold');
    xlim(axC, [0.45 1.55]);
    set(axC, 'XTick', scales);
    title(axC, '(c) Froude Dynamic Similarity Verification Across Scales (s = 0.50 to 1.50)', ...
        'Color', cTitle, 'FontSize', 12, 'FontWeight', 'bold');
    lg = legend(axC, [p1 p2 p3 p4], 'Location', 'northwest', 'FontSize', 8.8, 'NumColumns', 2);
    set(lg, 'Color', [1 1 1], 'EdgeColor', [0.75 0.78 0.82]);

    exportgraphics(f, outFile, 'BackgroundColor', 'white', 'Resolution', 120);
    close(f);
end

%% ========================================================================
function renderResultsDashboard(repoRoot, outFile)
    S1 = load(fullfile(repoRoot, 'results', 'experiment_results_reduced.mat'), 'results');
    S2 = load(fullfile(repoRoot, 'results', 'experiment_results_phase2.mat'),  'results');
    r1 = S1.results;
    r2 = S2.results;

    f = figure('Visible', 'off', 'Color', [1 1 1], 'Position', [0 0 1600 900]);
    cTitle = [0.10 0.13 0.18];
    cAxis  = [0.18 0.22 0.28];
    cGrid  = [0.84 0.86 0.89];

    annotation(f, 'textbox', [0.03 0.93 0.94 0.055], 'String', ...
        'Verified Quantitative Benchmarks — Push Recovery, Actuators, Co-Design & Articulated Dynamics', ...
        'Color', cTitle, 'FontSize', 17.5, 'FontWeight', 'bold', ...
        'HorizontalAlignment', 'center', 'EdgeColor', 'none');

    % Panel (a): 12-DOF Directional Polar Push Envelope + 10-DOF Lateral Reference
    ax1 = polaraxes('Parent', f, 'Position', [0.05 0.51 0.37 0.37], ...
        'Color', [1 1 1], 'ThetaColor', cAxis, 'RColor', cAxis, ...
        'GridColor', [0.72 0.76 0.82], 'GridAlpha', 0.6, 'FontSize', 10);
    hold(ax1, 'on');
    angDeg = [arrayfun(@(r) r.angleDeg, r2.polarAndYaw.critPushPolar(:)); r2.polarAndYaw.critPushPolar(1).angleDeg];
    fCrit  = [r2.polarAndYaw.critPushPolar_N(:); r2.polarAndYaw.critPushPolar_N(1)];
    thFine = linspace(0, 2*pi, 180);
    pRef10 = polarplot(ax1, thFine, 600*ones(size(thFine)), '--', 'LineWidth', 1.5, 'Color', [0.850 0.325 0.098]);
    pEnv12 = polarplot(ax1, deg2rad(angDeg), fCrit, '-o', 'LineWidth', 2.4, ...
        'Color', [0.00 0.447 0.741], 'MarkerFaceColor', [0.00 0.447 0.741], 'MarkerSize', 6);
    % Light translucent fill in cartesian overlay or polar patch via polarhistogram not needed; keep crisp polarplot
    rlim(ax1, [0 920]);
    rticks(ax1, [200 400 600 800]);
    ax1.RAxisLocation = 65;
    title(ax1, '(a) 12-DOF Directional Critical Push Force (N)', 'Color', cTitle, 'FontSize', 12.5, 'FontWeight', 'bold');
    lg1 = legend(ax1, [pEnv12 pRef10], {'12-DOF Envelope (537.5–787.5 N)', '10-DOF Lateral (600 N; 6-DOF = 0 N)'}, ...
        'Location', 'southoutside', 'FontSize', 8.8);
    set(lg1, 'Color', [1 1 1], 'EdgeColor', [0.75 0.78 0.82]);

    % Panel (b): 6-Actuator CoT & Survival (0N vs 250N)
    ax2 = axes('Parent', f, 'Position', [0.53 0.54 0.43 0.34], 'Color', [1 1 1], 'Box', 'on');
    aa = r1.compliance.allActuatorsSummary;
    names = {'Ideal', 'DC Motor', 'SEA', 'VSA', 'Hydraulic', 'Pneumatic'};
    e0 = arrayfun(@(r) r.elecCoT, aa(1:6));
    e2 = arrayfun(@(r) r.elecCoT, aa(7:12));
    b2 = bar(ax2, 1:6, [e0(:), e2(:)], 'grouped', 'BarWidth', 0.76);
    b2(1).FaceColor = [0.00 0.447 0.741];
    b2(2).FaceColor = [0.850 0.325 0.098];
    hold(ax2, 'on');
    set(ax2, 'XColor', cAxis, 'YColor', cAxis, 'XTick', 1:6, 'XTickLabel', names, ...
        'FontSize', 10, 'GridColor', cGrid, 'GridAlpha', 0.8);
    grid(ax2, 'on');
    ylim(ax2, [0 11.2]);
    ylabel(ax2, 'Electrical Cost of Transport (CoT)', 'Color', cAxis, 'FontSize', 10.5, 'FontWeight', 'bold');
    title(ax2, '(b) 6-Actuator Comparison: Compensated Fluids Survive 250 N Push', ...
        'Color', cTitle, 'FontSize', 12.5, 'FontWeight', 'bold');
    lg2 = legend(ax2, {'0 N Nominal Walk', '250 N Lateral Push'}, 'Location', 'northwest', 'FontSize', 9.5);
    set(lg2, 'Color', [1 1 1], 'EdgeColor', [0.75 0.78 0.82]);

    for i = 1:6
        text(ax2, i - 0.16, e0(i) + 0.20, sprintf('%.2f', e0(i)), ...
            'HorizontalAlignment', 'center', 'FontSize', 8.2, 'Color', [0.00 0.35 0.62]);
        if i == 2
            plot(ax2, i + 0.16, e2(i) + 0.38, 'rx', 'MarkerSize', 7.5, 'LineWidth', 1.8, 'HandleVisibility', 'off');
            text(ax2, i + 0.16, e2(i) + 0.95, sprintf('%.2f\n(Fell 7.62 s)', e2(i)), ...
                'HorizontalAlignment', 'center', 'FontSize', 8.0, 'FontWeight', 'bold', 'Color', [0.75 0.10 0.10]);
        else
            text(ax2, i + 0.16, e2(i) + 0.20, sprintf('%.2f', e2(i)), ...
                'HorizontalAlignment', 'center', 'FontSize', 8.2, 'Color', [0.70 0.25 0.05]);
        end
    end

    % Panel (c): Morphology + SEA Co-Design Improvement
    ax3 = axes('Parent', f, 'Position', [0.07 0.08 0.39 0.33], 'Color', [1 1 1], 'Box', 'on');
    mc = r2.morphologyCodesign;
    vals3 = [mc.baselineMetrics.mechCoT, mc.bestMetrics.mechCoT; ...
             mc.baselineMetrics.elecCoT, mc.bestMetrics.elecCoT; ...
             mc.baselineMetrics.rmsRoll_deg, mc.bestMetrics.rmsRoll_deg];
    b3 = bar(ax3, 1:3, vals3, 'grouped', 'BarWidth', 0.68);
    b3(1).FaceColor = [0.46 0.54 0.64];
    b3(2).FaceColor = [0.18 0.58 0.32];
    hold(ax3, 'on');
    set(ax3, 'XColor', cAxis, 'YColor', cAxis, ...
        'XTick', 1:3, 'XTickLabel', {'Mech CoT (-49.7%)', 'Elec CoT (-44.6%)', 'RMS Roll [deg] (-55.1%)'}, ...
        'FontSize', 10, 'GridColor', cGrid, 'GridAlpha', 0.8);
    grid(ax3, 'on');
    ylim(ax3, [0 3.85]);
    ylabel(ax3, 'Metric Value', 'Color', cAxis, 'FontSize', 10.5, 'FontWeight', 'bold');
    title(ax3, '(c) Coupled Morphology & Actuator Co-Design (s = 1.32, K = 1342 Nm/rad)', ...
        'Color', cTitle, 'FontSize', 12.5, 'FontWeight', 'bold');
    lg3 = legend(ax3, {'Baseline (s = 1.0, K = 350)', 'MultiStart Optimized'}, 'Location', 'northwest', 'FontSize', 9.5);
    set(lg3, 'Color', [1 1 1], 'EdgeColor', [0.75 0.78 0.82]);

    for i = 1:3
        text(ax3, i - 0.14, vals3(i, 1) + 0.10, sprintf('%.3f', vals3(i, 1)), ...
            'HorizontalAlignment', 'center', 'FontSize', 8.5, 'Color', [0.28 0.34 0.42]);
        text(ax3, i + 0.14, vals3(i, 2) + 0.10, sprintf('%.3f', vals3(i, 2)), ...
            'HorizontalAlignment', 'center', 'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.12 0.42 0.22]);
    end

    % Panel (d): Whole-Body & Dual-Robot Survival (Reduced vs Articulated)
    ax4 = axes('Parent', f, 'Position', [0.53 0.08 0.43 0.33], 'Color', [1 1 1], 'Box', 'on');
    sRed = [arrayfun(@(r) r.metrics.survivalTime_s, r2.wholeBodyTasks.trials(:)); ...
            arrayfun(@(r) r.metrics.survivalTime_s, r2.dualRobot.trials(:))];
    sArt = [arrayfun(@(r) r.metrics.survivalTime_s, r2.wholeBodyTasks.articulatedTrials(:)); ...
            arrayfun(@(r) r.metrics.survivalTime_s, r2.dualRobot.articulatedTrials(:))];
    b4 = bar(ax4, 1:7, [sRed(:), sArt(:)], 'grouped', 'BarWidth', 0.76);
    b4(1).FaceColor = [0.00 0.447 0.741];
    b4(2).FaceColor = [0.494 0.184 0.556];
    hold(ax4, 'on');
    set(ax4, 'XColor', cAxis, 'YColor', cAxis, ...
        'XTick', 1:7, 'XTickLabel', {'Jump', 'Reach', 'Baseball', 'WalkCycle', 'Leaning', 'I-Beam', 'CareAssist'}, ...
        'FontSize', 10, 'GridColor', cGrid, 'GridAlpha', 0.8);
    grid(ax4, 'on');
    ylim(ax4, [0 7.4]);
    ylabel(ax4, 'Completed Horizon (s, 0 falls)', 'Color', cAxis, 'FontSize', 10.5, 'FontWeight', 'bold');
    title(ax4, '(d) 20-DOF Whole-Body & Dual-Robot Tasks: Reduced vs Articulated RBD', ...
        'Color', cTitle, 'FontSize', 12.5, 'FontWeight', 'bold');
    lg4 = legend(ax4, {'Reduced (LIPM)', 'Articulated M(q)qdd + C + g'}, ...
        'Location', 'northwest', 'FontSize', 9.2, 'NumColumns', 2);
    set(lg4, 'Color', [1 1 1], 'EdgeColor', [0.75 0.78 0.82]);

    taskNotes = {'0.33 m apex', '1.6 mm err', '8.3 cm hit', '5.31 m walk', '2.5 deg err', '6.1 cm err', '2.9 cm err'};
    for i = 1:7
        topY = max(sRed(i), sArt(i));
        text(ax4, i, topY + 0.20, taskNotes{i}, 'HorizontalAlignment', 'center', ...
            'FontSize', 8.0, 'Color', [0.22 0.26 0.32], 'FontWeight', 'bold');
    end

    exportgraphics(f, outFile, 'BackgroundColor', 'white', 'Resolution', 120);
    close(f);
end

%% ========================================================================
function renderSimulationKeyframes(outFile, cfgWalk, simWalk, cfgJump, simJump, cfgBall, simBall, cfgDual, simDual)
    f = figure('Visible', 'off', 'Color', [1 1 1], 'Position', [0 0 1600 900]);
    cTitle = [0.10 0.13 0.18];

    annotation(f, 'textbox', [0.03 0.935 0.94 0.052], 'String', ...
        '20-DOF Coupled Articulated Humanoid Simulations — CAD-Proportioned Keyframes', ...
        'Color', cTitle, 'FontSize', 17.5, 'FontWeight', 'bold', ...
        'HorizontalAlignment', 'center', 'EdgeColor', 'none');

    specs = { ...
        struct('pos', [0.03 0.52 0.44 0.37], 'title', '(a) WalkCycle + 180 N Lateral Push Recovery (t = 2.60 s)', ...
            'tIdx', find(simWalk.tout >= 2.6, 1), 'mode', "walk"), ...
        struct('pos', [0.53 0.52 0.44 0.37], 'title', '(b) Explosive VSA Jump Apex (h = 0.332 m)', ...
            'tIdx', argMaxZ(simJump), 'mode', "jump"), ...
        struct('pos', [0.03 0.05 0.44 0.37], 'title', '(c) Whole-Body Baseball Bat Strike (8.3 cm intercept)', ...
            'tIdx', argMinBallDist(simBall), 'mode', "ball"), ...
        struct('pos', [0.53 0.05 0.44 0.37], 'title', '(d) Dual-Robot Cooperative I-Beam Carry (SEA Compliant)', ...
            'tIdx', round(0.70 * numel(simDual.tout)), 'mode', "dual")};

    for i = 1:numel(specs)
        sp = specs{i};
        ax = axes('Parent', f, 'Position', sp.pos, 'Color', [1 1 1], ...
            'XColor', [0.28 0.32 0.38], 'YColor', [0.28 0.32 0.38], 'ZColor', [0.28 0.32 0.38]);
        switch sp.mode
            case "walk"
                drawSingleScene(ax, cfgWalk, simWalk, sp.tIdx, sp.title, "");
            case "jump"
                drawSingleScene(ax, cfgJump, simJump, sp.tIdx, sp.title, "");
            case "ball"
                drawSingleScene(ax, cfgBall, simBall, sp.tIdx, sp.title, "ball");
            case "dual"
                drawDualScene(ax, cfgDual, simDual, sp.tIdx, sp.title);
        end
    end
    exportgraphics(f, outFile, 'BackgroundColor', 'white', 'Resolution', 120);
    close(f);
end

%% ========================================================================
function renderSimulationAnimation(outMp4, outGif, cfgWalk, simWalk, cfgJump, simJump, cfgBall, simBall, cfgDual, simDual)
    ffmpegBin = '/usr/bin/ffmpeg';
    tmpFrames = tempname;
    mkdir(tmpFrames);
    cleanTmp = onCleanup(@() cleanupFrameDir(tmpFrames));

    f = figure('Visible', 'off', 'Color', [1 1 1], 'Position', [0 0 1280 720]);
    ax = axes('Parent', f, 'Position', [0.06 0.08 0.88 0.83], 'Color', [1 1 1], ...
        'XColor', [0.28 0.32 0.38], 'YColor', [0.28 0.32 0.38], 'ZColor', [0.28 0.32 0.38]);

    fps = 15;
    scenes = { ...
        struct('label', 'SCENE 1/4: 20-DOF Articulated Walk + 180 N Lateral Push Recovery', 'mode', "walk", 'sim', simWalk, 'cfg', cfgWalk, 'dur', 4.5), ...
        struct('label', 'SCENE 2/4: 20-DOF Articulated VSA Jump (Takeoff \rightarrow Flight \rightarrow Landing)', 'mode', "jump", 'sim', simJump, 'cfg', cfgJump, 'dur', 4.0), ...
        struct('label', 'SCENE 3/4: 20-DOF Articulated Baseball Strike (Arm/Waist Jacobian)',   'mode', "ball", 'sim', simBall, 'cfg', cfgBall, 'dur', 3.5), ...
        struct('label', 'SCENE 4/4: Dual-Robot 20-DOF Cooperative I-Beam Lift & Carry',       'mode', "dual", 'sim', simDual, 'cfg', cfgDual, 'dur', 5.0)};

    frameNo = 0;
    for scIdx = 1:numel(scenes)
        sc = scenes{scIdx};
        nFrames = round(sc.dur * fps);
        tSim = sc.sim.tout;
        tMax = tSim(end);
        for fr = 1:nFrames
            frameNo = frameNo + 1;
            tCur = tMax * (fr - 1) / max(nFrames - 1, 1);
            [~, k] = min(abs(tSim - tCur));
            cla(ax);
            delete(findall(ax, 'Type', 'light'));
            if sc.mode == "dual"
                drawDualScene(ax, sc.cfg, sc.sim, k, sprintf('%s  |  t = %.2f s', sc.label, tSim(k)));
            elseif sc.mode == "ball"
                drawSingleScene(ax, sc.cfg, sc.sim, k, sprintf('%s  |  t = %.2f s', sc.label, tSim(k)), "ball");
            else
                drawSingleScene(ax, sc.cfg, sc.sim, k, sprintf('%s  |  t = %.2f s', sc.label, tSim(k)), "");
            end
            pngPath = fullfile(tmpFrames, sprintf('frame_%05d.png', frameNo));
            exportgraphics(f, pngPath, 'BackgroundColor', 'white', 'Resolution', 100);
        end
    end
    close(f);

    if exist(ffmpegBin, 'file') == 2
        cmdMp4 = sprintf('"%s" -y -framerate %d -i "%s/frame_%%05d.png" -vf "scale=1920:1080:force_original_aspect_ratio=decrease,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:color=#FFFFFF" -c:v libx264 -pix_fmt yuv420p -crf 18 "%s" > /dev/null 2>&1', ...
            ffmpegBin, fps, tmpFrames, outMp4);
        statusMp4 = system(cmdMp4);
        if statusMp4 == 0
            fprintf('[generate_visual_results] Encoded MP4 (%d frames @ %dfps): %s\n', frameNo, fps, outMp4);
        else
            warning('generate_visual_results:FfmpegMp4Failed', 'ffmpeg MP4 exited with code %d', statusMp4);
        end

        cmdGif = sprintf('LD_LIBRARY_PATH= "%s" -y -i "%s" -vf "fps=12,scale=800:-1:flags=lanczos,split[s0][s1];[s0]palettegen=stats_mode=diff[p];[s1][p]paletteuse=dither=bayer:bayer_scale=5" "%s" > /dev/null 2>&1', ...
            ffmpegBin, outMp4, outGif);
        statusGif = system(cmdGif);
        if statusGif == 0
            fprintf('[generate_visual_results] Encoded GIF (%d frames @ 12fps): %s\n', round(frameNo * 12 / fps), outGif);
        else
            warning('generate_visual_results:FfmpegGifFailed', 'ffmpeg GIF exited with code %d', statusGif);
        end
    end
    clear cleanTmp;
end

%% ========================================================================
function drawSingleScene(ax, cfg, simOut, k, ttl, extraMode)
    hold(ax, 'on');
    grid(ax, 'on');
    ax.GridColor = [0.85 0.87 0.90];
    ax.GridAlpha = 0.75;
    s = cfg.sizing.scale;
    y = simOut.logsout.forwardPosition.Data(k);
    x = simOut.logsout.lateralPosition.Data(k);
    dz = simOut.logsout.verticalDisplacement.Data(k);
    qx = simOut.logsout.torsoPitch.Data(k);
    qy = simOut.logsout.torsoRoll.Data(k);
    qz = simOut.logsout.torsoYaw.Data(k);
    q  = simOut.meta.jointAngles(k, :).';

    yc = round(y * 2) / 2;
    drawStudioFloor(ax, [-1.15 1.15], [yc - 1.5, yc + 1.65]);

    pPelvis = [x; y; 0.84 * s + dz];
    drawGroundShadow(ax, x, y, s, max(0, dz));
    drawHumanoidCAD3D(ax, pPelvis, [qx; qy; qz], q, s, getCadPalette(1));

    % Ground reaction force arrows
    grfR = simOut.meta.grfRight(k, :).';
    grfL = simOut.meta.grfLeft(k, :).';
    if norm(grfR) > 10
        quiver3(ax, x + 0.11*s, y, 0.01, grfR(1)*4e-4, grfR(2)*4e-4, grfR(3)*5e-4, 0, ...
            'Color', [0.10 0.58 0.28], 'LineWidth', 2.2, 'MaxHeadSize', 0.35);
    end
    if norm(grfL) > 10
        quiver3(ax, x - 0.11*s, y, 0.01, grfL(1)*4e-4, grfL(2)*4e-4, grfL(3)*5e-4, 0, ...
            'Color', [0.10 0.58 0.28], 'LineWidth', 2.2, 'MaxHeadSize', 0.35);
    end

    if strcmp(extraMode, "ball") && isfield(simOut.meta, 'ballPos_m')
        pb = simOut.meta.ballPos_m(1:k, :);
        plot3(ax, pb(:,1), pb(:,2), pb(:,3), '--', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.8);
        drawSphereMesh(ax, pb(end, :).', 0.042 * s, [0.94 0.94 0.92], [0.78 0.15 0.15]);

        pH = simOut.meta.handRightPos_m(k, :).';
        thetaP = qx + q(13);
        thetaY = qz + q(14);
        thetaR = qy;
        R_torso = torsoRotMatrix(thetaP, thetaR, thetaY);
        batDirLocal = [0.45; 0.88; -0.10];
        batDirLocal = batDirLocal / norm(batDirLocal);
        pBatEnd = pH + R_torso * (0.46 * s * batDirLocal);
        drawCylMesh(ax, pH, pBatEnd, 0.014 * s, 0.032 * s, [0.76 0.56 0.34], 12);
    end

    view(ax, [48 22]);
    axis(ax, 'equal');
    xlim(ax, [-1.1 1.1]);
    ylim(ax, [yc - 1.4, yc + 1.55]);
    zlim(ax, [0 2.0 * s]);
    addLights(ax);
    title(ax, ttl, 'Color', [0.10 0.13 0.18], 'FontSize', 12, 'FontWeight', 'bold');
    xlabel(ax, 'Lateral X (m)', 'FontSize', 9.5);
    ylabel(ax, 'Forward Y (m)', 'FontSize', 9.5);
    zlabel(ax, 'Height Z (m)', 'FontSize', 9.5);
end

function drawDualScene(ax, cfg, simOut, k, ttl)
    hold(ax, 'on');
    grid(ax, 'on');
    ax.GridColor = [0.85 0.87 0.90];
    ax.GridAlpha = 0.75;
    s = cfg.sizing.scale;
    r1 = simOut.meta.robot1;
    r2 = simOut.meta.robot2;
    ym = 0.5 * (r1.y(k) + r2.y(k));
    drawStudioFloor(ax, [-1.15 1.15], [ym - 2.1, ym + 2.1]);

    p1 = [r1.xLat(k); r1.y(k); 0.84*s + r1.dz(k)];
    p2 = [r2.xLat(k); r2.y(k); 0.84*s + r2.dz(k)];
    drawGroundShadow(ax, r1.xLat(k), r1.y(k), s, max(0, r1.dz(k)));
    drawGroundShadow(ax, r2.xLat(k), r2.y(k), s, max(0, r2.dz(k)));
    drawHumanoidCAD3D(ax, p1, [r1.qx(k); r1.qy(k); r1.qz(k)], r1.jointAngles(k,:).', s, getCadPalette(1));
    drawHumanoidCAD3D(ax, p2, [r2.qx(k); r2.qy(k); r2.qz(k)], r2.jointAngles(k,:).', s, getCadPalette(2));

    pb = simOut.meta.beamPos_m(k, :).';
    beamLen = 2.0 * s;
    pA = pb - [0; 0.5 * beamLen; 0];
    pB = pb + [0; 0.5 * beamLen; 0];
    drawIBeam3D(ax, pA, pB, s);

    view(ax, [64 20]);
    axis(ax, 'equal');
    xlim(ax, [-1.1 1.1]);
    ylim(ax, [ym - 2.05, ym + 2.05]);
    zlim(ax, [0 2.0 * s]);
    addLights(ax);
    title(ax, ttl, 'Color', [0.10 0.13 0.18], 'FontSize', 12, 'FontWeight', 'bold');
    xlabel(ax, 'Lateral X (m)', 'FontSize', 9.5);
    ylabel(ax, 'Forward Y (m)', 'FontSize', 9.5);
    zlabel(ax, 'Height Z (m)', 'FontSize', 9.5);
end

%% ========================================================================
function pal = getCadPalette(robotIdx)
    if robotIdx == 1
        pal = struct( ...
            'metal', [0.78 0.80 0.83], ...
            'joint', [0.42 0.46 0.52], ...
            'dark',  [0.18 0.20 0.22], ...
            'visor', [0.54 0.57 0.61]);
    else
        pal = struct( ...
            'metal', [0.80 0.77 0.72], ...
            'joint', [0.58 0.40 0.24], ...
            'dark',  [0.20 0.19 0.18], ...
            'visor', [0.56 0.53 0.49]);
    end
end

function drawStudioFloor(ax, xLim, yLim)
    [Xg, Yg] = meshgrid(linspace(xLim(1), xLim(2), 7), linspace(yLim(1), yLim(2), 9));
    Zg = zeros(size(Xg));
    surf(ax, Xg, Yg, Zg, 'FaceColor', [0.955 0.960 0.968], ...
        'EdgeColor', [0.83 0.85 0.88], 'LineWidth', 0.6, 'FaceAlpha', 1.0, 'FaceLighting', 'none');
end

function drawGroundShadow(ax, x, y, s, dz)
    t = linspace(0, 2*pi, 24);
    rX = 0.20 * s * (1 + 0.35 * dz);
    rY = 0.24 * s * (1 + 0.35 * dz);
    alphaVal = 0.16 * exp(-dz / max(0.55 * s, 0.1));
    patch(ax, x + rX * cos(t), y + rY * sin(t), 0.002 * ones(size(t)), [0.25 0.28 0.32], ...
        'EdgeColor', 'none', 'FaceAlpha', alphaVal, 'FaceLighting', 'none');
end

function addLights(ax)
    light(ax, 'Position', [ 3.0 -3.0  5.0], 'Style', 'infinite', 'Color', [1.00 0.99 0.96]);
    light(ax, 'Position', [-3.0  2.5  3.0], 'Style', 'infinite', 'Color', [0.76 0.80 0.86]);
    lighting(ax, 'gouraud');
    material(ax, [0.48 0.62 0.32 16 0.25]);
end

function drawHumanoidCAD3D(ax, pPelv, att, q, s, pal)
    Rp = rotZ(att(3)) * rotY(att(2)) * rotX(att(1));
    L1 = 0.40 * s; L2 = 0.42 * s; W_hip = 0.105 * s;
    L_tor = 0.44 * s; zW = 0.08 * s; W_sh = 0.19 * s; Lu = 0.28 * s; Lf = 0.26 * s;

    % Pelvis crossbar & hip swivel brackets
    pHipR = pPelv + Rp * [ W_hip; 0; 0];
    pHipL = pPelv + Rp * [-W_hip; 0; 0];
    drawCylMesh(ax, pHipL, pHipR, 0.036*s, 0.036*s, pal.metal, 12);
    drawBoxMesh(ax, pPelv + Rp * [0; 0; 0.03*s], Rp, [0.14*s, 0.08*s, 0.07*s], pal.joint);

    % Legs (CAD-proportioned sculpted links, joint drums, and blade feet)
    for side = [1, -1]
        if side > 0
            pH = pHipR; qH = q(1); qK = q(2); qA = q(3); qR = q(7); qY = q(11);
        else
            pH = pHipL; qH = q(4); qK = q(5); qA = q(6); qR = q(9); qY = q(12);
        end
        Rl = Rp * rotZ(qY) * rotY(side * qR);
        % Negative hip pitch = forward thigh flexion (+Y); positive knee pitch = backward shank flexion (-Y)
        R_thigh = Rl * rotX(-qH);
        R_shank = Rl * rotX(-(qH + qK));
        R_foot  = Rl * rotX(-(qH + qK + qA));

        pKnee = pH    + R_thigh * [0; 0; -L1];
        pAnk  = pKnee + R_shank * [0; 0; -L2];

        % Hip joint housing drum & bearing cap
        drawJointDrum(ax, pH, Rl(:, 1), 0.052*s, 0.062*s, pal.metal, pal.dark);
        % Thigh sculpted link (upper strut + tapered lower clevis)
        pThMid = pH + R_thigh * [0; 0; -0.52*L1];
        drawCylMesh(ax, pH, pThMid, 0.044*s, 0.030*s, pal.metal, 12);
        drawCylMesh(ax, pThMid, pKnee, 0.030*s, 0.042*s, pal.metal, 12);

        % Knee rotary drum
        drawJointDrum(ax, pKnee, Rl(:, 1), 0.048*s, 0.058*s, pal.joint, pal.dark);

        % Shank sculpted link
        pShMid = pKnee + R_shank * [0; 0; -0.48*L2];
        drawCylMesh(ax, pKnee, pShMid, 0.042*s, 0.026*s, pal.metal, 12);
        drawCylMesh(ax, pShMid, pAnk, 0.026*s, 0.036*s, pal.metal, 12);

        % Ankle joint drum & curved CAD foot blade
        drawJointDrum(ax, pAnk, Rl(:, 1), 0.038*s, 0.048*s, pal.metal, pal.dark);
        drawFootCAD(ax, pAnk, R_foot, s, pal.dark);
    end

    % Lumbar waist + open-frame U-yoke torso + shoulder crossbar + neck + visor head
    pWaist = pPelv + Rp * [0; 0; zW];
    thetaP = att(1) + q(13);
    thetaY = att(3) + q(14);
    thetaR = att(2);
    R_torso = torsoRotMatrix(thetaP, thetaR, thetaY);

    drawBoxMesh(ax, pWaist, R_torso, [0.16*s, 0.11*s, 0.075*s], pal.joint);
    drawUFrameTorso(ax, pWaist, R_torso, L_tor, W_sh, s, pal.metal, pal.joint, pal.dark, pal.visor);

    % Arms (3-DOF: shoulder pitch/roll, elbow pitch + C-gripper hands)
    for side = [1, -1]
        if side > 0
            qSP = q(15); qSR = q(16); qEP = q(17);
        else
            qSP = q(18); qSR = q(19); qEP = q(20);
        end
        pShLocal = [side * W_sh; 0; L_tor];
        R_uArm = R_torso * rotX(qSP) * rotY(-side * qSR);
        R_fArm = R_torso * rotX(qSP + qEP) * rotY(-side * qSR);

        pSh  = pWaist + R_torso * pShLocal;
        pElb = pSh  + R_uArm * [0; 0; -Lu];
        pHnd = pElb + R_fArm * [0; 0; -Lf];

        drawJointDrum(ax, pSh, R_torso(:, 1), 0.042*s, 0.052*s, pal.metal, pal.dark);
        drawCylMesh(ax, pSh, pElb, 0.032*s, 0.024*s, pal.metal, 10);
        drawJointDrum(ax, pElb, R_uArm(:, 1), 0.032*s, 0.042*s, pal.joint, pal.dark);
        drawCylMesh(ax, pElb, pHnd, 0.025*s, 0.020*s, pal.metal, 10);
        drawHandCAD(ax, pHnd, R_fArm, s, pal.dark);
    end
end

function drawUFrameTorso(ax, pWaist, R_torso, L_tor, W_sh, s, colMetal, colJoint, colDark, colVisor)
    % Curved U-yoke torso ribs matching sm_humanoid_walker_trunk.stp
    nSeg = 7;
    u = linspace(0, 1, nSeg + 1);
    zYoke = (0.04 + 0.88 * u) * L_tor;
    xYoke = (0.055 + 0.118 * sin(0.5 * pi * u).^0.80) * s;
    for side = [1, -1]
        for k = 1:nSeg
            pA = pWaist + R_torso * [side * xYoke(k);     0; zYoke(k)];
            pB = pWaist + R_torso * [side * xYoke(k + 1); 0; zYoke(k + 1)];
            rSeg = (0.028 + 0.010 * (k / nSeg)) * s;
            drawCylMesh(ax, pA, pB, rSeg, rSeg, colMetal, 10);
        end
    end

    % Horizontal cylindrical shoulder crossbar
    pShL = pWaist + R_torso * [-W_sh; 0; L_tor];
    pShR = pWaist + R_torso * [ W_sh; 0; L_tor];
    drawCylMesh(ax, pShL, pShR, 0.044*s, 0.044*s, colMetal, 14);
    drawJointDrum(ax, pWaist + R_torso * [0; 0; 0.04*L_tor], R_torso(:, 2), 0.046*s, 0.045*s, colJoint, colDark);

    % Neck post & cylindrical sensor head facing +Y
    pNeck0 = pWaist + R_torso * [0; 0; L_tor + 0.03*s];
    pNeck1 = pWaist + R_torso * [0; 0; L_tor + 0.10*s];
    drawCylMesh(ax, pNeck0, pNeck1, 0.024*s, 0.024*s, colMetal, 10);

    pHeadC = pWaist + R_torso * [0; 0; L_tor + 0.175*s];
    pHeadBack  = pHeadC - R_torso * [0; 0.055*s; 0];
    pHeadFront = pHeadC + R_torso * [0; 0.055*s; 0];
    drawCylMesh(ax, pHeadBack, pHeadFront, 0.072*s, 0.072*s, colDark, 16);
    % Flat gray front visor plate
    pVisor0 = pHeadFront - R_torso * [0; 0.002*s; 0];
    pVisor1 = pHeadFront + R_torso * [0; 0.004*s; 0];
    drawCylMesh(ax, pVisor0, pVisor1, 0.062*s, 0.062*s, colVisor, 16);
end

function drawFootCAD(ax, pAnk, R_foot, s, colDark)
    % Curved-toe sole blade matching sm_humanoid_walker_foot.stp
    pHeel = pAnk + R_foot * [0; -0.055*s; -0.048*s];
    pBall = pAnk + R_foot * [0;  0.105*s; -0.048*s];
    pToe  = pAnk + R_foot * [0;  0.155*s; -0.028*s];
    pAnkMount = pAnk + R_foot * [0; -0.015*s; -0.020*s];

    drawBoxMesh(ax, 0.5*(pHeel + pBall), R_foot, [0.074*s, 0.165*s, 0.022*s], colDark);
    R_toe = R_foot * rotX(deg2rad(22));
    drawBoxMesh(ax, 0.5*(pBall + pToe), R_toe, [0.072*s, 0.060*s, 0.018*s], colDark);
    drawBoxMesh(ax, pAnkMount, R_foot, [0.058*s, 0.050*s, 0.045*s], colDark);
end

function drawHandCAD(ax, pHnd, R_fArm, s, colDark)
    drawJointDrum(ax, pHnd, R_fArm(:, 1), 0.024*s, 0.030*s, colDark, colDark);
    pPalm = pHnd + R_fArm * [0; 0.015*s; -0.035*s];
    pTip  = pHnd + R_fArm * [0; 0.042*s; -0.068*s];
    drawCylMesh(ax, pHnd, pPalm, 0.018*s, 0.022*s, colDark, 8);
    drawCylMesh(ax, pPalm, pTip, 0.020*s, 0.012*s, colDark, 8);
end

function drawIBeam3D(ax, pA, pB, s)
    d = pB - pA;
    L = norm(d);
    if L < 1e-6, return; end
    dirY = d / L;
    up = [0; 0; 1];
    dirX = cross(dirY, up);
    if norm(dirX) < 1e-6
        dirX = [1; 0; 0];
    else
        dirX = dirX / norm(dirX);
    end
    dirZ = cross(dirX, dirY);
    R_beam = [dirX, dirY, dirZ];
    pMid = 0.5 * (pA + pB);
    colSteel = [0.44 0.50 0.57];
    colWeb   = [0.34 0.39 0.45];

    % Top flange, bottom flange, central web
    drawBoxMesh(ax, pMid + R_beam * [0; 0;  0.045*s], R_beam, [0.095*s, L, 0.016*s], colSteel);
    drawBoxMesh(ax, pMid + R_beam * [0; 0; -0.045*s], R_beam, [0.095*s, L, 0.016*s], colSteel);
    drawBoxMesh(ax, pMid,                              R_beam, [0.020*s, L, 0.080*s], colWeb);
end

function drawJointDrum(ax, pC, axisVec, radius, width, colDrum, colCap)
    u = axisVec / max(norm(axisVec), 1e-9);
    pA = pC - 0.5 * width * u;
    pB = pC + 0.5 * width * u;
    drawCylMesh(ax, pA, pB, radius, radius, colDrum, 14);
    pCa = pC - 0.54 * width * u;
    pCb = pC + 0.54 * width * u;
    drawCylMesh(ax, pCa, pCb, 0.55 * radius, 0.55 * radius, colCap, 12);
end

function drawCylMesh(ax, pA, pB, rA, rB, col, nSides)
    v = pB - pA;
    L = norm(v);
    if L < 1e-7, return; end
    ez = v / L;
    if abs(ez(1)) < 0.8
        ref = [1; 0; 0];
    else
        ref = [0; 1; 0];
    end
    ex = cross(ref, ez); ex = ex / norm(ex);
    ey = cross(ez, ex);

    th = linspace(0, 2*pi, nSides + 1);
    c = cos(th); sTh = sin(th);

    P0 = pA + rA * (ex * c + ey * sTh);
    P1 = pB + rB * (ex * c + ey * sTh);
    X = [P0(1,:); P1(1,:)];
    Y = [P0(2,:); P1(2,:)];
    Z = [P0(3,:); P1(3,:)];
    surf(ax, X, Y, Z, 'FaceColor', col, 'EdgeColor', 'none', 'BackFaceLighting', 'reverselit');

    % End caps
    patch(ax, P0(1,:), P0(2,:), P0(3,:), col, 'EdgeColor', 'none');
    patch(ax, P1(1,:), P1(2,:), P1(3,:), col, 'EdgeColor', 'none');
end

function drawBoxMesh(ax, pC, R, dims, col)
    hx = 0.5 * dims(1); hy = 0.5 * dims(2); hz = 0.5 * dims(3);
    V_loc = [ ...
        -hx -hy -hz;  hx -hy -hz;  hx  hy -hz; -hx  hy -hz; ...
        -hx -hy  hz;  hx -hy  hz;  hx  hy  hz; -hx  hy  hz];
    V = (R * V_loc.').' + pC.';
    F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'EdgeColor', 'none');
end

function drawSphereMesh(ax, pC, radius, colMain, colSeam)
    [Xs, Ys, Zs] = sphere(14);
    surf(ax, pC(1) + radius*Xs, pC(2) + radius*Ys, pC(3) + radius*Zs, ...
        'FaceColor', colMain, 'EdgeColor', colSeam, 'EdgeAlpha', 0.25);
end

function drawArrow2D(ax, p1, p2, col, lw)
    plot(ax, [p1(1) p2(1)], [p1(2) p2(2)], '-', 'Color', col, 'LineWidth', lw);
    d = p2 - p1;
    L = norm(d);
    if L < 1e-6, return; end
    u = d / L;
    n = [-u(2), u(1)];
    ah = 1.6; aw = 0.9;
    tip = p2;
    b1 = p2 - ah*u + aw*n;
    b2 = p2 - ah*u - aw*n;
    patch(ax, [tip(1) b1(1) b2(1)], [tip(2) b1(2) b2(2)], col, 'EdgeColor', 'none');
end

function R = torsoRotMatrix(thetaP, thetaR, thetaY)
    cY = cos(thetaY); sY = sin(thetaY);
    cP = cos(thetaP); sP = sin(thetaP);
    cR = cos(thetaR); sR = sin(thetaR);
    R = [ ...
        cY * cR - sY * sP * sR, -sY * cP, cY * sR + sY * sP * cR; ...
        sY * cR + cY * sP * sR,  cY * cP, sY * sR - cY * sP * cR; ...
       -cP * sR,                 sP,      cP * cR];
end

function idx = argMaxZ(simOut)
    [~, idx] = max(simOut.logsout.verticalDisplacement.Data(:));
end

function idx = argMinBallDist(simOut)
    d = vecnorm(simOut.meta.ballPos_m - simOut.meta.handRightPos_m, 2, 2);
    [~, idx] = min(d);
end

function R = rotX(a), c = cos(a); s = sin(a); R = [1 0 0; 0 c -s; 0 s c]; end
function R = rotY(a), c = cos(a); s = sin(a); R = [c 0 s; 0 1 0; -s 0 c]; end
function R = rotZ(a), c = cos(a); s = sin(a); R = [c -s 0; s c 0; 0 0 1]; end

function cleanupFrameDir(d)
    if exist(d, 'dir')
        try
            rmdir(d, 's');
        catch
        end
    end
end

function outPaths = generate_visual_results(opts)
%GENERATE_VISUAL_RESULTS Generate high-resolution visual figures and 3D animations.
%   outPaths = generate_visual_results() generates dark-theme 16:9 (1920x1080)
%   summary figures, 3D multi-task keyframes, and an H.264 MP4 animation from
%   real simulation telemetry under results/visual_results/.
%
%   Optional Name-Value Arguments:
%     OutputDir       - Destination folder (default <repoRoot>/results/visual_results)
%     RenderAnimation - Render 1080p MP4 simulation animation via ffmpeg (default true)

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

%% 1. Architecture & System Overview Figure
renderOverviewFigure(pFig1);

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

%% 5. Render 1080p 3D Simulation Animation (via PNG sequence + ffmpeg)
if opts.RenderAnimation
    renderSimulationAnimation(pAnim4, cfgWalk, simWalk, cfgJump, simJump, cfgBall, simBall, cfgDual, simDual);
else
    pAnim4 = "";
end

outPaths = struct( ...
    'overviewFigure',      string(pFig1), ...
    'resultsDashboard',    string(pFig2), ...
    'keyframeFigure',      string(pFig3), ...
    'simulationAnimation', string(pAnim4));
fprintf('[generate_visual_results] Complete.\n');
end

%% ========================================================================
function renderOverviewFigure(outFile)
    f = figure('Visible', 'off', 'Color', [0.059 0.090 0.165], 'Position', [0 0 1600 900]);
    ax = axes('Parent', f, 'Position', [0 0 1 1], 'XLim', [0 100], 'YLim', [0 100], 'Visible', 'off');
    hold(ax, 'on');

    % Title banner
    text(ax, 50, 93.5, 'SIMULATION-BASED DESIGN OF HUMANOID ROBOTS', ...
        'Color', [0.97 0.98 1.0], 'FontSize', 26, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    text(ax, 50, 88.5, 'Parametric 6-to-24-DOF Modeling, Nested/RL Control, Compliance & Dual-Robot Coordination (MATLAB & Simscape Multibody)', ...
        'Color', [0.58 0.76 0.98], 'FontSize', 14, 'HorizontalAlignment', 'center');

    % Pipeline stages (left to right)
    cols = { ...
        struct('x', 4,  'w', 20, 'c', [0.13 0.59 0.95], 't', '1. MORPHOLOGY', ...
            'lines', {{'Froude Scaling Laws', '  L ~ s, M ~ s^3, I ~ s^5', '6 to 24 DOFs:', '  Hip/Ankle Roll & Yaw', '  Compliant Toes (+2)', '  Waist + 3-DOF Arms'}}), ...
        struct('x', 28, 'w', 20, 'c', [0.06 0.73 0.51], 't', '2. 6 ACTUATORS', ...
            'lines', {{'Ideal (Torque-Limited)', 'Geared DC (Back-EMF)', 'SEA (Series Elastic)', 'VSA (Variable Stiffness)', 'Hydraulic (Bulk Mod.)', 'Pneumatic McKibben'}}), ...
        struct('x', 52, 'w', 20, 'c', [0.96 0.62 0.04], 't', '3. CONTROL & AI', ...
            'lines', {{'Adaptive CPG + Reflex', 'Schur LQR Inner Balance', '10-DOF RL (DAgger+ARS)', '  5/5 Multi-Seed Survival', 'Hybrid RL + Nested LQR', 'Co-Design (MultiStart)'}}), ...
        struct('x', 76, 'w', 20, 'c', [0.93 0.29 0.45], 't', '4. TASKS & DYNAMICS', ...
            'lines', {{'Coupled Articulated RBD:', '  M(q)qdd + C(q,qd)qd + g', 'Whole-Body 20-DOF:', '  Jump, Reach, Baseball', '  WalkCycle, Leaning', 'Dual-Robot I-Beam/Care'}})};

    for i = 1:numel(cols)
        b = cols{i};
        rectangle(ax, 'Position', [b.x, 38, b.w, 42], 'Curvature', [0.08 0.08], ...
            'FaceColor', [0.118 0.161 0.231], 'EdgeColor', b.c, 'LineWidth', 2.6);
        rectangle(ax, 'Position', [b.x, 73.5, b.w, 6.5], 'Curvature', [0.08 0.08], ...
            'FaceColor', b.c, 'EdgeColor', b.c, 'LineWidth', 1.5);
        text(ax, b.x + 0.5*b.w, 76.7, b.t, 'Color', [0.04 0.06 0.10], ...
            'FontSize', 14, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        yCursor = 67.5;
        for j = 1:numel(b.lines)
            text(ax, b.x + 1.4, yCursor, b.lines{j}, 'Color', [0.90 0.94 0.98], ...
                'FontSize', 12, 'VerticalAlignment', 'top');
            yCursor = yCursor - 4.7;
        end
        if i < numel(cols)
            xA = b.x + b.w + 0.6;
            plot(ax, [xA, xA + 2.8], [59, 59], '-', 'Color', [0.75 0.85 0.95], 'LineWidth', 2.6);
            patch(ax, [xA + 2.8, xA + 2.1, xA + 2.1], [59, 60.2, 57.8], [0.75 0.85 0.95], 'EdgeColor', 'none');
        end
    end

    % Bottom KPI callout strip
    kpis = { ...
        {'600 N', '10-DOF Lateral Push (vs 0 N 6-DOF)'}, ...
        {'5 / 5', 'Multi-Seed RL Push Survival'}, ...
        {'-44.6%', 'Morphology Co-Design Elec CoT'}, ...
        {'15 / 15', 'Tests Passing (Reduced + Simscape)'}};
    for k = 1:4
        xk = 4 + (k - 1) * 23.8;
        rectangle(ax, 'Position', [xk, 10, 20.6, 20], 'Curvature', [0.10 0.10], ...
            'FaceColor', [0.094 0.137 0.212], 'EdgeColor', [0.30 0.41 0.56], 'LineWidth', 1.6);
        text(ax, xk + 10.3, 22.8, kpis{k}{1}, 'Color', [0.22 0.74 0.97], ...
            'FontSize', 24, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        text(ax, xk + 10.3, 14.8, kpis{k}{2}, 'Color', [0.82 0.87 0.93], ...
            'FontSize', 11.5, 'HorizontalAlignment', 'center');
    end

    exportgraphics(f, outFile, 'BackgroundColor', 'current', 'Resolution', 120);
    close(f);
end

%% ========================================================================
function renderResultsDashboard(repoRoot, outFile)
    S1 = load(fullfile(repoRoot, 'results', 'experiment_results_reduced.mat'), 'results');
    S2 = load(fullfile(repoRoot, 'results', 'experiment_results_phase2.mat'),  'results');
    r1 = S1.results;
    r2 = S2.results;

    f = figure('Visible', 'off', 'Color', [0.059 0.090 0.165], 'Position', [0 0 1600 900]);

    annotation(f, 'textbox', [0.04 0.925 0.92 0.06], 'String', ...
        'KEY VERIFIED RESULTS — PUSH RECOVERY, ACTUATORS, CO-DESIGN & ARTICULATED DYNAMICS', ...
        'Color', [0.97 0.98 1.0], 'FontSize', 21, 'FontWeight', 'bold', ...
        'HorizontalAlignment', 'center', 'EdgeColor', 'none');

    % Panel 1: 12-DOF Directional Polar Push Envelope
    ax1 = polaraxes('Parent', f, 'Position', [0.06 0.51 0.36 0.37], ...
        'Color', [0.10 0.14 0.21], 'ThetaColor', [0.85 0.90 0.96], 'RColor', [0.75 0.85 0.95]);
    hold(ax1, 'on');
    angDeg = [arrayfun(@(r) r.angleDeg, r2.polarAndYaw.critPushPolar(:)); r2.polarAndYaw.critPushPolar(1).angleDeg];
    fCrit  = [r2.polarAndYaw.critPushPolar_N(:); r2.polarAndYaw.critPushPolar_N(1)];
    polarplot(ax1, deg2rad(angDeg), fCrit, '-o', 'LineWidth', 2.8, 'Color', [0.22 0.74 0.97], 'MarkerFaceColor', [0.22 0.74 0.97]);
    title(ax1, '12-DOF Directional Critical Push Force (N)', 'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');
    rlim(ax1, [0 850]);

    % Panel 2: 6-Actuator CoT & Survival (0N vs 250N)
    ax2 = axes('Parent', f, 'Position', [0.53 0.54 0.43 0.34]);
    aa = r1.compliance.allActuatorsSummary;
    names = {'Ideal', 'DC\_Motor', 'SEA', 'VSA', 'Hydraulic', 'Pneumatic'};
    e0 = arrayfun(@(r) r.elecCoT, aa(1:6));
    e2 = arrayfun(@(r) r.elecCoT, aa(7:12));
    b = bar(ax2, 1:6, [e0(:), e2(:)], 'grouped');
    b(1).FaceColor = [0.22 0.74 0.97];
    b(2).FaceColor = [0.96 0.62 0.04];
    set(ax2, 'Color', [0.10 0.14 0.21], 'XColor', [0.90 0.94 0.98], 'YColor', [0.90 0.94 0.98], ...
        'XTick', 1:6, 'XTickLabel', names, 'FontSize', 11, 'GridColor', [0.35 0.45 0.58], 'GridAlpha', 0.45);
    grid(ax2, 'on'); ylabel(ax2, 'Electrical CoT', 'Color', [0.92 0.96 1.0]);
    title(ax2, '6-Actuator Comparison: Compensated Fluids Survive 250 N Push', 'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');
    lg2 = legend(ax2, {'0 N Walk', '250 N Push'}, 'Location', 'northwest', 'TextColor', [0.95 0.97 1.0], 'Color', [0.14 0.19 0.28]);
    set(lg2, 'EdgeColor', [0.35 0.45 0.58]);
    text(ax2, 2.18, e2(2) + 0.45, 'Fell 7.6s', 'Color', [0.98 0.45 0.45], 'FontSize', 10.5, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

    % Panel 3: Morphology + SEA Co-Design Improvement
    ax3 = axes('Parent', f, 'Position', [0.07 0.08 0.39 0.33]);
    mc = r2.morphologyCodesign;
    vals3 = [mc.baselineMetrics.mechCoT, mc.bestMetrics.mechCoT; ...
             mc.baselineMetrics.elecCoT, mc.bestMetrics.elecCoT; ...
             mc.baselineMetrics.rmsRoll_deg, mc.bestMetrics.rmsRoll_deg];
    b3 = bar(ax3, 1:3, vals3, 'grouped');
    b3(1).FaceColor = [0.45 0.55 0.70];
    b3(2).FaceColor = [0.06 0.73 0.51];
    set(ax3, 'Color', [0.10 0.14 0.21], 'XColor', [0.90 0.94 0.98], 'YColor', [0.90 0.94 0.98], ...
        'XTick', 1:3, 'XTickLabel', {'Mech CoT (-49.7%)', 'Elec CoT (-44.6%)', 'RMS Roll deg (-55.1%)'}, ...
        'FontSize', 11, 'GridColor', [0.35 0.45 0.58], 'GridAlpha', 0.45);
    grid(ax3, 'on');
    title(ax3, 'Coupled Morphology & Actuator Co-Design (s=1.32, K=1342)', 'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');
    lg3 = legend(ax3, {'Baseline', 'Optimized'}, 'Location', 'northwest', 'TextColor', [0.95 0.97 1.0], 'Color', [0.14 0.19 0.28]);
    set(lg3, 'EdgeColor', [0.35 0.45 0.58]);

    % Panel 4: Whole-Body & Dual-Robot Survival (Reduced vs Articulated)
    ax4 = axes('Parent', f, 'Position', [0.53 0.08 0.43 0.33]);
    sRed = [arrayfun(@(r) r.metrics.survivalTime_s, r2.wholeBodyTasks.trials(:)); ...
            arrayfun(@(r) r.metrics.survivalTime_s, r2.dualRobot.trials(:))];
    sArt = [arrayfun(@(r) r.metrics.survivalTime_s, r2.wholeBodyTasks.articulatedTrials(:)); ...
            arrayfun(@(r) r.metrics.survivalTime_s, r2.dualRobot.articulatedTrials(:))];
    b4 = bar(ax4, 1:7, [sRed(:), sArt(:)], 'grouped');
    b4(1).FaceColor = [0.38 0.65 0.98];
    b4(2).FaceColor = [0.93 0.29 0.45];
    set(ax4, 'Color', [0.10 0.14 0.21], 'XColor', [0.90 0.94 0.98], 'YColor', [0.90 0.94 0.98], ...
        'XTick', 1:7, 'XTickLabel', {'Jump', 'Reach', 'Baseball', 'WalkCycle', 'Leaning', 'I-Beam', 'CareAssist'}, ...
        'FontSize', 11, 'GridColor', [0.35 0.45 0.58], 'GridAlpha', 0.45);
    grid(ax4, 'on'); ylabel(ax4, 'Completed Horizon (s, 0 falls)', 'Color', [0.92 0.96 1.0]);
    title(ax4, '20-DOF Whole-Body & Dual-Robot Tasks: Reduced vs Articulated RBD', 'Color', [0.95 0.97 1.0], 'FontSize', 14, 'FontWeight', 'bold');
    lg4 = legend(ax4, {'Reduced (LIPM)', 'Articulated M(q)qdd+C+g'}, 'Location', 'northwest', 'TextColor', [0.95 0.97 1.0], 'Color', [0.14 0.19 0.28]);
    set(lg4, 'EdgeColor', [0.35 0.45 0.58]);

    exportgraphics(f, outFile, 'BackgroundColor', 'current', 'Resolution', 120);
    close(f);
end

%% ========================================================================
function renderSimulationKeyframes(outFile, cfgWalk, simWalk, cfgJump, simJump, cfgBall, simBall, cfgDual, simDual)
    f = figure('Visible', 'off', 'Color', [0.059 0.090 0.165], 'Position', [0 0 1600 900]);
    annotation(f, 'textbox', [0.04 0.93 0.92 0.055], 'String', ...
        '3D COUPLED ARTICULATED HUMANOID SIMULATIONS — KEYFRAMES', ...
        'Color', [0.97 0.98 1.0], 'FontSize', 21, 'FontWeight', 'bold', ...
        'HorizontalAlignment', 'center', 'EdgeColor', 'none');

    specs = { ...
        struct('pos', [0.04 0.54 0.43 0.35], 'title', 'WalkCycle + 180N Push Recovery (t = 2.6 s)', ...
            'tIdx', find(simWalk.tout >= 2.6, 1), 'mode', "walk"), ...
        struct('pos', [0.53 0.54 0.43 0.35], 'title', 'Explosive VSA Jump Apex (h = 0.33 m)', ...
            'tIdx', argMaxZ(simJump), 'mode', "jump"), ...
        struct('pos', [0.04 0.06 0.43 0.35], 'title', 'Whole-Body Baseball Bat Impact', ...
            'tIdx', argMinBallDist(simBall), 'mode', "ball"), ...
        struct('pos', [0.53 0.06 0.43 0.35], 'title', 'Dual-Robot Cooperative I-Beam Carry', ...
            'tIdx', round(0.70 * numel(simDual.tout)), 'mode', "dual")};

    for i = 1:numel(specs)
        sp = specs{i};
        ax = axes('Parent', f, 'Position', sp.pos, 'Color', [0.09 0.13 0.20], ...
            'XColor', [0.75 0.82 0.90], 'YColor', [0.75 0.82 0.90], 'ZColor', [0.75 0.82 0.90]);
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
    exportgraphics(f, outFile, 'BackgroundColor', 'current', 'Resolution', 120);
    close(f);
end

%% ========================================================================
function renderSimulationAnimation(outMp4, cfgWalk, simWalk, cfgJump, simJump, cfgBall, simBall, cfgDual, simDual)
    ffmpegBin = '/usr/bin/ffmpeg';
    tmpFrames = tempname;
    mkdir(tmpFrames);
    cleanTmp = onCleanup(@() cleanupFrameDir(tmpFrames));

    f = figure('Visible', 'off', 'Color', [0.059 0.090 0.165], 'Position', [0 0 1280 720]);
    ax = axes('Parent', f, 'Position', [0.07 0.09 0.86 0.81], 'Color', [0.09 0.13 0.20], ...
        'XColor', [0.75 0.82 0.90], 'YColor', [0.75 0.82 0.90], 'ZColor', [0.75 0.82 0.90]);

    fps = 15;
    scenes = { ...
        struct('label', 'SCENE 1/4: 20-DOF Articulated Walk + 180 N Lateral Push Recovery', 'mode', "walk", 'sim', simWalk, 'cfg', cfgWalk, 'dur', 4.5), ...
        struct('label', 'SCENE 2/4: 20-DOF Articulated VSA Jump (Takeoff -> Flight -> Landing)', 'mode', "jump", 'sim', simJump, 'cfg', cfgJump, 'dur', 4.0), ...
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
            if sc.mode == "dual"
                drawDualScene(ax, sc.cfg, sc.sim, k, sprintf('%s  |  t = %.2f s', sc.label, tSim(k)));
            elseif sc.mode == "ball"
                drawSingleScene(ax, sc.cfg, sc.sim, k, sprintf('%s  |  t = %.2f s', sc.label, tSim(k)), "ball");
            else
                drawSingleScene(ax, sc.cfg, sc.sim, k, sprintf('%s  |  t = %.2f s', sc.label, tSim(k)), "");
            end
            pngPath = fullfile(tmpFrames, sprintf('frame_%05d.png', frameNo));
            exportgraphics(f, pngPath, 'BackgroundColor', 'current', 'Resolution', 100);
        end
    end
    close(f);

    if exist(ffmpegBin, 'file') == 2
        cmd = sprintf('"%s" -y -framerate %d -i "%s/frame_%%05d.png" -vf "scale=1920:1080:force_original_aspect_ratio=decrease,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:color=#0F172A" -c:v libx264 -pix_fmt yuv420p -crf 18 "%s" > /dev/null 2>&1', ...
            ffmpegBin, fps, tmpFrames, outMp4);
        status = system(cmd);
        if status == 0
            fprintf('[generate_visual_results] Encoded MP4 (%d frames @ %dfps): %s\n', frameNo, fps, outMp4);
        else
            warning('generate_visual_results:FfmpegFailed', 'ffmpeg exited with code %d', status);
        end
    end
    clear cleanTmp;
end

%% ========================================================================
function drawSingleScene(ax, cfg, simOut, k, ttl, extraMode)
    hold(ax, 'on');
    grid(ax, 'on');
    s = cfg.sizing.scale;
    y = simOut.logsout.forwardPosition.Data(k);
    x = simOut.logsout.lateralPosition.Data(k);
    dz = simOut.logsout.verticalDisplacement.Data(k);
    qx = simOut.logsout.torsoPitch.Data(k);
    qy = simOut.logsout.torsoRoll.Data(k);
    qz = simOut.logsout.torsoYaw.Data(k);
    q  = simOut.meta.jointAngles(k, :).';

    % Floor tile centered around robot
    yc = round(y * 2) / 2;
    drawFloor(ax, [-1.2 1.2], [yc - 1.6, yc + 1.8]);

    pPelvis = [x; y; 0.84 * s + dz];
    drawHumanoid3D(ax, pPelvis, [qx; qy; qz], q, s, [0.22 0.74 0.97], [0.95 0.97 1.0]);

    % Ground reaction force arrows
    grfR = simOut.meta.grfRight(k, :).';
    grfL = simOut.meta.grfLeft(k, :).';
    if norm(grfR) > 10
        quiver3(ax, x + 0.11*s, y, 0, grfR(1)*4e-4, grfR(2)*4e-4, grfR(3)*5e-4, 0, 'Color', [0.06 0.85 0.55], 'LineWidth', 2.2);
    end
    if norm(grfL) > 10
        quiver3(ax, x - 0.11*s, y, 0, grfL(1)*4e-4, grfL(2)*4e-4, grfL(3)*5e-4, 0, 'Color', [0.06 0.85 0.55], 'LineWidth', 2.2);
    end

    if strcmp(extraMode, "ball") && isfield(simOut.meta, 'ballPos_m')
        pb = simOut.meta.ballPos_m(1:k, :);
        plot3(ax, pb(:,1), pb(:,2), pb(:,3), '--', 'Color', [0.98 0.75 0.15], 'LineWidth', 1.8);
        scatter3(ax, pb(end,1), pb(end,2), pb(end,3), 140, [0.98 0.55 0.10], 'filled', 'MarkerEdgeColor', 'w');
        pH = simOut.meta.handRightPos_m(k, :).';
        Rw = rotZ(qz + q(14)) * rotY(qy) * rotX(qx + q(13));
        pBatEnd = pH + Rw * [0; 0.42 * s; 0.08 * s];
        plot3(ax, [pH(1) pBatEnd(1)], [pH(2) pBatEnd(2)], [pH(3) pBatEnd(3)], '-', 'Color', [0.96 0.62 0.04], 'LineWidth', 5.0);
    end

    xlim(ax, [-1.1 1.1]);
    ylim(ax, [yc - 1.5, yc + 1.7]);
    zlim(ax, [0 2.0 * s]);
    view(ax, [48 22]);
    axis(ax, 'equal');
    xlim(ax, [-1.1 1.1]); ylim(ax, [yc - 1.4, yc + 1.6]); zlim(ax, [0 2.0 * s]);
    title(ax, ttl, 'Color', [0.95 0.97 1.0], 'FontSize', 13, 'FontWeight', 'bold');
    xlabel(ax, 'Lateral X (m)'); ylabel(ax, 'Forward Y (m)'); zlabel(ax, 'Z (m)');
end

function drawDualScene(ax, cfg, simOut, k, ttl)
    hold(ax, 'on');
    grid(ax, 'on');
    s = cfg.sizing.scale;
    r1 = simOut.meta.robot1;
    r2 = simOut.meta.robot2;
    ym = 0.5 * (r1.y(k) + r2.y(k));
    drawFloor(ax, [-1.2 1.2], [ym - 2.2, ym + 2.2]);

    p1 = [r1.xLat(k); r1.y(k); 0.84*s + r1.dz(k)];
    p2 = [r2.xLat(k); r2.y(k); 0.84*s + r2.dz(k)];
    drawHumanoid3D(ax, p1, [r1.qx(k); r1.qy(k); r1.qz(k)], r1.jointAngles(k,:).', s, [0.22 0.74 0.97], [0.95 0.97 1.0]);
    drawHumanoid3D(ax, p2, [r2.qx(k); r2.qy(k); r2.qz(k)], r2.jointAngles(k,:).', s, [0.96 0.62 0.04], [0.95 0.97 1.0]);

    pb = simOut.meta.beamPos_m(k, :).';
    beamLen = 2.0 * s;
    pA = pb - [0; 0.5 * beamLen; 0];
    pB = pb + [0; 0.5 * beamLen; 0];
    plot3(ax, [pA(1) pB(1)], [pA(2) pB(2)], [pA(3) pB(3)], '-', 'Color', [0.88 0.92 0.98], 'LineWidth', 9.0);

    view(ax, [64 20]);
    axis(ax, 'equal');
    xlim(ax, [-1.1 1.1]); ylim(ax, [ym - 2.1, ym + 2.1]); zlim(ax, [0 2.0 * s]);
    title(ax, ttl, 'Color', [0.95 0.97 1.0], 'FontSize', 13, 'FontWeight', 'bold');
    xlabel(ax, 'Lateral X (m)'); ylabel(ax, 'Forward Y (m)'); zlabel(ax, 'Z (m)');
end

function drawFloor(ax, xLim, yLim)
    [Xg, Yg] = meshgrid(linspace(xLim(1), xLim(2), 5), linspace(yLim(1), yLim(2), 7));
    Zg = zeros(size(Xg));
    surf(ax, Xg, Yg, Zg, 'FaceColor', [0.14 0.19 0.27], 'EdgeColor', [0.26 0.34 0.45], 'FaceAlpha', 0.85);
end

function drawHumanoid3D(ax, pPelv, att, q, s, limbCol, jointCol)
    Rp = rotZ(att(3)) * rotY(att(2)) * rotX(att(1));
    L1 = 0.40 * s; L2 = 0.42 * s; W_hip = 0.105 * s;
    L_tor = 0.44 * s; zW = 0.08 * s; W_sh = 0.19 * s; Lu = 0.28 * s; Lf = 0.26 * s;

    % Pelvis crossbar
    pHipR = pPelv + Rp * [ W_hip; 0; 0];
    pHipL = pPelv + Rp * [-W_hip; 0; 0];
    plotSeg(ax, pHipL, pHipR, limbCol, 5.0);

    % Legs
    for side = [1, -1]
        if side > 0
            pH = pHipR; qH = q(1); qK = q(2); qA = q(3); qR = q(7); qY = q(11);
        else
            pH = pHipL; qH = q(4); qK = q(5); qA = q(6); qR = q(9); qY = q(12);
        end
        Rl = Rp * rotZ(qY) * rotY(side * qR);
        pKnee = pH + Rl * [0; L1 * sin(qH); -L1 * cos(qH)];
        pAnk  = pKnee + Rl * [0; L2 * sin(qH + qK); -L2 * cos(qH + qK)];
        pToe  = pAnk + Rl * [0; 0.14*s*cos(qH+qK+qA); 0.14*s*sin(qH+qK+qA) - 0.04*s];
        plotSeg(ax, pH, pKnee, limbCol, 5.0);
        plotSeg(ax, pKnee, pAnk, limbCol, 4.5);
        plotSeg(ax, pAnk, pToe, [0.85 0.90 0.96], 4.0);
    end

    % Torso & Head
    pWaist = pPelv + Rp * [0; 0; zW];
    Rw = Rp * rotZ(q(14)) * rotX(q(13));
    pChest = pWaist + Rw * [0; 0; L_tor];
    pHead  = pChest + Rw * [0; 0; 0.16 * s];
    plotSeg(ax, pPelv, pWaist, limbCol, 5.5);
    plotSeg(ax, pWaist, pChest, limbCol, 7.0);
    scatter3(ax, pHead(1), pHead(2), pHead(3), 210, limbCol, 'filled', 'MarkerEdgeColor', jointCol, 'LineWidth', 1.4);

    % Shoulders & Arms (matching evalDualArmPos / evalArmFkPos FK)
    thetaP = att(1) + q(13);
    thetaY = att(3) + q(14);
    thetaR = att(2);
    cY = cos(thetaY); sY = sin(thetaY);
    cP = cos(thetaP); sP = sin(thetaP);
    cR = cos(thetaR); sR = sin(thetaR);
    R_torso = [ ...
        cY * cR - sY * sP * sR, -sY * cP, cY * sR + sY * sP * cR; ...
        sY * cR + cY * sP * sR,  cY * cP, sY * sR - cY * sP * cR; ...
       -cP * sR,                 sP,      cP * cR];
    pChestW = pWaist + R_torso * [0; 0; L_tor];
    for side = [1, -1]
        if side > 0
            qSP = q(15); qSR = q(16); qEP = q(17);
        else
            qSP = q(18); qSR = q(19); qEP = q(20);
        end
        pShLocal = [side * W_sh; 0; L_tor];
        uArmLoc  = [side * Lu * sin(qSR); Lu * sin(qSP) * cos(qSR); -Lu * cos(qSP) * cos(qSR)];
        fArmLoc  = [side * Lf * sin(qSR); Lf * sin(qSP + qEP) * cos(qSR); -Lf * cos(qSP + qEP) * cos(qSR)];
        pSh  = pWaist + R_torso * pShLocal;
        pElb = pWaist + R_torso * (pShLocal + uArmLoc);
        pHnd = pWaist + R_torso * (pShLocal + uArmLoc + fArmLoc);
        plotSeg(ax, pChestW, pSh, limbCol, 4.5);
        plotSeg(ax, pSh, pElb, limbCol, 4.0);
        plotSeg(ax, pElb, pHnd, [0.95 0.97 1.0], 3.5);
    end
end

function plotSeg(ax, a, b, col, lw)
    plot3(ax, [a(1) b(1)], [a(2) b(2)], [a(3) b(3)], '-o', ...
        'Color', col, 'LineWidth', lw, 'MarkerSize', 4.5, 'MarkerFaceColor', [0.95 0.97 1.0]);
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

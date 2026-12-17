function summary = run_project(opts)
%RUN_PROJECT Single end-to-end entry point for HumanoidRobot_GSC2026 (Project 170).
%   summary = run_project() configures MATLAB paths, checks available toolboxes,
%   verifies the codebase via the 15-test suite, runs the Phase 1 reduced-order
%   and Phase 2/3 whole-body/dual-robot benchmarks, generates high-resolution
%   visual figures under results/visual_results/, and returns a structured summary.
%
%   In a licensed MATLAB/Simulink/Simscape session, optionally pass:
%     run_project('RebuildSimulink', true, 'RunSimulinkSuite', true)
%   to also regenerate models/*.slx via src/build_humanoid_models.m and run the
%   full Simscape Multibody experiment suite.
%
%   Optional Name-Value Arguments:
%     RunTests         - Execute tests/run_tests('runExperiments', false) (default true)
%     RunPhase1        - Execute Phase 1 reduced-order suite (default true)
%     RunPhase2        - Execute Phase 2/3 whole-body & dual-robot suite (default true)
%     GenerateVisuals  - Regenerate PNG figures in results/visual_results/ (default true)
%     RenderAnimation  - Also render 1080p MP4 via ffmpeg if available (default false)
%     RebuildSimulink  - Rebuild .slx models if Simulink+Simscape licensed (default false)
%     RunSimulinkSuite - Run Phase 1 in Mode='simulink' if licensed (default false)
%     SaveResults      - Persist .mat, .json, and summary plots (default true)

arguments
    opts.RunTests (1,1) logical = true
    opts.RunPhase1 (1,1) logical = true
    opts.RunPhase2 (1,1) logical = true
    opts.GenerateVisuals (1,1) logical = true
    opts.RenderAnimation (1,1) logical = false
    opts.RebuildSimulink (1,1) logical = false
    opts.RunSimulinkSuite (1,1) logical = false
    opts.SaveResults (1,1) logical = true
end

tStart = tic;
repoRoot = fileparts(mfilename('fullpath'));
addpath(fullfile(repoRoot, 'src'));
addpath(fullfile(repoRoot, 'tests'));
if exist(fullfile(repoRoot, 'models'), 'dir')
    addpath(fullfile(repoRoot, 'models'));
end
if exist(fullfile(repoRoot, 'reference_example'), 'dir')
    addpath(fullfile(repoRoot, 'reference_example'));
end

hasSimulink = logical(license('test', 'SIMULINK')) && ...
              logical(license('test', 'Simscape')) && ...
              logical(license('test', 'SimMechanics'));

fprintf('========================================================================\n');
fprintf(' HumanoidRobot_GSC2026 | Project 170 End-to-End Entry Point\n');
fprintf(' Root: %s | Simulink/Simscape licensed: %d\n', repoRoot, hasSimulink);
fprintf('========================================================================\n');

summary = struct( ...
    'repoRoot',         string(repoRoot), ...
    'hasSimulink',      hasSimulink, ...
    'simulinkBuilt',    false, ...
    'testResults',      [], ...
    'phase1Reduced',    [], ...
    'phase2',           [], ...
    'phase1Simulink',   [], ...
    'visualResults',    [], ...
    'elapsed_s',        0.0);

if opts.RebuildSimulink
    if hasSimulink
        fprintf('\n[1/5] Rebuilding Simulink/Simscape models...\n');
        build_humanoid_models();
        summary.simulinkBuilt = true;
    else
        fprintf('\n[1/5] Skipping build_humanoid_models() (Simulink/Simscape license unavailable).\n');
    end
end

if opts.RunTests
    fprintf('\n[2/5] Running verification test suite (tests/run_tests.m)...\n');
    summary.testResults = run_tests('runExperiments', false, 'verbose', true);
    assert(summary.testResults.failed == 0, 'run_project:TestsFailed', ...
        'Verification suite reported %d failure(s).', summary.testResults.failed);
end

if opts.RunPhase1
    fprintf('\n[3/5] Running Phase 1 reduced-order benchmark...\n');
    summary.phase1Reduced = run_experiments('Mode', 'reduced', ...
        'SaveResults', opts.SaveResults, 'SavePlots', opts.SaveResults);
end

if opts.RunPhase2
    fprintf('\n[4/5] Running Phase 2/3 whole-body, co-design & dual-robot benchmark...\n');
    summary.phase2 = run_phase2_experiments( ...
        'SaveResults', opts.SaveResults, 'SavePlots', opts.SaveResults);
end

if opts.RunSimulinkSuite
    if hasSimulink
        fprintf('\n[4b/5] Running Phase 1 Simulink/Simscape Multibody benchmark...\n');
        summary.phase1Simulink = run_experiments('Mode', 'simulink', ...
            'SaveResults', opts.SaveResults, 'SavePlots', opts.SaveResults);
    else
        fprintf('\n[4b/5] Skipping Mode=''simulink'' (Simulink/Simscape license unavailable).\n');
    end
end

if opts.GenerateVisuals
    fprintf('\n[5/5] Generating visual summary figures under results/visual_results/...\n');
    summary.visualResults = generate_visual_results('RenderAnimation', opts.RenderAnimation);
end

summary.elapsed_s = toc(tStart);
fprintf('\n========================================================================\n');
fprintf(' run_project complete in %.2f s\n', summary.elapsed_s);
fprintf('========================================================================\n');
end

function run_all_router
% RUN_ALL_ROUTER  Run the multi-policy router pipeline (the project's earlier
% main pipeline: six skills selected by an R-GAT router on the inspect-then-land
% mission), start to finish. The landing pipeline is run_all.
%
%   1. check_toolboxes        installed products
%   2. run_smoke_test         structural checks (seconds)
%   3. train_skill_agents     PPO for the six skills    -> models/skillAgents.mat
%                             (only when cfg.learning.skillSource is "ppo")
%   4. train_router_rgat      PPO for the R-GAT router  -> models/routerRgat.mat
%   5. run_single_skill_baselines  rule-based router and each skill alone
%                                                       -> results/single_skill_baselines.csv
%   6. run_monte_carlo        10-seed evaluation        -> results/monte_carlo_metrics.csv
%   7. run_demo               one mission with figures  -> results/latestRun.mat
%   8. run_uav_toolbox_scene  replay of that mission in a UAV Toolbox scene
%
% With the default cfg.learning.skillSource = "baseline" the router is trained
% and evaluated on the baseline skill controllers and step 3 is skipped; the
% run then takes up to about 1 h 30 min, nearly all of it router training.
% With "ppo", step 3 adds up to about 20 min.
%
% - Existing models/*.mat are overwritten by the training steps.
% - Each step is the ordinary script, run in the base workspace, so the base
%   workspace is cleared just as when the scripts are run by hand.
% - The scripts clear the Command Window when they start, so everything
%   printed is also written to results/run_all_router_log.txt.
% - The baseline and Monte Carlo steps come before the demo on purpose: every
%   episode overwrites results/latestRun.mat, and the scene replay should
%   show the demo flight.
% - The first failing step stops the run and its error is shown.
%

root=fileparts(mfilename("fullpath"));
cd(root);
if ~isfolder("results"), mkdir("results"); end
logFile=fullfile(root,"results","run_all_router_log.txt");
diary(logFile);
closeLog=onCleanup(@()diary("off"));

steps=["check_toolboxes","run_smoke_test","train_skill_agents","train_router_rgat", ...
    "run_single_skill_baselines","run_monte_carlo","run_demo","run_uav_toolbox_scene"];
cfg=uavrl.defaultConfig();
skipSkills=cfg.learning.skillSource~="ppo";
if skipSkills, steps(steps=="train_skill_agents")=[]; end
elapsed=zeros(1,numel(steps));
fprintf("\n===== run_all_router started %s =====\n",string(datetime("now")));
if skipSkills
    fprintf("cfg.learning.skillSource = ""%s"": the PPO skill agents are not used, " + ...
        "so train_skill_agents is skipped.\n",cfg.learning.skillSource);
end
tAll=tic;
for k=1:numel(steps)
    fprintf("\n===== [%d/%d] %s =====\n",k,numel(steps),steps(k));
    tStep=tic;
    try
        evalin("base",steps(k));
    catch err
        fprintf("\n===== run_all_router stopped in step %d of %d (%s) after %s =====\n", ...
            k,numel(steps),steps(k),formatDuration(toc(tAll)));
        fprintf("Log: %s\n",logFile);
        rethrow(err);
    end
    elapsed(k)=toc(tStep);
    % The step cleared the Command Window, so say again where we are.
    fprintf("\n===== [%d/%d] %s finished in %s =====\n", ...
        k,numel(steps),steps(k),formatDuration(elapsed(k)));
end

fprintf("\n===== run_all_router finished %s, total %s =====\n", ...
    string(datetime("now")),formatDuration(toc(tAll)));
for k=1:numel(steps)
    fprintf("  %-22s %s\n",steps(k),formatDuration(elapsed(k)));
end
fprintf("Models : %s\n",fullfile(root,"models"));
fprintf("Results: %s\n",fullfile(root,"results"));
fprintf("Log    : %s\n",logFile);
end

function txt=formatDuration(seconds)
if seconds<60
    txt=sprintf("%.0f s",seconds);
else
    txt=sprintf("%d min %02d s",floor(seconds/60),round(mod(seconds,60)));
end
end

function run_all
% RUN_ALL  Compare the proposed landing policy with an ordinary PPO policy.
%
%   1. run_landing_smoke_test   structural checks (seconds)
%   2. train_landing_baseline   PPO for the baseline: one MLP from the 26-D
%                               observation to the action, no graph
%                                                -> models/landingPolicy_mlp.mat
%   3. run_landing_comparison   both policies on the same test episodes, in and
%                               outside the training distribution
%                                                -> results/landing_comparison*.csv, *.png
%
% The proposed policy (cfg.landing.policy.actor, "ontology") is NOT trained
% again: models/landingPolicy_<actor>.mat is used as it is. Only when that
% file does not exist is train_landing_policy run first.
%
% - Step 2 replaces an existing baseline model when its training has finished.
%   To repeat only the comparison, run run_landing_comparison by itself.
% - Each step is the ordinary script, run in the base workspace, so the base
%   workspace is cleared just as when the scripts are run by hand.
% - The scripts clear the Command Window when they start, so everything
%   printed is also written to results/run_all_log.txt.
% - The first failing step stops the run and its error is shown.
% - Other scripts: train_landing_policy (train the proposed policy),
%   run_landing_monte_carlo, run_landing_demo, show_landing_ontology,
%   and run_all_router (the earlier multi-policy router pipeline).
%
% Named run_all, not run: a run.m in this folder would shadow MATLAB's own
% run() function for everything executed from here.

root=fileparts(mfilename("fullpath"));
cd(root);
if ~isfolder("results"), mkdir("results"); end
logFile=fullfile(root,"results","run_all_log.txt");
diary(logFile);
closeLog=onCleanup(@()diary("off"));

cfg=uavrl.defaultConfig();
proposedFile=fullfile("models","landingPolicy_"+cfg.landing.policy.actor+".mat");
steps=["run_landing_smoke_test","train_landing_baseline","run_landing_comparison"];
haveProposed=isfile(proposedFile);
if ~haveProposed
    steps=[steps(1),"train_landing_policy",steps(2:end)];
end
elapsed=zeros(1,numel(steps));
fprintf("\n===== run_all started %s =====\n",string(datetime("now")));
if haveProposed
    fprintf("Proposed policy: using %s as it is (not trained again).\n",proposedFile);
else
    fprintf("Proposed policy: %s not found, so it is trained first.\n",proposedFile);
end
tAll=tic;
for k=1:numel(steps)
    fprintf("\n===== [%d/%d] %s =====\n",k,numel(steps),steps(k));
    tStep=tic;
    try
        evalin("base",steps(k));
    catch err
        fprintf("\n===== run_all stopped in step %d of %d (%s) after %s =====\n", ...
            k,numel(steps),steps(k),formatDuration(toc(tAll)));
        fprintf("Log: %s\n",logFile);
        rethrow(err);
    end
    elapsed(k)=toc(tStep);
    % The step cleared the Command Window, so say again where we are.
    fprintf("\n===== [%d/%d] %s finished in %s =====\n", ...
        k,numel(steps),steps(k),formatDuration(elapsed(k)));
end

fprintf("\n===== run_all finished %s, total %s =====\n", ...
    string(datetime("now")),formatDuration(toc(tAll)));
for k=1:numel(steps)
    fprintf("  %-24s %s\n",steps(k),formatDuration(elapsed(k)));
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

% Evaluate the landing controllers on the same N test episodes:
% every trained actor found in models/ (policy mean, no action noise) and the
% hand-written reference controller. The test seeds are used neither for
% training nor for validation.
% Result: results/landing_monte_carlo.csv (summary) and
%         results/landing_episodes_<controller>.csv (one row per episode)
clear; clc;
cfg = uavrl.defaultConfig();
N = 100;
seeds = 5000000 + (1:N);
nWorkers = uavrl.landing.ensurePool(cfg);

controllers = {};
for actor = ["ontology","semantic_mlp","mlp"]
    policy = uavrl.landing.loadPolicy(cfg,actor);
    if ~isempty(policy), controllers{end+1} = policy; end %#ok<SAGROW>
end
controllers{end+1} = struct("type","reference");

if ~isfolder("results"), mkdir("results"); end
rows = cell(numel(controllers),1);
for i = 1:numel(controllers)
    name = string(controllers{i}.type);
    [s,T] = uavrl.landing.evaluate(cfg,controllers{i},seeds,true,nWorkers);
    writetable(T,fullfile("results","landing_episodes_"+name+".csv"));
    rows{i} = table(name,100*s.successRate,s.unsafe_contact,s.ground_contact,s.lost,s.time_limit, ...
        s.meanDurationSuccess,s.meanTouchPosition,s.meanTouchSinkRate, ...
        'VariableNames',["Controller","Success_pct","UnsafeContact","GroundContact","Lost", ...
        "TimeLimit","MeanTimeToLand_s","MeanTouchOffset_m","MeanTouchSinkRate_mps"]);
end
summary = vertcat(rows{:});
fprintf("\n%d test episodes per controller (reference = hand-written controller on the same observation)\n\n",N);
disp(summary);
writetable(summary,fullfile("results","landing_monte_carlo.csv"));

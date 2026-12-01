% Train all three actors from scratch on the same task, reward, observation,
% critic and PPO settings, one after the other (this retrains the proposed
% one as well; to keep it and train only the baseline, use
% train_landing_baseline or run_all):
%   "ontology"      node and edge MLPs wired by the landing ontology
%   "semantic_mlp"  one MLP on the same 44 graph inputs
%   "mlp"           one MLP on the 26-D observation
% They have about the same number of parameters. Compare them afterwards with
% run_landing_monte_carlo or run_landing_comparison.
clear; clc;
for actor = ["ontology","semantic_mlp","mlp"]
    cfg = uavrl.defaultConfig();
    cfg.landing.policy.actor = actor;
    fprintf("\n===== Training actor ""%s"" =====\n",actor);
    uavrl.landing.trainAndSave(cfg);
end

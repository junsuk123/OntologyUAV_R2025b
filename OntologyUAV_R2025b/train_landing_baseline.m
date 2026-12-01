% Train the baseline the proposed policy is compared with: an ordinary PPO
% policy, one MLP that maps the 26-D observation to the action, no graph
% (cfg.landing.comparison.baseline, "mlp"). Task, reward, observation, critic,
% PPO settings and seeds are those of the proposed policy; only the actor
% differs, with about the same number of parameters.
% Result: models/landingPolicy_<baseline>.mat and results/landing_training_<baseline>.csv
% The proposed policy is not touched.
clear; clc;
cfg = uavrl.defaultConfig();
cfg.landing.policy.actor = cfg.landing.comparison.baseline;
[policy,history] = uavrl.landing.trainAndSave(cfg);
uavrl.landing.plotTraining(history,cfg.landing.policy.actor);

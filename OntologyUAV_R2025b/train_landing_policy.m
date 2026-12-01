% Train the proposed landing policy with PPO: the actor selected by
% cfg.landing.policy.actor ("ontology" by default: node and edge MLPs wired by
% the landing ontology). The critic is an MLP on the 26-D observation.
% Result: models/landingPolicy_<actor>.mat and results/landing_training_<actor>.csv
% An existing model of that actor is replaced when training has finished.
clear; clc;
cfg = uavrl.defaultConfig();
[policy,history] = uavrl.landing.trainAndSave(cfg);
uavrl.landing.plotTraining(history,cfg.landing.policy.actor);

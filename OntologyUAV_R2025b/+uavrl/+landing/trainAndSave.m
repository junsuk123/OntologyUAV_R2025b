function [policy,history] = trainAndSave(cfg)
% Train the actor selected by cfg.landing.policy.actor with PPO and store it:
%   models/landingPolicy_<actor>.mat         policy (best validation), finalPolicy, history, cfg
%   results/landing_training_<actor>.csv     the history
% While training, the best policy so far is kept in
% models/landingPolicy_<actor>.partial.mat (rewritten at every validation and
% removed at the end), so a session that ends early does not lose it. An
% existing model file is only replaced when training has finished.
if exist("dlarray","file")~=2 || exist("adamupdate","file")~=2
    error("Deep Learning Toolbox is required to train the landing policy.");
end
actor=cfg.landing.policy.actor;
if ~isfolder("models"), mkdir("models"); end
if ~isfolder("results"), mkdir("results"); end
modelFile=fullfile("models","landingPolicy_"+actor+".mat");
partialFile=fullfile("models","landingPolicy_"+actor+".partial.mat");

[policy,history,finalPolicy]=uavrl.landing.train(cfg,struct("checkpointFile",partialFile));

save(modelFile,"policy","finalPolicy","history","cfg");
if isfile(partialFile), delete(partialFile); end
writetable(history,fullfile("results","landing_training_"+actor+".csv"));
fprintf("Saved the ""%s"" policy of iteration %d (best validation: %.1f %% of %d episodes) to %s\n", ...
    actor,policy.iteration,100*policy.validation.successRate,policy.validation.episodes,modelFile);
end

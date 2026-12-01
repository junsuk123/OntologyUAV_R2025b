% Train one continuous-action PPO agent for each low-level UAV skill.
clear; clc;
cfg = uavrl.defaultConfig();

if exist("rlFunctionEnv","file") ~= 2 || exist("rlPPOAgent","file") ~= 2
    error("Reinforcement Learning Toolbox is required.");
end

% isfolder, not exist(...,"dir"): exist also matches any folder named "models"
% on the MATLAB path (Reinforcement Learning Toolbox ships one), which skipped
% the mkdir and made the save below fail.
if ~isfolder("models"), mkdir("models"); end

skillList = uavrl.skillNames();
agents = struct();
trainingSummary = struct();

% The training-progress window needs a display. Under "matlab -batch" training
% still completes with it, but MATLAB then exits with status 1.
if batchStartupOptionUsed
    plotMode = "none";
else
    plotMode = "training-progress";
end

obsDim = cfg.learning.skillObservationDim;
actDim = 4;

obsInfo = rlNumericSpec([obsDim 1], ...
    LowerLimit=-inf(obsDim,1),UpperLimit=inf(obsDim,1),Name="UAVState");
actInfo = rlNumericSpec([actDim 1], ...
    LowerLimit=-ones(actDim,1),UpperLimit=ones(actDim,1),Name="AccelerationYawRate");

for k = 1:numel(skillList)
    skillName = skillList{k};
    fprintf("\n=== Training skill: %s ===\n",skillName);

    resetFcn = @() uavrl.skillReset(cfg,skillName);
    stepFcn = @(action,envData) uavrl.skillStep(action,envData,cfg,skillName);
    env = rlFunctionEnv(obsInfo,actInfo,stepFcn,resetFcn);

    initOpts = rlAgentInitializationOptions(NumHiddenUnit=128);
    agentOpts = rlPPOAgentOptions( ...
        SampleTime=cfg.sim.controlDt, ...
        ExperienceHorizon=cfg.training.experienceHorizon, ...
        MiniBatchSize=cfg.training.miniBatchSize, ...
        NumEpoch=cfg.training.numEpoch, ...
        DiscountFactor=cfg.training.gamma, ...
        GAEFactor=cfg.training.gaeLambda, ...
        ClipFactor=0.2, ...
        EntropyLossWeight=0.01);
    agentOpts.ActorOptimizerOptions.LearnRate = 3e-4;
    agentOpts.CriticOptimizerOptions.LearnRate = 1e-3;

    agent = rlPPOAgent(obsInfo,actInfo,initOpts,agentOpts);
    trainOpts = rlTrainingOptions( ...
        MaxEpisodes=cfg.training.skillEpisodes, ...
        MaxStepsPerEpisode=cfg.training.stepsPerEpisode, ...
        ScoreAveragingWindowLength=10, ...
        StopTrainingCriteria="EpisodeCount", ...
        StopTrainingValue=cfg.training.skillEpisodes, ...
        Plots=plotMode,Verbose=true);

    stats = train(agent,env,trainOpts);
    agent.UseExplorationPolicy = false;

    key = matlab.lang.makeValidName(skillName);
    agents.(key) = agent;
    trainingSummary.(key) = stats;
    save(fullfile("models",key+"_PPO.mat"),"agent","stats","cfg","skillName","-v7.3");
end

save(fullfile("models","skillAgents.mat"),"agents","trainingSummary","cfg","skillList","-v7.3");
fprintf("\nSaved all skill agents to models/skillAgents.mat\n");

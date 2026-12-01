function [agents,routerParams] = loadModels(cfg)
% Models for a mission run, as selected by cfg and found in models/.
%   agents        struct of PPO skill agents, or an empty struct for the
%                 deterministic baseline controllers
%   routerParams  R-GAT router parameters, or [] for rule-based routing
assert(any(cfg.learning.skillSource==["baseline","ppo"]), ...
    "cfg.learning.skillSource must be ""baseline"" or ""ppo"".");
agents=struct(); routerParams=[];
skillFile=fullfile("models","skillAgents.mat");
routerFile=fullfile("models","routerRgat.mat");

usedSource="baseline";
if cfg.learning.skillSource=="ppo" && isfile(skillFile)
    S=load(skillFile,"agents");
    agents=S.agents; usedSource="ppo";
    fprintf("Loaded trained skill agents.\n");
elseif cfg.learning.skillSource=="ppo"
    fprintf("No trained skill agents. Using deterministic baseline skill controllers.\n");
else
    fprintf("Using deterministic baseline skill controllers (cfg.learning.skillSource).\n");
end

if ~isfile(routerFile)
    fprintf("No trained R-GAT router. Using rule-based policy routing.\n");
    return
end
S=load(routerFile);
routerParams=S.routerParams;
fprintf("Loaded trained R-GAT router.\n");
% A router is only meaningful on the skills it was trained with. Router files
% saved before skillSource existed were always trained on the PPO agents.
trainedOn="ppo";
if isfield(S,"cfg") && isfield(S.cfg,"learning") && isfield(S.cfg.learning,"skillSource")
    trainedOn=string(S.cfg.learning.skillSource);
end
% ... and on the mission it was trained for. Router files saved before the
% mission had a name were trained on the original fly-to-the-pad mission.
trainedMission="fly-to-pad (original)";
if isfield(S,"cfg") && isfield(S.cfg,"mission") && isfield(S.cfg.mission,"name")
    trainedMission=string(S.cfg.mission.name);
end
if trainedMission~=string(cfg.mission.name)
    warning("uavrl:loadModels:missionMismatch", ...
        "The router in %s was trained on the mission ""%s"" but this run flies ""%s"". "+ ...
        "Re-run train_router_rgat.",routerFile,trainedMission,cfg.mission.name);
end
if trainedOn~=usedSource
    warning("uavrl:loadModels:skillMismatch", ...
        "The router in %s was trained on the ""%s"" skills but this run uses the ""%s"" skills. "+ ...
        "Re-run train_router_rgat, or change cfg.learning.skillSource.",routerFile,trainedOn,usedSource);
end
end

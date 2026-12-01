% Does the mission need routing? Flies it with the rule-based router and with
% each skill on its own (cfg.router.fixedPolicy), N seeds each, and reports
% how the episodes end. Every "always <skill>" row should show no success.
% Like every mission run, each episode overwrites results/latestRun.mat.
clear; clc;
cfg = uavrl.defaultConfig();
N = 10;

% The skills the missions use (cfg.learning.skillSource); never a trained router.
agents = struct();
if cfg.learning.skillSource == "ppo" && isfile(fullfile("models","skillAgents.mat"))
    S = load(fullfile("models","skillAgents.mat"),"agents");
    agents = S.agents;
    fprintf("Using the PPO skill agents.\n");
else
    fprintf("Using the baseline skill controllers.\n");
end

skills = string(uavrl.skillNames());
routerNames = ["rule-based router","always "+skills];
rows = zeros(numel(routerNames),6);
for i = 1:numel(routerNames)
    c = cfg;
    c.router.fixedPolicy = i-1;          % 0 = rule-based router, 1-6 = that skill only
    perSeed = zeros(N,6);
    for k = 1:N
        [~,m] = uavrl.runEpisode(c,agents,[],cfg.sim.seed+k,false);
        perSeed(k,:) = [m.success,m.collision+m.groundImpact,m.doneReason=="time_limit", ...
            m.inspected,m.finalPadDistance,m.duration];
    end
    rows(i,:) = [sum(perSeed(:,1:3),1),mean(perSeed(:,4:6),1)];
    fprintf("%-22s success %2d/%d\n",routerNames(i),rows(i,1),N);
end
T = array2table(rows,"VariableNames", ...
    ["Success","Crash","TimeLimit","MeanInspected","MeanFinalPadDistance_m","MeanDuration_s"]);
T = addvars(T,routerNames(:),'Before',1,'NewVariableNames',"Router");
fprintf("\n%d seeds per row, %d inspection points.\n",N,m.inspectionPoints);
disp(T);
writetable(T,fullfile("results","single_skill_baselines.csv"));

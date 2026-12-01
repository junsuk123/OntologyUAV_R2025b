% Compare the proposed landing policy with an ordinary PPO policy. No training.
%   proposed  cfg.landing.policy.actor ("ontology": node and edge MLPs wired by
%             the landing ontology)
%   baseline  cfg.landing.comparison.baseline ("mlp": one MLP from the 26-D
%             observation to the action, no graph)
% Both were trained with the same task, reward, observation, critic, PPO
% settings and seed; they are loaded from models/ as they are.
%
% 1. The two models: size, how fast they learned, cost of one decision.
% 2. The same test episodes for both (policy mean, no action noise) under the
%    conditions of uavrl.landing.comparisonConditions: the training
%    distribution and five conditions outside it. Paired by episode.
% Results: results/landing_comparison_models.csv, landing_comparison.csv,
%          landing_comparison_episodes.csv and two PNG figures.
clear; clc;
cfg = uavrl.defaultConfig();
proposedName = string(cfg.landing.policy.actor);
baselineName = string(cfg.landing.comparison.baseline);
assert(proposedName ~= baselineName, ...
    "cfg.landing.policy.actor and cfg.landing.comparison.baseline are the same actor.");
[proposed,proposedFile] = uavrl.landing.loadPolicy(cfg,proposedName);
[baseline,baselineFile] = uavrl.landing.loadPolicy(cfg,baselineName);
if isempty(proposed)
    error("No trained proposed policy (%s). Run train_landing_policy.",proposedFile);
end
if isempty(baseline)
    error("No trained baseline policy (%s). Run train_landing_baseline.",baselineFile);
end
nWorkers = uavrl.landing.ensurePool(cfg);
N = cfg.landing.comparison.episodes;
seeds = 5000000 + (1:N);        % test seeds: used neither for training nor for validation
if ~isfolder("results"), mkdir("results"); end

% ---- 1. The two models --------------------------------------------------------
hp = load(proposedFile,"history"); hb = load(baselineFile,"history");
models = [modelFacts("proposed",proposed,hp.history,cfg); modelFacts("baseline",baseline,hb.history,cfg)];
fprintf("=== Models ===\n");
disp(models);
writetable(models,fullfile("results","landing_comparison_models.csv"));

% ---- 2. Same episodes, six conditions -------------------------------------------
conditions = uavrl.landing.comparisonConditions(cfg);
rows = cell(numel(conditions),1);
episodes = cell(numel(conditions),1);
fprintf("=== Conditions ===\n");
for i = 1:numel(conditions)
    c = conditions(i);
    fprintf("  %-14s %s\n",c.name,c.description);
    [~,Tp] = uavrl.landing.evaluate(c.cfg,proposed,seeds,true,nWorkers);
    [~,Tb] = uavrl.landing.evaluate(c.cfg,baseline,seeds,true,nWorkers);
    a = Tp.Success; b = Tb.Success; both = a & b;
    [pLow,pHigh] = wilson(sum(a),N);
    [bLow,bHigh] = wilson(sum(b),N);
    rows{i} = table(string(c.name),100*mean(a),100*mean(b), ...
        sprintf("%.0f-%.0f",100*pLow,100*pHigh),sprintf("%.0f-%.0f",100*bLow,100*bHigh), ...
        sum(a & ~b),sum(~a & b),mcnemarExact(sum(a & ~b),sum(~a & b)), ...
        mean(Tp.Duration_s(both)),mean(Tb.Duration_s(both)), ...
        mean(Tp.TouchPosition_m(both)),mean(Tb.TouchPosition_m(both)), ...
        failureText(Tp.Outcome),failureText(Tb.Outcome), ...
        'VariableNames',["Condition","Proposed_pct","Baseline_pct","Proposed_CI95","Baseline_CI95", ...
        "OnlyProposedLands","OnlyBaselineLands","McNemar_p","Proposed_TimeToLand_s","Baseline_TimeToLand_s", ...
        "Proposed_TouchOffset_m","Baseline_TouchOffset_m","Proposed_Failures","Baseline_Failures"]);
    Tp.Controller = repmat(proposedName,N,1); Tb.Controller = repmat(baselineName,N,1);
    T = [Tp;Tb]; T.Condition = repmat(string(c.name),2*N,1);
    episodes{i} = T;
end
summary = vertcat(rows{:});
episodes = vertcat(episodes{:});
fprintf("\n=== Landing success on the same %d test episodes per condition (proposed = %s, baseline = %s) ===\n", ...
    N,proposedName,baselineName);
disp(summary(:,1:8));
fprintf("Time to land and touchdown offset are means over the episodes in which both landed.\n");
disp(summary(:,[1 9:14]));
writetable(summary,fullfile("results","landing_comparison.csv"));
writetable(episodes,fullfile("results","landing_comparison_episodes.csv"));

% All conditions outside the training distribution together.
stress = episodes(episodes.Condition ~= "nominal",:);
a = stress.Success(stress.Controller == proposedName);
b = stress.Success(stress.Controller == baselineName);
fprintf("Outside the training distribution, all %d episodes: proposed %.1f %%, baseline %.1f %%; " + ...
    "only proposed lands in %d, only baseline in %d (McNemar p = %.3g).\n", ...
    numel(a),100*mean(a),100*mean(b),sum(a & ~b),sum(~a & b),mcnemarExact(sum(a & ~b),sum(~a & b)));
fprintf("Each actor was trained once (one seed). A difference inside the confidence intervals, " + ...
    "or with a large p, is not evidence that one actor is better.\n");

% ---- Figures ---------------------------------------------------------------------
uavrl.landing.plotTraining({hp.history,hb.history},[proposedName,baselineName]);
exportgraphics(gcf,fullfile("results","landing_comparison_learning.png"),"Resolution",150);

figure("Name","Landing success by condition","Color","w");
rate = [summary.Proposed_pct,summary.Baseline_pct];
hBar = bar(rate); grid on; hold on;
for k = 1:2
    for i = 1:height(summary)
        success = round(rate(i,k)/100*N);
        [lo,hi] = wilson(success,N);
        plot(hBar(k).XEndPoints(i)*[1 1],100*[lo hi],"k-","LineWidth",1.2);
    end
end
xticklabels(strrep(summary.Condition,"_"," ")); ylim([0 105]);
ylabel("Landing success (%), 95 % interval");
legend(hBar,["proposed: "+proposedName,"baseline: "+baselineName],"Location","southwest");
title(sprintf("Same %d test episodes per condition, policy mean",N));
exportgraphics(gcf,fullfile("results","landing_comparison_success.png"),"Resolution",150);

function T = modelFacts(role,policy,history,cfg)
% Size, learning speed and decision cost of one trained policy.
reached = history.Iteration(history.ValidationSuccess >= 0.95);
stepsTo95 = nan;
if ~isempty(reached), stepsTo95 = history.TotalSteps(reached(1)); end
env = uavrl.landing.envReset(cfg,1);
uavrl.landing.act(policy,env,cfg,true);
n = 300; t0 = tic;
for k = 1:n, uavrl.landing.act(policy,env,cfg,true); end
decision = 1000*toc(t0)/n;
if policy.type == "ontology"
    input = "44 graph inputs derived from the 26-D observation";
elseif policy.type == "mlp"
    input = "26-D observation";
else
    input = "44 graph inputs";
end
T = table(string(role),string(policy.type),input,uavrl.landing.countParameters(policy.actor), ...
    history.TotalSteps(end),stepsTo95,100*max(history.ValidationSuccess),policy.iteration, ...
    history.Seconds(end),decision, ...
    'VariableNames',["Role","Actor","ActorInput","ActorParameters","TrainingSteps", ...
    "StepsToValidation95","BestValidation_pct","SavedIteration","TrainingTime_s","DecisionTime_ms"]);
end

function [low,high] = wilson(successes,n)
% 95 % Wilson score interval of a proportion.
z = 1.959964;
p = successes/n;
centre = (p+z^2/(2*n))/(1+z^2/n);
half = z*sqrt(p*(1-p)/n+z^2/(4*n^2))/(1+z^2/n);
low = max(0,centre-half); high = min(1,centre+half);
end

function p = mcnemarExact(onlyA,onlyB)
% Exact two-sided McNemar test on paired outcomes: are the episodes in which
% only one of the two lands split evenly?
n = onlyA+onlyB;
if n == 0, p = 1; return; end
k = 0:min(onlyA,onlyB);
p = min(1,2*sum(exp(gammaln(n+1)-gammaln(k+1)-gammaln(n-k+1)-n*log(2))));
end

function txt = failureText(outcome)
% Failed episodes by outcome, e.g. "unsafe_contact 3, lost 1".
names = ["unsafe_contact","ground_contact","lost","time_limit"];
parts = strings(0);
for name = names
    if any(outcome == name), parts(end+1) = name+" "+sum(outcome == name); end %#ok<AGROW>
end
txt = "none";
if ~isempty(parts), txt = strjoin(parts,", "); end
end

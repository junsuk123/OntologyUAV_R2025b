clear; clc;
cfg = uavrl.defaultConfig();
N = 10;

[agents,routerParams] = uavrl.loadModels(cfg);

rows = zeros(N,7);
for k=1:N
    [~,m] = uavrl.runEpisode(cfg,agents,routerParams,cfg.sim.seed+k,false);
    rows(k,:)=[m.success,m.collision,m.inspected,m.positionRMSE,m.minClearance, ...
        m.policySwitches,m.finalPadDistance];
end
T=array2table(rows,"VariableNames", ...
    ["Success","Collision","Inspected","PositionRMSE_m","MinClearance_m","PolicySwitches","FinalPadDistance_m"]);
disp(T);
fprintf("\nSuccess rate: %.1f %%\n",100*mean(T.Success));
fprintf("Mean inspection points inspected: %.1f of %d\n",mean(T.Inspected),m.inspectionPoints);
fprintf("Mean position RMSE: %.3f m\n",mean(T.PositionRMSE_m));
fprintf("Mean minimum clearance: %.3f m\n",mean(T.MinClearance_m));
writetable(T,fullfile("results","monte_carlo_metrics.csv"));

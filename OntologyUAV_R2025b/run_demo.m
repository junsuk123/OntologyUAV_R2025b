clearvars -except lastUAVLog lastUAVMetrics lastUAVWorld;
clc;
close all;

cfg = uavrl.defaultConfig();
cfg.visual.show = true;

[agents,routerParams] = uavrl.loadModels(cfg);
if ~isempty(routerParams), cfg.router.computeUncertainty = true; end

[logData,metrics,world] = uavrl.runEpisode(cfg,agents,routerParams, ...
    cfg.sim.seed,false);

disp(struct2table(metrics));
uavrl.visualize(logData,metrics,world,cfg);

lastUAVLog = logData;
lastUAVMetrics = metrics;
lastUAVWorld = world;
assignin("base","lastUAVLog",lastUAVLog);
assignin("base","lastUAVMetrics",lastUAVMetrics);
assignin("base","lastUAVWorld",lastUAVWorld);

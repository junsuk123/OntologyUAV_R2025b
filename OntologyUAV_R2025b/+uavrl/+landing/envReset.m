function env = envReset(cfg,seed)
% Start a landing episode. Deterministic in seed.
% The policy phase begins after a short hover (cfg.landing.scenario.warmup)
% in which the navigation filter settles and the tracker can start; that
% preparation is not part of the evaluated episode.
L=cfg.landing;
[env.world,env.state,env.scenario]=uavrl.landing.createScenario(cfg,seed);
env.ss=uavrl.initSensorState(cfg);
[env.s,env.ss]=uavrl.simulateSensors(env.state,env.world,env.ss,0,cfg);
env.est=uavrl.ekfInit(env.state,cfg);
env.est=uavrl.ekfStep(env.est,env.s,cfg.sim.dt,cfg);
env.perc=uavrl.landing.perceptionInit(cfg,env.scenario);
env.tick=0;
env.t=0;
env.yawRef=env.state.euler(3);
for i=1:round(L.scenario.warmup/cfg.sim.dt)
    env=uavrl.landing.simStep(env,[0;0;0],cfg);
end
env.t0=env.t;                                   % start of the policy phase
env.step=0;
env.maxSteps=round(L.scenario.duration/cfg.sim.controlDt);
env.done=false;
env.reason="";
env.previousAction=zeros(3,1);                  % the hover of the preparation
[~,~,env.progress]=uavrl.landing.reward(env.state,env.world,env.t,[0;0;0],[0;0;0], ...
    "",struct(),[],cfg);
env=uavrl.landing.observe(env,cfg);
end

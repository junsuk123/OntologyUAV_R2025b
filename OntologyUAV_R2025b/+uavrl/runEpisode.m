function [logData,metrics,world] = runEpisode(cfg,agents,routerParams,seed,collectRouter)
if nargin<2||isempty(agents), agents=struct(); end
if nargin<3, routerParams=[]; end
if nargin<4||isempty(seed), seed=cfg.sim.seed; end
if nargin<5, collectRouter=false; end
rng(seed,"twister");
world=uavrl.createWorld(cfg,seed);
state=uavrl.initVehicle(cfg,world,"mission");
sensorState=uavrl.initSensorState(cfg);
[s,sensorState]=uavrl.simulateSensors(state,world,sensorState,0,cfg);
est=uavrl.ekfInit(state,cfg);
est=uavrl.ekfStep(est,s,cfg.sim.dt,cfg);
O=uavrl.buildOntology(cfg);
skills=uavrl.skillNames();
N=cfg.sim.maxControlSteps;
logData.t=zeros(N,1); logData.p=zeros(N,3); logData.v=zeros(N,3);
logData.euler=zeros(N,3); logData.omega=zeros(N,3); logData.acc=zeros(N,3);
logData.pEst=zeros(N,3); logData.vEst=zeros(N,3);
logData.action=zeros(N,4); logData.policy=zeros(N,1);
logData.policyProb=zeros(N,numel(skills)); logData.reward=zeros(N,1);
logData.sensorQuality=zeros(N,4); logData.covTrace=zeros(N,1);
logData.minObstacle=zeros(N,1); logData.padDistance=zeros(N,1);
logData.inspected=false(N,numel(state.inspected));
logData.routerData=struct("X",{{}},"action",[],"oldLogp",[],"value",[],"reward",[],"done",[]);
prevPolicy=0;
mission=uavrl.missionStatus(state,world,0); prevRemaining=mission.remaining;
done=false; reason="time_limit";

for k=1:N
    t=(k-1)*cfg.sim.controlDt;
    [X,varX]=uavrl.buildNodeFeatures(est,state,s,world,t,cfg,O);
    [policyIdx,prob,value,meta]=uavrl.routePolicy(X,varX,O,routerParams, ...
        world,state,t,prevPolicy,cfg,collectRouter && ~isempty(routerParams));
    skill=skills{policyIdx};
    if policyIdx==6 && prevPolicy~=6, state.hoverAnchor=state.p; end
    obs=uavrl.buildSkillObservation(est,state,s,world,t,skill,state.hoverAnchor,cfg);
    key=matlab.lang.makeValidName(skill);
    if isfield(agents,key)
        actCell=getAction(agents.(key),{double(obs)});
        if iscell(actCell), act=double(actCell{1}); else, act=double(actCell); end
        act=act(:);
        if numel(act)~=4, act=zeros(4,1); end
        act=max(-1,min(1,act));
        cmd=act.*cfg.control.actionScale;
    else
        cmd=uavrl.skillController(skill,state,est,s,world,t,cfg);
    end

    for j=1:cfg.control.substeps
        state=uavrl.stepVehicle(state,cmd,world,cfg,cfg.sim.dt);
        tNow=t+j*cfg.sim.dt;
        [s,sensorState]=uavrl.simulateSensors(state,world,sensorState,tNow,cfg);
        est=uavrl.ekfStep(est,s,cfg.sim.dt,cfg);
    end
    wNow=uavrl.worldAtTime(world,t+cfg.sim.controlDt);
    padDist=norm(wNow.pad.position-state.p);
    [obsDist,~]=uavrl.minObstacleDistance(state.p,world,t+cfg.sim.controlDt);
    % Progress is measured along the mission, not straight to the pad: the
    % remaining path runs through the inspection points still to inspect.
    [state,newlyInspected]=uavrl.updateMission(state,world,cfg);
    mission=uavrl.missionStatus(state,world,t+cfg.sim.controlDt);
    progress=prevRemaining-mission.remaining;
    reward=1.0*progress-0.008*sum(cmd.^2)-0.015*norm(state.v-wNow.pad.velocityNow);
    reward=reward-0.25*max(0,1.2-obsDist)^2;
    reward=reward+cfg.mission.inspectBonus*newlyInspected;
    if policyIdx~=prevPolicy && prevPolicy~=0, reward=reward-0.12; end

    state.collision=obsDist<0.15;
    % One outcome per step, failures first. The ground clamp in stepVehicle
    % zeroes the sink rate, so a hard touchdown is judged from the recorded
    % impact speed; otherwise it would pass the low-velocity landing check.
    % A landing ends the mission only once every inspection point has been
    % inspected. Touching down earlier ends nothing: the vehicle can take
    % off again and finish the inspection.
    if state.collision
        reward=reward-60; done=true; reason="collision";
    elseif state.groundImpactSpeed>cfg.sim.maxTouchdownSpeed
        reward=reward-60; done=true; reason="ground_impact";
    elseif mission.surveyDone && ...
            norm(state.p(1:2)-wNow.pad.position(1:2))<0.55 && ...
            abs(state.p(3)-wNow.pad.position(3))<0.30 && ...
            norm(state.v-wNow.pad.velocityNow)<0.45
        reward=reward+100; done=true; reason="landing_success";
    elseif state.battery<0.08
        reward=reward-25; done=true; reason="low_battery";
    end
    if k==N && ~done
        reward=reward-15; reason="time_limit";
    end

    logData.t(k)=t+cfg.sim.controlDt;
    logData.p(k,:)=state.p';
    logData.v(k,:)=state.v';
    logData.euler(k,:)=state.euler';
    logData.omega(k,:)=state.omega';
    logData.acc(k,:)=state.acc';
    logData.pEst(k,:)=est.x(1:3)';
    logData.vEst(k,:)=est.x(4:6)';
    logData.action(k,:)=cmd';
    logData.policy(k)=policyIdx;
    logData.policyProb(k,:)=prob(:)';
    logData.reward(k)=reward;
    logData.sensorQuality(k,:)=s.quality;
    logData.covTrace(k)=trace(est.P);
    logData.minObstacle(k)=obsDist;
    logData.padDistance(k)=padDist;
    logData.inspected(k,:)=state.inspected;

    if collectRouter && ~isempty(routerParams)
        logData.routerData.X{end+1}=X;
        logData.routerData.action(end+1)=policyIdx;
        logData.routerData.oldLogp(end+1)=log(max(prob(policyIdx),1e-8));
        logData.routerData.value(end+1)=value;
        logData.routerData.reward(end+1)=reward;
        logData.routerData.done(end+1)=done;
    end

    prevRemaining=mission.remaining;
    prevPolicy=policyIdx;
    if done
        logData.t=logData.t(1:k); logData.p=logData.p(1:k,:);
        logData.v=logData.v(1:k,:); logData.euler=logData.euler(1:k,:);
        logData.omega=logData.omega(1:k,:); logData.acc=logData.acc(1:k,:);
        logData.pEst=logData.pEst(1:k,:); logData.vEst=logData.vEst(1:k,:);
        logData.action=logData.action(1:k,:); logData.policy=logData.policy(1:k);
        logData.policyProb=logData.policyProb(1:k,:); logData.reward=logData.reward(1:k);
        logData.sensorQuality=logData.sensorQuality(1:k,:); logData.covTrace=logData.covTrace(1:k);
        logData.minObstacle=logData.minObstacle(1:k); logData.padDistance=logData.padDistance(1:k);
        logData.inspected=logData.inspected(1:k,:);
        break
    end
end
logData.doneReason=reason;
metrics=uavrl.computeMetrics(logData,world,reason);
if ~isfolder("results"), mkdir("results"); end
save(fullfile("results","latestRun.mat"),"logData","metrics","world","cfg","-v7.3");
end

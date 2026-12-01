% Fast structural smoke test. No training required.
clear; clc;
cfg=uavrl.defaultConfig();
cfg.sim.duration=1;
cfg.sim.maxControlSteps=round(cfg.sim.duration/cfg.sim.controlDt);
world=uavrl.createWorld(cfg,123);
state=uavrl.initVehicle(cfg,world);
ss=uavrl.initSensorState(cfg);
[s,ss]=uavrl.simulateSensors(state,world,ss,0,cfg);
est=uavrl.ekfInit(state,cfg);
est=uavrl.ekfStep(est,s,cfg.sim.dt,cfg);
O=uavrl.buildOntology(cfg);
[X,varX]=uavrl.buildNodeFeatures(est,state,s,world,0,cfg,O);
assert(size(X,2)==O.nodeCount);
assert(all(size(varX)==size(X)));
assert(all(isfinite(est.x)));
assert(min(eig(est.P))>-1e-8);

% Closed loop: every baseline skill controller through the vehicle, sensor
% and estimator steps. (The checks above never advanced the dynamics.)
skills=uavrl.skillNames();
for i=1:numel(skills)
    t=0;
    for k=1:cfg.sim.maxControlSteps
        cmd=uavrl.skillController(skills{i},state,est,s,world,t,cfg);
        assert(numel(cmd)==4 && all(isfinite(cmd)));
        for j=1:cfg.control.substeps
            state=uavrl.stepVehicle(state,cmd,world,cfg,cfg.sim.dt);
            t=t+cfg.sim.dt;
            [s,ss]=uavrl.simulateSensors(state,world,ss,t,cfg);
            est=uavrl.ekfStep(est,s,cfg.sim.dt,cfg);
        end
    end
    assert(all(isfinite([state.p;state.v;state.euler;state.omega;est.x;est.euler])));
    assert(norm(est.x(1:3)-state.p)<2,"Position estimate diverged.");
end
fprintf("Base physics/sensor/EKF/ontology smoke test passed.\n");

% Mission bookkeeping: explore aims at the first point not yet inspected, a
% point counts within cfg.mission.inspectRadius, and the status follows.
st=uavrl.initVehicle(cfg,world);
K=size(world.frontiers,1);
assert(K>0 && numel(st.inspected)==K && ~any(st.inspected));
ms=uavrl.missionStatus(st,world,0);
assert(~ms.surveyDone && ms.fractionLeft==1 && isequal(ms.objective,world.frontiers(1,:)'));
for i=1:K
    assert(isequal(uavrl.skillTarget("explore",st,world,0,st.p),world.frontiers(i,:)'));
    st.p=world.frontiers(i,:)'+[1.01*cfg.mission.inspectRadius;0;0];
    [st,n]=uavrl.updateMission(st,world,cfg);
    assert(n==0,"A point outside the inspection radius was counted.");
    st.p=world.frontiers(i,:)'+[0.5*cfg.mission.inspectRadius;0;0];
    [st,n]=uavrl.updateMission(st,world,cfg);
    assert(n==1 && nnz(st.inspected)==i);
end
ms=uavrl.missionStatus(st,world,0);
w0=uavrl.worldAtTime(world,0);
assert(ms.surveyDone && ms.fractionLeft==0 && isequal(ms.objective,w0.pad.position));
assert(abs(ms.remaining-norm(w0.pad.position-st.p))<1e-9);
fprintf("Mission bookkeeping smoke test passed.\n");

% Skill training environment interface (what rlFunctionEnv will call).
for i=1:numel(skills)
    [obs,envData]=uavrl.skillReset(cfg,skills{i});
    assert(isa(obs,"double") && isequal(size(obs),[cfg.learning.skillObservationDim 1]));
    [obs,reward,isDone,envData]=uavrl.skillStep(zeros(4,1),envData,cfg,skills{i}); %#ok<ASGLU>
    assert(isa(obs,"double") && isequal(size(obs),[cfg.learning.skillObservationDim 1]));
    assert(isscalar(reward) && isfinite(reward) && islogical(isDone));
end
fprintf("Skill environment reset/step smoke test passed.\n");

if exist("dlarray","file")==2
    P=uavrl.rgatInit(cfg,O);
    [logits,value]=uavrl.rgatForward(P,dlarray(single(X)),O);
    q=double(extractdata(logits));
    pp=exp(q-max(q)); pp=pp/sum(pp);
    assert(numel(pp)==6 && abs(sum(pp)-1)<1e-5);
    assert(isscalar(value) && isfinite(extractdata(value)));
    fprintf("R-GAT forward smoke test passed.\n");
else
    fprintf("Deep Learning Toolbox not found: R-GAT test skipped.\n");
end

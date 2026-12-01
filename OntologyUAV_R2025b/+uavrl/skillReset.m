function [obs,envData] = skillReset(cfg,skillName)
world=uavrl.createWorld(cfg,randi(1e7));
state=uavrl.initVehicle(cfg,world,skillName);
sensorState=uavrl.initSensorState(cfg);
[s,sensorState]=uavrl.simulateSensors(state,world,sensorState,0,cfg);
est=uavrl.ekfInit(state,cfg);
est=uavrl.ekfStep(est,s,cfg.sim.dt,cfg);
envData=struct("world",world,"state",state,"sensorState",sensorState, ...
    "s",s,"est",est,"t",0,"stepCount",0,"skill",skillName, ...
    "holdPoint",state.p,"previousDistance",inf);
[target,~]=uavrl.skillTarget(skillName,state,world,0,state.p);
envData.previousDistance=norm(target-state.p);
obs=uavrl.buildSkillObservation(est,state,s,world,0,skillName,state.p,cfg);
end

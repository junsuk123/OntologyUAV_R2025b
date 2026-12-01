function [nextObs,reward,isDone,envData] = skillStep(action,envData,cfg,skillName)
if iscell(action), action=action{1}; end
a=double(action(:));
a=max(-1,min(1,a));
cmd=a.*cfg.control.actionScale;
for j=1:cfg.control.substeps
    envData.state=uavrl.stepVehicle(envData.state,cmd,envData.world,cfg,cfg.sim.dt);
    envData.t=envData.t+cfg.sim.dt;
    [envData.s,envData.sensorState]=uavrl.simulateSensors( ...
        envData.state,envData.world,envData.sensorState,envData.t,cfg);
    envData.est=uavrl.ekfStep(envData.est,envData.s,cfg.sim.dt,cfg);
end
envData.stepCount=envData.stepCount+1;
[reward,isDone,~,envData]=uavrl.skillReward(envData,cmd,cfg);
nextObs=uavrl.buildSkillObservation(envData.est,envData.state,envData.s, ...
    envData.world,envData.t,skillName,envData.holdPoint,cfg);
end

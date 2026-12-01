function obs = buildSkillObservation(est,state,s,world,t,skill,holdPoint,cfg)
[target,targetVel]=uavrl.skillTarget(skill,state,world,t,holdPoint);
rel=target-est.x(1:3);
relVel=targetVel-est.x(4:6);
w=uavrl.worldAtTime(world,t);
padRel=w.pad.position-est.x(1:3);
[dObs,~]=uavrl.minObstacleDistance(state.p,world,t);
[ct,he]=roadError(state.p,state.euler(3),world.road.centerline);
yawTarget=atan2(rel(2),rel(1));
yawErr=uavrl.wrapPi(yawTarget-est.euler(3));
obs=[rel/20; relVel/10; yawErr/pi; est.x(3)/15; dObs/20; ...
    ct/10; he/pi; padRel/20; s.quality(:); sqrt(trace(est.P))/10; ...
    norm(est.x(4:6))/10; est.euler(1)/0.6; est.euler(2)/0.6; state.battery; est.lastGPSAge/5];
obs=max(-5,min(5,obs));
% double: must match the default DataType of the rlNumericSpec observation
% spec, otherwise rlFunctionEnv rejects the reset/step outputs.
obs=double(obs(:));
end

function [ct,he]=roadError(p,yaw,road)
best=inf; closest=road(1,1:2); tangent=[1 0];
for i=1:size(road,1)-1
    a=road(i,1:2); b=road(i+1,1:2); d=b-a;
    u=max(0,min(1,dot(p(1:2)'-a,d)/(dot(d,d)+eps)));
    c=a+u*d; e=norm(p(1:2)'-c);
    if e<best, best=e; closest=c; tangent=d/norm(d); end
end
sg=sign(tangent(1)*(p(2)-closest(2))-tangent(2)*(p(1)-closest(1)));
ct=best*sg;
he=uavrl.wrapPi(atan2(tangent(2),tangent(1))-yaw);
end

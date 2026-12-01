function [r,done,reason,envData] = skillReward(envData,cmd,cfg)
state=envData.state; world=envData.world; t=envData.t; skill=envData.skill;
[target,targetVel]=uavrl.skillTarget(skill,state,world,t,envData.holdPoint);
dist=norm(target-state.p);
progress=envData.previousDistance-dist;
envData.previousDistance=dist;
[dObs,~]=uavrl.minObstacleDistance(state.p,world,t);
r=1.4*progress-0.012*sum(cmd.^2)-0.025*norm(state.v-targetVel);
[ct,he]=roadError(state.p,state.euler(3),world.road.centerline);
switch string(skill)
    case "roadFollow"
        r=r-0.16*abs(ct)-0.08*abs(he);
    case "obstacleAvoid"
        r=r-0.5*max(0,2.5-dObs)^2;
    case "explore"
        r=r+0.015*norm(state.v);
    case "landing"
        w=uavrl.worldAtTime(world,t);
        relV=state.v-w.pad.velocityNow;
        r=r-0.15*norm(relV)-0.05*abs(state.p(3)-w.pad.position(3));
    case "hover"
        r=r-0.5*norm(state.p-envData.holdPoint)-0.25*norm(state.v);
end
done=false; reason="running";
% groundImpactSpeed is the sink rate recorded by stepVehicle before its ground
% clamp zeroes v(3); state.v alone can no longer show a hard vertical impact.
crashed=dObs<0.15 || state.groundImpactSpeed>cfg.sim.maxTouchdownSpeed || ...
    (state.p(3)<=0.181 && norm(state.v)>1.0);
if crashed
    % A crash is never also a success, so the checks below are skipped.
    r=r-60; done=true; reason="collision_or_ground_impact";
elseif strcmp(skill,"landing")
    w=uavrl.worldAtTime(world,t);
    if norm(state.p(1:2)-w.pad.position(1:2))<0.55 && ...
            abs(state.p(3)-w.pad.position(3))<0.30 && ...
            norm(state.v-w.pad.velocityNow)<0.45
        r=r+60; done=true; reason="landing_success";
    end
elseif strcmp(skill,"hover")
    % Hover has only its own success test. Its target is the hold point the
    % episode starts on, so falling through to the generic dist<0.8 test
    % ended every hover episode on step 1 with a bonus, whatever the action.
    if norm(state.p-envData.holdPoint)<0.35 && norm(state.v)<0.25
        r=r+15; done=true; reason="hover_success";
    end
elseif dist<0.8
    r=r+20; done=true; reason="target_reached";
end
if envData.stepCount>=cfg.training.stepsPerEpisode
    done=true; reason="time_limit";
end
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

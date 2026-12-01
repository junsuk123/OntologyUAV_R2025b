function a = skillController(skill,state,est,s,world,t,cfg)
% Deterministic fallback controller for smoke testing and router debugging.
hold=state.hoverAnchor;
aLim=cfg.control.actionScale(1:3);
[target,targetVel]=uavrl.skillTarget(skill,state,world,t,hold);
e=target-est.x(1:3);
ev=targetVel-est.x(4:6);
a=1.0*e+1.35*ev;
a=max(-aLim,min(aLim,a));
if strcmp(skill,"obstacleAvoid")
    [d,bearing]=uavrl.minObstacleDistance(state.p,world,t);
    if d<5
        rep=2.8*(5-d)*[-cos(bearing);-sin(bearing);0.15];
        a=a+rep;
    end
end
if strcmp(skill,"landing")
    w=uavrl.worldAtTime(world,t);
    if norm(w.pad.position(1:2)-state.p(1:2))<0.45
        % Final descent: track a sink rate relative to the pad that slows to
        % 0.25 m/s at touchdown height. (A fixed downward acceleration here
        % reached the ground at 2-3 m/s.)
        height=max(0,est.x(3)-w.pad.position(3));
        sinkRate=max(0.25,min(1.5,0.8*height));
        a(3)=2.0*(w.pad.velocityNow(3)-sinkRate-est.x(6));
    end
end
% Return what the vehicle will actually execute: stepVehicle clips to the
% same limits, and the log and the control-effort reward use this value.
a=max(-aLim,min(aLim,a));
if strcmp(skill,"hover")
    yawRate=0.5*uavrl.wrapPi(-est.euler(3));
elseif norm(e(1:2))>1.5
    yawRate=1.2*uavrl.wrapPi(atan2(e(2),e(1))-est.euler(3));
else
    % The bearing to a target almost directly below/above is noise; hold yaw.
    yawRate=0;
end
a=[a;max(-cfg.control.actionScale(4),min(cfg.control.actionScale(4),yawRate))];
end

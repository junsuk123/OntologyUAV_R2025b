function env = simStep(env,accel,cfg)
% One simulation step (cfg.sim.dt) of the landing environment: vehicle,
% sensors, navigation filter and perception pipeline.
%   accel  commanded net acceleration in ENU, held over the step
% Yaw is not a policy output: a fixed loop holds the initial heading.
yawRate=cfg.landing.policy.yawHoldGain*uavrl.wrapPi(env.yawRef-env.est.euler(3));
env.state=uavrl.stepVehicle(env.state,[accel(:);yawRate],env.world,cfg,cfg.sim.dt);
env.tick=env.tick+1;
env.t=env.tick*cfg.sim.dt;
[env.s,env.ss]=uavrl.simulateSensors(env.state,env.world,env.ss,env.t,cfg);
env.est=uavrl.ekfStep(env.est,env.s,cfg.sim.dt,cfg);
env.perc=uavrl.landing.perceptionStep(env.perc,env.state,env.est,env.s,env.world,env.t,cfg);
end

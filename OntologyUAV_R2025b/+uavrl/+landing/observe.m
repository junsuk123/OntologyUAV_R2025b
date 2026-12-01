function env = observe(env,cfg)
% Refresh what the policy sees at the current time: the observation message,
% the 26-D observation and the 44 graph inputs derived from it.
env.msg=uavrl.landing.observationMsg(env.perc,env.t,cfg);
env.obs=uavrl.landing.observationVector(env.msg,cfg);
env.U=uavrl.landing.graphInputs(env.obs,cfg);
end

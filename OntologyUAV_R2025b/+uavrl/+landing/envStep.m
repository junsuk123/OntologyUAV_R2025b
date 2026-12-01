function [env,reward,done,info] = envStep(env,action,cfg)
% One control step (cfg.sim.controlDt) of the landing environment.
%   action  commanded net acceleration in ENU (m/s^2)
%   done    the episode ended; info.reason says how:
%             "landing_success"  first contact with the pad inside all tolerances
%             "unsafe_contact"   contact with the pad outside a tolerance
%             "ground_contact"   touched the ground beside the pad
%             "lost"             left the task volume
%             "time_limit"       not a failure of the dynamics: info.terminal
%                                is false and the value is bootstrapped
aMax=cfg.control.actionScale(1:3);
action=max(-aMax,min(aMax,action(:)));
previous=env.progress;
reason=""; touch=struct();
for j=1:cfg.control.substeps
    w=uavrl.worldAtTime(env.world,env.t);
    heightBefore=env.state.p(3)-w.pad.position(3)-cfg.landing.pad.contactHeight;
    env=uavrl.landing.simStep(env,action,cfg);
    [reason,touch]=uavrl.landing.contactCheck(env.state,heightBefore,env.world,env.t,cfg);
    if reason~="", break; end
end
env.step=env.step+1;
[reward,terms,env.progress]=uavrl.landing.reward(env.state,env.world,env.t, ...
    action,env.previousAction,reason,touch,previous,cfg);
env.previousAction=action;
done=reason~="";
if ~done && env.step>=env.maxSteps
    done=true; reason="time_limit";
end
env=uavrl.landing.observe(env,cfg);
env.done=done;
env.reason=reason;
info.reason=reason;
info.terminal=done && reason~="time_limit";
info.touch=touch;
info.terms=terms;
end

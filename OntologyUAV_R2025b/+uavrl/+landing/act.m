function [a,z,logp,mu,aux] = act(pol,env,cfg,deterministic)
% Action of a policy for the current observation of env.
%   a     commanded net acceleration in ENU (m/s^2), a = aMax.*tanh(z)
%   z     latent action; z = mu when deterministic, else z ~ N(mu,sigma^2)
%   logp  log density of z (the quantity PPO uses)
% pol.type "reference" is the hand-written controller on the same message.
aMax=cfg.control.actionScale(1:3);
aux=struct();
if pol.type=="reference"
    a=uavrl.landing.referenceController(env.msg,cfg);
    z=atanh(max(-0.999,min(0.999,a./aMax)));
    mu=z; logp=0;
    return
end
if pol.type=="mlp", in=env.obs; else, in=env.U; end
if nargout>4
    [mu,aux]=uavrl.landing.actorForward(pol.actor,in,pol.O);
else
    mu=uavrl.landing.actorForward(pol.actor,in,pol.O);
end
P=cfg.landing.policy;
logStd=max(P.minLogStd,min(P.maxLogStd,pol.actor.logStd));
sigma=exp(logStd);
if deterministic
    z=mu;
else
    z=mu+sigma.*randn(3,1);
end
logp=sum(-0.5*((z-mu)./sigma).^2-logStd-0.5*log(2*pi));
a=aMax.*tanh(z);
end

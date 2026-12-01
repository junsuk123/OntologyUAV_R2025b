function [loss,gradients,kl,entropy] = actorLoss(A,in,z,oldLogp,advantage,O,cfg)
% PPO clipped surrogate for the actor (call through dlfeval).
% One loss for the whole actor: with the "ontology" actor every node, edge
% and head MLP is trained jointly by this policy loss; there is no per-module
% target. The probability ratio is taken on the stored latent actions z.
P=cfg.landing.policy; H=cfg.landing.ppo;
mu=uavrl.landing.actorForward(A,in,O);
logStd=max(P.minLogStd,min(P.maxLogStd,A.logStd));
logp=sum(-0.5*((z-mu)./exp(logStd)).^2-logStd-0.5*log(2*pi),1);
ratio=exp(logp-oldLogp);
clipped=max(1-H.clip,min(1+H.clip,ratio));
surrogate=min(ratio.*advantage,clipped.*advantage);
entropy=sum(logStd+0.5*log(2*pi*exp(1)));      % of the latent Gaussian
loss=-mean(surrogate)-H.entropyWeight*entropy;
gradients=dlgradient(loss,A);
kl=mean(oldLogp-logp);
end

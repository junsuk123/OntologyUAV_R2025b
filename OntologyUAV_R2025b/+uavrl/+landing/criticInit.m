function C = criticInit(cfg)
% Critic: an ordinary MLP on the 26-D observation, the same for every actor.
% It has its own parameters, so the value loss never reaches the actor.
% Its output is the value in normalised units (see uavrl.landing.train).
sizes=[26,cfg.landing.policy.criticHidden,1];
n=numel(sizes)-1;
C.W=cell(1,n); C.b=cell(1,n);
for i=1:n
    gain=1; if i==n, gain=0.1; end
    C.W{i}=gain*randn(sizes(i+1),sizes(i))/sqrt(sizes(i));
    C.b{i}=zeros(sizes(i+1),1);
end
end

function [pol,file] = loadPolicy(cfg,actor)
% Trained landing policy of one actor type from models/, or [] when there is
% none. actor defaults to cfg.landing.policy.actor.
% A policy only fits the observation, graph and network settings it was
% trained with; a difference from cfg is reported.
if nargin<2, actor=cfg.landing.policy.actor; end
file=fullfile("models","landingPolicy_"+actor+".mat");
pol=[];
if ~isfile(file), return; end
S=load(file,"policy");
pol=S.policy;
trained=pol.cfg.landing;
now=cfg.landing;
% The policy runs with the actor type and graph it was saved with.
now.policy.actor=trained.policy.actor;
changed=strings(0);
for name=["obs","camera","contact","pad","policy"]
    if ~isequal(trained.(name),now.(name)), changed(end+1)="cfg.landing."+name; end %#ok<AGROW>
end
if ~isequal(pol.cfg.control.actionScale,cfg.control.actionScale)
    changed(end+1)="cfg.control.actionScale";
end
if ~isempty(changed)
    warning("uavrl:landing:policyMismatch", ...
        "The policy in %s was trained with different settings (%s). Re-run train_landing_policy.", ...
        file,strjoin(changed,", "));
end
end

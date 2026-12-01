function [r,terms,progress] = reward(state,world,t,action,previousAction,reason,touch,previous,cfg)
% Reward of one control step, from simulator truth (cfg.landing.reward).
% The same function for every actor. previous is the progress struct of the
% step before ([] at the start of an episode: no progress term then);
% previousAction is the action of the step before.
L=cfg.landing; W=L.reward;
w=uavrl.worldAtTime(world,t);
rel=state.p-w.pad.position;
vRel=state.v-w.pad.velocityNow;
d=norm(rel(1:2));
h=max(0,rel(3)-L.pad.contactHeight);
% Height that still counts as progress: below the funnel around the pad axis
% there is nothing to gain by descending further.
progress.d=d;
progress.he=max(h,W.funnelSlope*max(0,d-W.funnelRadius));

terms.progress=0;
if ~isempty(previous)
    terms.progress=W.distance*(previous.d-progress.d)+W.height*(previous.he-progress.he);
end
terms.time=-W.time;
aMax=cfg.control.actionScale(1:3);
terms.control=-W.control*mean((action(:)./aMax).^2);
terms.actionRate=-W.actionRate*mean(((action(:)-previousAction(:))./aMax).^2);
terms.relativeSpeed=-W.relativeSpeed*min(1,norm(vRel(1:2))/W.relativeSpeedRef)*exp(-h/W.nearHeight);
terms.sink=-W.sinkExcess*max(0,-vRel(3)-(W.sinkAllowed(1)+W.sinkAllowed(2)*h));
terms.view=0;
if h>W.viewMinHeight && ~uavrl.landing.markerInView(state,w,cfg)
    terms.view=-W.outOfView;
end
terms.terminal=0;
switch reason
    case "landing_success"
        terms.terminal=W.success+W.precision*(1-touch.position/L.contact.position);
    case "unsafe_contact"
        terms.terminal=W.unsafeBase-W.unsafeScale*min(1,max(0,touch.excess-1));
    case "ground_contact"
        terms.terminal=-W.groundContact;
    case "lost"
        terms.terminal=-W.lost;
end
r=terms.progress+terms.time+terms.control+terms.actionRate+terms.relativeSpeed+ ...
    terms.sink+terms.view+terms.terminal;
end

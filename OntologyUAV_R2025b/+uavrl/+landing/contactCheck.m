function [reason,touch] = contactCheck(state,heightBefore,world,t,cfg)
% Whether the episode ends at the true state, and how (see envStep).
% The pad is a square surface; the vehicle touches it when its body origin
% is cfg.landing.pad.contactHeight above the surface, inside the square.
% Touchdown is judged at first contact, from simulator truth:
%   touch.position         horizontal offset from the pad centre (m)
%   touch.horizontalSpeed  horizontal speed relative to the pad (m/s)
%   touch.sinkRate         sink rate relative to the pad (m/s)
%   touch.tilt             vehicle tilt (rad)
%   touch.excess           largest of the four as a fraction of its tolerance
%   touch.sideEntry        reached the pad from the side, below its surface
L=cfg.landing; T=L.contact;
reason=""; touch=struct();
w=uavrl.worldAtTime(world,t);
rel=state.p-w.pad.position;
height=rel(3)-L.pad.contactHeight;
if all(abs(rel(1:2))<=L.pad.halfSize) && height<=0
    vRel=state.v-w.pad.velocityNow;
    touch.position=norm(rel(1:2));
    touch.horizontalSpeed=norm(vRel(1:2));
    touch.sinkRate=max(0,-vRel(3));
    touch.tilt=acos(cos(state.euler(1))*cos(state.euler(2)));
    touch.sideEntry=heightBefore<-0.03;
    touch.excess=max([touch.position/T.position,touch.horizontalSpeed/T.horizontalSpeed, ...
        touch.sinkRate/T.sinkRate,touch.tilt/T.tilt]);
    if touch.excess<=1 && ~touch.sideEntry
        reason="landing_success";
    else
        reason="unsafe_contact";
    end
elseif state.p(3)<=0.18+1e-9          % ground level of stepVehicle
    reason="ground_contact";
elseif norm(rel(1:2))>L.scenario.maxRange || rel(3)>L.scenario.maxHeight
    reason="lost";
end
end

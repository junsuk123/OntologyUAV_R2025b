function [state,newlyInspected] = updateMission(state,world,cfg)
% Mark the inspection points the vehicle is currently close enough to.
% A point counts once the true position has been within
% cfg.mission.inspectRadius of it; the order of the visits is free.
%   newlyInspected  number of points inspected by this call
d=vecnorm(world.frontiers'-state.p,2,1);
hit=~state.inspected & d<cfg.mission.inspectRadius;
state.inspected=state.inspected|hit;
newlyInspected=nnz(hit);
end

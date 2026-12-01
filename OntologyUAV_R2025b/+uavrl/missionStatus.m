function m = missionStatus(state,world,t)
% Where the mission stands. The mission is: inspect every point in
% world.frontiers, then land on the moving pad.
%   m.surveyDone         true once every inspection point has been inspected
%   m.fractionLeft       share of the inspection points still to inspect
%   m.objective          3x1 current objective: the first inspection point
%                        not yet inspected, or the pad when none is left
%   m.objectiveDistance  distance from the vehicle to that objective (m)
%   m.remaining          path length vehicle -> points left, in list order
%                        -> pad (m); the router reward is its decrease
w=uavrl.worldAtTime(world,t);
todo=find(~state.inspected);
path=[state.p,world.frontiers(todo,:)',w.pad.position];
seg=vecnorm(diff(path,1,2),2,1);
m.surveyDone=isempty(todo);
m.fractionLeft=numel(todo)/max(1,numel(state.inspected));
m.objective=path(:,2);
m.objectiveDistance=seg(1);
m.remaining=sum(seg);
end

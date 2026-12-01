function [target,targetVel] = skillTarget(skill,state,world,t,holdPoint)
w=uavrl.worldAtTime(world,t);
targetVel=zeros(3,1);
switch string(skill)
    case "cruise"
        target=world.goal(:);
    case "roadFollow"
        [target,~]=lookaheadRoad(state.p,world.road.centerline,2.2);
        target(3)=5.0;
    case "obstacleAvoid"
        target=world.goal(:);
    case "explore"
        % The first inspection point not yet inspected. With none left the
        % skill has nothing to do and holds the last one.
        j=find(~state.inspected,1);
        if isempty(j), j=size(world.frontiers,1); end
        target=world.frontiers(j,:)';
    case "landing"
        dxy=norm(w.pad.position(1:2)-state.p(1:2));
        target=w.pad.position+[0;0;max(0.35,min(3.0,0.35+0.35*dxy))];
        targetVel=w.pad.velocityNow;
    case "hover"
        target=holdPoint(:);
    otherwise
        target=world.goal(:);
end
end

function [q,idx] = lookaheadRoad(p,road,L)
best=inf; idx=1; q=road(1,:)';
for i=1:size(road,1)-1
    a=road(i,1:2); b=road(i+1,1:2); d=b-a;
    u=max(0,min(1,dot(p(1:2)'-a,d)/(dot(d,d)+eps)));
    c=a+u*d; e=norm(p(1:2)'-c);
    if e<best, best=e; idx=i; q=[c';0]; end
end
d=road(idx+1,1:2)-road(idx,1:2); d=d/norm(d);
q(1:2)=q(1:2)+L*d';
end

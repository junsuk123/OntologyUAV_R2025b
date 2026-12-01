function [dmin,bearing] = minObstacleDistance(p,world,t)
w=uavrl.worldAtTime(world,t);
boxes=[w.buildings;w.staticObstacles;w.dynamicObstacles];
dmin=inf; vec=[1;0;0];
for i=1:size(boxes,1)
    b=boxes(i,:);
    closest=[max(b(1),min(b(2),p(1))); ...
             max(b(3),min(b(4),p(2))); ...
             max(b(5),min(b(6),p(3)))];
    dv=p-closest;
    d=norm(dv);
    if d<dmin
        dmin=d; vec=closest-p;
    end
end
if isempty(boxes), dmin=100; end
bearing=atan2(vec(2),vec(1));
dmin=max(0,dmin-0.35);
end

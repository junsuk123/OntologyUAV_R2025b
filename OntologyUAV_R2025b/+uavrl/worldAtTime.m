function w = worldAtTime(world,t)
w=world;
shift=0.8*sin(0.22*t);
b=world.dynamicObstacleBase;
w.dynamicObstacles=b+[0 0 shift shift 0 0];
w.pad.position=world.pad.p0+world.pad.velocity*t+ ...
    world.pad.amplitude.*sin(world.pad.frequency*t);
w.pad.velocityNow=world.pad.velocity+ ...
    world.pad.amplitude.*world.pad.frequency.*cos(world.pad.frequency*t);
end

function world = createWorld(cfg,seed)
if nargin>1, rng(seed,"twister"); end
world.bounds=[-22 23;-15 15;0 22];

% AABB format: [xmin xmax ymin ymax zmin zmax], ENU metres.
world.buildings=[
    -10 -6  3  9  0 13;
     -3  1  4 10  0 19;
      4  8  4 10  0 15;
     10 14 -9 -4  0 12;
      0  3 -10 -6 0 16;
     -8 -4 -10 -6 0  9;
     16 19  5 10  0 14;
    -17 -13 5 10  0 11];

world.staticObstacles=[
    -0.7 0.2 -1.0 0.0 0.0 2.2;
     5.2 5.9  2.0 2.7 0.0 1.8;
     8.0 8.5 -2.5 -1.8 0.0 2.0];

world.dynamicObstacleBase=[3.0 3.7 -3.8 -3.1 0 1.6];
world.road.centerline=[
    -17 0 0;
    -12 0 0;
     -7 0 0;
     -2 0 0;
      3 0.8 0;
      8 1.8 0;
     13 2.2 0;
     18 2.2 0];
world.goal=[14;2.2;5.0];
% Inspection points of the mission, one per row, in the order the explore
% skill takes them: south side of the canyon, mouth of the south gap, mouth
% of the north gap. They lie well off the direct start-to-pad line (the
% nearest is 3.8 m from it), so the skills that fly straight to the goal or
% the pad never pass through them, and the legs start -> 1 -> 2 -> 3 -> pad
% are clear of the buildings.
% The positions allow for how the baseline controller flies a leg: it
% saturates each axis separately, so it leaves a point diagonally and swings
% wide. With the last point further into the north gap (y >= 6) the way to
% the pad passed within 0.5 m of the building next to the pad.
world.frontiers=[-7 -3 8;5.5 -4 6;10.5 5 7];
world.pad.p0=[17;2.2;0.25];
world.pad.velocity=[-0.12;0.05;0];
world.pad.amplitude=[0.25;0.35;0];
world.pad.frequency=[0.12;0.08;0];
world.weather=cfg.env.weather;
world.weather.fog=max(0,min(0.45,world.weather.fog+0.03*randn));
world.weather.rain=max(0,min(0.3,world.weather.rain+0.02*randn));
world.weather.light=max(0.25,min(1,world.weather.light+0.04*randn));
world.seed=seed;
end

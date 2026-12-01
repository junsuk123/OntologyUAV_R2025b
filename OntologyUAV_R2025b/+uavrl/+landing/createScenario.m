function [world,state,scenario] = createScenario(cfg,seed)
% World and initial vehicle state of one landing episode: open ground, a
% landing platform that moves with a fixed heading and speed plus a sway, and
% the vehicle above it with the marker inside the camera image.
% Deterministic in seed (createWorld seeds the generator).
L=cfg.landing; S=L.scenario;
world=uavrl.createWorld(cfg,seed);
world.buildings=zeros(0,6);
world.staticObstacles=zeros(0,6);
world.dynamicObstacleBase=zeros(0,6);

heading=2*pi*rand;
speed=S.padSpeed(1)+diff(S.padSpeed)*rand;
world.pad.p0=[0;0;L.pad.height];
world.pad.velocity=speed*[cos(heading);sin(heading);0];
world.pad.amplitude=[S.padSwayAmplitude(1)+diff(S.padSwayAmplitude)*rand(2,1);0];
world.pad.frequency=[S.padSwayFrequency(1)+diff(S.padSwayFrequency)*rand(2,1);0];

state=uavrl.initVehicle(cfg,world,"mission");
w0=uavrl.worldAtTime(world,0);
h0=S.height(1)+diff(S.height)*rand;
% Half-footprint of the image on the pad plane, vehicle level, yaw 0:
% image x lies along world X, image y along world Y.
footprint=h0*[tan(L.camera.hfov/2);(L.camera.height/2)/L.camera.fy];
offset=S.offsetFraction*footprint.*(2*rand(2,1)-1);
direction=2*pi*rand;
state.p=w0.pad.position+[offset;h0+L.pad.contactHeight];
state.v=w0.pad.velocityNow+S.relativeSpeed*rand*[cos(direction);sin(direction);0];
state.hoverAnchor=state.p;

% Exogenous image outage (no frames received), in episode time.
scenario.outage=[inf inf];
if rand<S.outageProbability
    start=S.warmup+S.outageStart(1)+diff(S.outageStart)*rand;
    scenario.outage=[start,start+S.outageDuration(1)+diff(S.outageDuration)*rand];
end
scenario.seed=seed;
scenario.padHeading=heading;
scenario.padSpeed=speed;
scenario.initialHeight=h0;
scenario.initialOffset=offset;
end

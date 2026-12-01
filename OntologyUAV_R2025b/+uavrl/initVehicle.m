function s = initVehicle(cfg,world,skillName)
if nargin<3, skillName="mission"; end
s.p=[-15;-1.5;5.2]+0.25*randn(3,1);
s.v=[0.4;0;0]+0.15*randn(3,1);
s.euler=[0;0;0];
s.omega=zeros(3,1);
s.yawCmd=0;
s.motorThrust=ones(4,1)*(cfg.vehicle.mass*cfg.gravity/4);
s.acc=zeros(3,1);
s.windOU=zeros(3,1);
s.battery=1.0;
s.collision=false;
s.groundImpactSpeed=0;   % largest sink rate at ground contact so far (m/s)
s.hoverAnchor=s.p;
s.inspected=false(1,size(world.frontiers,1));   % mission progress, see updateMission
if strcmp(skillName,"landing")
    w=uavrl.worldAtTime(world,0);
    s.p=w.pad.position+[-4;0;4.5];
    s.v=w.pad.velocityNow+[0;0;0];
end
end

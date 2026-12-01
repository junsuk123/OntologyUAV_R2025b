function s = stepVehicle(s,aCmd,world,cfg,dt)
% 6-DOF rigid-body quadrotor with motor lag and inner attitude PD.
% Read the yaw-rate channel before aCmd is truncated to its 3 acceleration terms.
yawRate=max(-cfg.control.actionScale(4),min(cfg.control.actionScale(4),aCmd(4)));
aCmd=max(-cfg.control.actionScale(1:3),min(cfg.control.actionScale(1:3),aCmd(1:3)));

s.yawCmd=uavrl.wrapPi(s.yawCmd+yawRate*dt);
fDesired=aCmd+[0;0;cfg.gravity];
fDesired(3)=max(2.0,fDesired(3));
b3=fDesired/norm(fDesired);
b1c=[cos(s.yawCmd);sin(s.yawCmd);0];
b2=cross(b3,b1c);
if norm(b2)<1e-5, b2=[0;1;0]; end
b2=b2/norm(b2);
b1=cross(b2,b3); b1=b1/norm(b1);
Rdes=[b1 b2 b3];
eulDes=uavrl.eulerFromRotm(Rdes);
eErr=uavrl.wrapPi(eulDes-s.euler);
eErr(1:2)=max(-cfg.vehicle.maxTilt,min(cfg.vehicle.maxTilt,eErr(1:2)));
tauCmd=cfg.vehicle.KpAtt(:).*eErr-cfg.vehicle.KdAtt(:).*s.omega;
tauCmd(3)=tauCmd(3)+0.7*(yawRate-s.omega(3));
Tcmd=cfg.vehicle.mass*norm(fDesired);

L=cfg.vehicle.arm;
x=[L;0;-L;0]; y=[0;L;0;-L]; spin=[1;-1;1;-1];
B=[ones(1,4);y';-x';(spin*cfg.vehicle.kYaw)'];
% Priority allocation: collective thrust and roll/pitch torque first, yaw
% torque only from whatever rotor headroom is left. Solving B\[T;tau] and
% clipping each rotor lets a yaw demand (yaw authority is tiny: kYaw) drive
% one rotor pair to zero and the other to maximum, which takes away altitude
% and tilt control for as long as the yaw error lasts.
fMax=cfg.vehicle.maxRotorThrust;
base=B\[Tcmd;tauCmd(1:2);0];
yawDir=B\[0;0;0;1];                      % rotor thrust change per unit yaw torque
lim=[(0-base)./yawDir,(fMax-base)./yawDir];
tauYawMin=min(0,max(min(lim,[],2)));
tauYawMax=max(0,min(max(lim,[],2)));
tauYaw=max(tauYawMin,min(tauYawMax,tauCmd(3)));
rotorCmd=max(0,min(fMax,base+tauYaw*yawDir));
s.motorThrust=s.motorThrust+dt/cfg.vehicle.motorTau*(rotorCmd-s.motorThrust);

R=uavrl.rotationZYX(s.euler);
% OU turbulence approximation plus mean wind.
tauWind=1.8;
s.windOU=s.windOU+(-s.windOU/tauWind)*dt+ ...
    cfg.env.weather.turbulence*sqrt(dt)*randn(3,1);
wind=cfg.env.weather.windMean+s.windOU;
Fworld=R*[0;0;sum(s.motorThrust)]-[0;0;cfg.vehicle.mass*cfg.gravity] ...
    -diag(cfg.vehicle.drag)*(s.v-wind);
acc=Fworld/cfg.vehicle.mass;
motorTau=B(2:4,:)*s.motorThrust;
omegaDot=cfg.vehicle.J\(motorTau-cross(s.omega,cfg.vehicle.J*s.omega));
phi=s.euler(1); theta=s.euler(2);
E=[1 sin(phi)*tan(theta) cos(phi)*tan(theta); ...
   0 cos(phi) -sin(phi); ...
   0 sin(phi)/cos(theta) cos(phi)/cos(theta)];
eulerDot=E*s.omega;

s.p=s.p+s.v*dt+0.5*acc*dt^2;
s.v=s.v+acc*dt;
s.omega=s.omega+omegaDot*dt;
s.euler=s.euler+eulerDot*dt;
s.euler(1:2)=max(-deg2rad(55),min(deg2rad(55),s.euler(1:2)));
s.euler(3)=uavrl.wrapPi(s.euler(3));
s.acc=acc;
s.battery=max(0,s.battery-dt*(0.00012+0.000025*sum(s.motorThrust.^1.5)));
if s.p(3)<0.18
    s.p(3)=0.18;
    if s.v(3)<0
        % Remember how hard the ground was hit before the clamp erases the
        % sink rate, so a crash landing cannot pass a low-velocity check.
        s.groundImpactSpeed=max(s.groundImpactSpeed,-s.v(3));
        s.v(3)=0;
    end
end
s.v=max(-cfg.vehicle.maxSpeed,min(cfg.vehicle.maxSpeed,s.v));
s.omega=max(-cfg.vehicle.maxRate,min(cfg.vehicle.maxRate,s.omega));
end

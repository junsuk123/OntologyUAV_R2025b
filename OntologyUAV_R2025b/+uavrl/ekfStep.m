function est = ekfStep(est,s,dt,cfg)
% Complementary attitude estimator + translational EKF.
% Fuses GNSS, VIO surrogate, LIO surrogate and barometric altitude.
g=cfg.gravity;
gyro=s.imu.gyro;
acc=s.imu.accel;
% Propagate with the same ZYX Euler kinematics as the plant (stepVehicle).
% Body rates are not Euler rates once the vehicle is tilted.
phi=est.euler(1); theta=max(-1.4,min(1.4,est.euler(2)));
E=[1 sin(phi)*tan(theta) cos(phi)*tan(theta); ...
   0 cos(phi) -sin(phi); ...
   0 sin(phi)/cos(theta) cos(phi)/cos(theta)];
ePred=est.euler+E*gyro*dt;
alpha=cfg.estimator.attitudeAlpha;
% Accelerometer levelling. A multirotor's specific force stays (almost) along
% body z whatever its tilt, so the accelerometer shows the true roll/pitch
% only in unaccelerated flight. It is therefore a slow correction, skipped
% while the specific-force magnitude says the vehicle is manoeuvring.
if abs(norm(acc)-g)<cfg.estimator.levelGate
    rollAcc=atan2(acc(2),acc(3));
    pitchAcc=atan2(-acc(1),sqrt(acc(2)^2+acc(3)^2));
    ePred(1)=ePred(1)+(1-alpha)*(rollAcc-ePred(1));
    ePred(2)=ePred(2)+(1-alpha)*(pitchAcc-ePred(2));
end
if s.mag.new && s.mag.valid
    % Blend on the wrapped innovation: averaging the raw angles drags the
    % estimate toward zero whenever yaw is near +-pi.
    ePred(3)=ePred(3)+(1-alpha)*uavrl.wrapPi(s.mag.yaw-ePred(3));
end
ePred(3)=uavrl.wrapPi(ePred(3));
est.euler=ePred;

R=uavrl.rotationZYX(est.euler);
aNav=R*acc+[0;0;-g];
F=[eye(3),dt*eye(3);zeros(3),eye(3)];
G=[0.5*dt^2*eye(3);dt*eye(3)];
Q=G*(cfg.estimator.accelNoise^2*eye(3))*G'+diag([1e-6 1e-6 1e-6 1e-4 1e-4 1e-4]);
est.x=F*est.x+G*aNav;
est.P=F*est.P*F'+Q;

if cfg.estimator.gpsUpdate && s.gps.new && s.gps.valid
    H=[eye(3),zeros(3);zeros(3),eye(3)];
    z=[s.gps.pos;s.gps.vel];
    Rm=diag([s.gps.sigma.^2;cfg.sensor.gpsVelSigma.^2]);
    [est.x,est.P]=kfUpdate(est.x,est.P,z,H,Rm);
    est.lastGPSAge=0;
else
    est.lastGPSAge=est.lastGPSAge+dt;
end

if s.camera.new && s.camera.vioValid
    H=[eye(3),zeros(3);zeros(3),eye(3)];
    z=[s.camera.vioPos;s.camera.vioVel];
    Rm=diag([s.camera.vioSigma^2*ones(3,1);0.12^2*ones(3,1)]);
    [est.x,est.P]=kfUpdate(est.x,est.P,z,H,Rm);
end

if s.lidar.new && s.lidar.lioValid
    H=[eye(3),zeros(3);zeros(3),eye(3)];
    z=[s.lidar.lioPos;s.lidar.lioVel];
    Rm=diag([s.lidar.lioSigma^2*ones(3,1);0.10^2*ones(3,1)]);
    [est.x,est.P]=kfUpdate(est.x,est.P,z,H,Rm);
end

if cfg.estimator.baroUpdate && s.baro.new && s.baro.valid
    H=[0 0 1 0 0 0];
    Rm=s.baro.sigma^2;
    [est.x,est.P]=kfUpdate(est.x,est.P,s.baro.altitude,H,Rm);
    est.lastBaroAge=0;
else
    est.lastBaroAge=est.lastBaroAge+dt;
end
est.P=(est.P+est.P')/2;
est.P=est.P+1e-10*eye(6);
est.accWorld=aNav;
end

function [x,P]=kfUpdate(x,P,z,H,R)
innov=z-H*x;
S=H*P*H'+R;
K=(P*H')/S;
x=x+K*innov;
I=eye(size(P));
P=(I-K*H)*P*(I-K*H)'+K*R*K';
P=(P+P')/2;
end

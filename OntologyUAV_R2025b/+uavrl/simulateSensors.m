function [s,ss] = simulateSensors(state,world,ss,t,cfg)
% Multi-rate stochastic sensor suite in ENU.
dt=cfg.sim.dt;
idx=max(0,round(t/dt));
% Reset event flags. A measurement is fused only once when newly sampled.
fns=fieldnames(ss.last);
for ii=1:numel(fns)
    if isfield(ss.last.(fns{ii}),"new"), ss.last.(fns{ii}).new=false; end
end
R=uavrl.rotationZYX(state.euler);
gvec=[0;0;-cfg.gravity];
specificBody=R'*(state.acc-gvec);

% IMU: 100 Hz, bias random walk, white noise and saturation.
ss.accBias=ss.accBias+cfg.sensor.accBiasRW*sqrt(dt)*randn(3,1);
ss.gyroBias=ss.gyroBias+cfg.sensor.gyroBiasRW*sqrt(dt)*randn(3,1);
imu.accel=max(-19.6,min(19.6,specificBody+ss.accBias+cfg.sensor.accNoise*randn(3,1)));
imu.gyro=max(-deg2rad(250),min(deg2rad(250),state.omega+ss.gyroBias+cfg.sensor.gyroNoise*randn(3,1)));

w=uavrl.worldAtTime(world,t);
[dObs,~]=uavrl.minObstacleDistance(state.p,world,t);
urbanScore=max(0,min(1,(12-dObs)/12));
gpsPeriod=max(1,round(1/(cfg.sensor.gpsRate*dt)));
if mod(idx,gpsPeriod)==0
    qGPS=max(0.03,1-0.72*urbanScore-w.weather.gnssBlock);
    dropout=0.03+0.42*(1-qGPS);
    ss.gpsBias=0.997*ss.gpsBias+0.015*randn(3,1);
    if rand>dropout
        sig=cfg.sensor.gpsSigma*(1+2.8*(1-qGPS));
        gps.pos=state.p+sig.*randn(3,1)+ss.gpsBias;
        gps.vel=state.v+cfg.sensor.gpsVelSigma.*(1+2*(1-qGPS)).*randn(3,1);
        gps.valid=true; gps.new=true; gps.sigma=sig; gps.quality=qGPS;
    else
        gps=ss.last.gps; gps.new=true; gps.valid=false; gps.quality=0;
    end
    ss.last.gps=gps;
end

baroPeriod=max(1,round(1/(cfg.sensor.baroRate*dt)));
if mod(idx,baroPeriod)==0
    ss.baroDrift=0.999*ss.baroDrift+0.002*randn;
    baro.altitude=state.p(3)+ss.baroBias+ss.baroDrift+cfg.sensor.baroSigma*randn;
    baro.sigma=cfg.sensor.baroSigma; baro.valid=true; baro.new=true;
    ss.last.baro=baro;
end

magPeriod=max(1,round(1/(cfg.sensor.magRate*dt)));
if mod(idx,magPeriod)==0
    interference=deg2rad(12)*urbanScore*randn;
    mag.yaw=uavrl.wrapPi(state.euler(3)+ss.magBias+interference+cfg.sensor.magSigma*randn);
    mag.valid=true; mag.new=true; ss.last.mag=mag;
end

camPeriod=max(1,round(1/(cfg.sensor.cameraRate*dt)));
if mod(idx,camPeriod)==0
    padRel=w.pad.position-state.p;
    Rb=R'*padRel;
    bearing=atan2(Rb(2),Rb(1));
    range=norm(padRel);
    weatherQuality=w.weather.light*(1-w.weather.fog)*(1-0.7*w.weather.rain);
    visible=range<cfg.sensor.cameraMaxRange && abs(bearing)<cfg.sensor.cameraFOV/2;
    pDetect=max(0,min(1,weatherQuality*(1-0.5*urbanScore)));
    visible=visible && rand<pDetect;
    [ct,he]=roadErrors(state.p,state.euler(3),world.road.centerline);
    camera.valid=weatherQuality>0.08; camera.new=true;
    camera.quality=max(0,min(1,weatherQuality*(0.65+0.35*double(visible))));
    camera.padVisible=visible;
    camera.padRel=Rb+0.04*range*randn(3,1);
    camera.roadCrossTrack=ct+0.12/max(camera.quality,0.1)*randn;
    camera.roadHeadingError=uavrl.wrapPi(he+deg2rad(2)/max(camera.quality,0.1)*randn);
    camera.featureCount=max(0,round(120*camera.quality+25*randn));
    % Statistical VIO surrogate: correlated drift plus quality-dependent noise.
    ss.vioDrift=ss.vioDrift+0.0025*randn(3,1);
    camera.vioValid=camera.valid && camera.featureCount>12 && camera.quality>0.12;
    camera.vioSigma=0.06+0.45*(1-camera.quality);
    camera.vioPos=state.p+ss.vioDrift+camera.vioSigma*randn(3,1);
    camera.vioVel=state.v+0.12*(1-camera.quality)*randn(3,1);
    if ~camera.valid
        camera.padVisible=false; camera.featureCount=0;
    end
    ss.last.camera=camera;
end

lidarPeriod=max(1,round(1/(cfg.sensor.lidarRate*dt)));
if mod(idx,lidarPeriod)==0
    n=cfg.sensor.lidarRays;
    ang=linspace(-pi,pi,n+1); ang(end)=[];
    ranges=cfg.sensor.lidarMaxRange*ones(n,1);
    pts=zeros(n,3);
    boxes=[w.buildings;w.staticObstacles;w.dynamicObstacles];
    for k=1:n
        dir=R*[cos(ang(k));sin(ang(k));0.05*sin(3*ang(k))];
        dir=dir/norm(dir);
        best=cfg.sensor.lidarMaxRange;
        for j=1:size(boxes,1)
            rr=uavrl.boxRaycast(state.p,dir,boxes(j,:),cfg.sensor.lidarMaxRange);
            best=min(best,rr);
        end
        if rand<0.025+0.10*w.weather.rain
            best=nan;
        elseif isfinite(best)
            best=max(0,best+cfg.sensor.lidarSigma*randn);
        end
        ranges(k)=best;
        if isfinite(best), pts(k,:)=state.p'+(best*dir)'; end
    end
    good=isfinite(ranges);
    lidar.valid=any(good); lidar.new=true;
    lidar.ranges=ranges;
    lidar.points=pts(good,:);
    if any(good), lidar.minRange=min(ranges(good)); else, lidar.minRange=cfg.sensor.lidarMaxRange; end
    lidar.quality=max(0,min(1,mean(good)*(1-w.weather.fog*0.4-w.weather.rain*0.5)));
    % Statistical LIO surrogate: scan-matching pose/velocity with drift.
    ss.lioDrift=ss.lioDrift+0.0015*randn(3,1);
    lidar.lioValid=lidar.valid && size(lidar.points,1)>5 && lidar.quality>0.18;
    lidar.lioSigma=0.04+0.30*(1-lidar.quality);
    lidar.lioPos=state.p+ss.lioDrift+lidar.lioSigma*randn(3,1);
    lidar.lioVel=state.v+0.08*(1-lidar.quality)*randn(3,1);
    ss.last.lidar=lidar;
end

uwbPeriod=max(1,round(1/(cfg.sensor.uwbRate*dt)));
if mod(idx,uwbPeriod)==0
    rr=norm(w.pad.position-state.p);
    uwb.valid=rr<35 && rand>0.04; uwb.new=true;
    uwb.range=rr+cfg.sensor.uwbSigma*randn;
    if ~uwb.valid, uwb.range=nan; end
    ss.last.uwb=uwb;
end

s.imu=imu;
s.gps=ss.last.gps;
s.camera=ss.last.camera;
s.lidar=ss.last.lidar;
s.baro=ss.last.baro;
s.mag=ss.last.mag;
s.uwb=ss.last.uwb;
s.quality=[double(s.gps.valid)*s.gps.quality, ...
    s.camera.quality,s.lidar.quality,double(s.baro.valid)];
s.minObstacle=dObs;
end

function [ct,headingError]=roadErrors(p,yaw,road)
best=inf; closest=road(1,1:2); tangent=[1 0];
for i=1:size(road,1)-1
    a=road(i,1:2); b=road(i+1,1:2); d=b-a;
    u=max(0,min(1,dot(p(1:2)'-a,d)/(dot(d,d)+eps)));
    c=a+u*d; e=norm(p(1:2)'-c);
    if e<best, best=e; closest=c; tangent=d/norm(d); end
end
crossSign=sign(tangent(1)*(p(2)-closest(2))-tangent(2)*(p(1)-closest(1)));
ct=best*crossSign;
roadYaw=atan2(tangent(2),tangent(1));
headingError=uavrl.wrapPi(roadYaw-yaw);
end

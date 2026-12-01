function [X,varX] = buildNodeFeatures(est,state,s,world,t,cfg,O)
% 12 semantic features per ontology node.
N=O.nodeCount; F=12;
X=zeros(F,N,"single"); varX=zeros(F,N,"single");
w=uavrl.worldAtTime(world,t);
[obsDist,obsBearing]=uavrl.minObstacleDistance(state.p,world,t);
padRel=w.pad.position-est.x(1:3);
padDist=norm(padRel);
speed=norm(est.x(4:6));
covTrace=trace(est.P);
[ct,he,curv]=roadGeometry(est.x(1:3),est.euler(3),world.road.centerline);
phase=min(1,t/cfg.sim.duration);
% Mission progress: inspection points left, and the current objective (the
% next inspection point, or the pad once all are inspected).
mission=uavrl.missionStatus(state,world,t);
surveyLeft=mission.fractionLeft;
objDist=norm(mission.objective-est.x(1:3));

% Feature convention:
% [availability, quality, uncertainty, range/error, relative speed,
%  risk, mission compatibility, degradation, curvature, phase, battery, bias]
X(:,1)=[1;1;min(1,covTrace/10);est.x(3)/20;speed/10;0;1;0;0;phase;state.battery;0];
X(:,2)=[1;1-world.weather.fog;world.weather.fog;obsDist/50;norm(world.weather.windMean)/5; ...
    min(1,world.weather.rain+world.weather.fog);1;world.weather.rain;0;phase;state.battery;0];
% Mission node: share of the inspection done (slot 2) and left (slot 3),
% distance to the current objective (slot 4), pad distance (slot 12).
X(:,3)=[1;1-surveyLeft;surveyLeft;objDist/30;norm(w.pad.velocityNow-est.x(4:6))/5; ...
    0;1;0;0;phase;state.battery;padDist/30];

X(:,4)=[double(s.gps.valid);s.gps.quality;min(1,norm(s.gps.sigma)/5); ...
    0;0;0;double(s.gps.valid);1-s.gps.quality;0;phase;state.battery;norm(s.gps.sigma)/5];
X(:,5)=[1;1;0.08;0;0;0;1;0.08;0;phase;state.battery;norm(s.imu.gyro)/5];
X(:,6)=[double(s.camera.valid);s.camera.quality;1-s.camera.quality; ...
    padDist/40;0;0;double(s.camera.padVisible);1-s.camera.quality;0;phase;state.battery;0];
X(:,7)=[double(s.lidar.valid);s.lidar.quality;1-s.lidar.quality; ...
    s.lidar.minRange/55;0;min(1,1/(s.lidar.minRange+0.1));1;1-s.lidar.quality;0;phase;state.battery;0];
X(:,8)=[double(s.baro.valid);double(s.baro.valid);0.1;est.x(3)/20;0;0;1;0.1;0;phase;state.battery;0];
X(:,9)=[double(s.uwb.valid);double(s.uwb.valid);0.08; ...
    padDist/35;0;0;double(s.uwb.valid);1-double(s.uwb.valid);0;phase;state.battery;0];

X(:,10)=[1;s.camera.quality;1-s.camera.quality;abs(ct)/10;0;0;1;1-s.camera.quality;curv;phase;state.battery;he/pi];
X(:,11)=[1;1;0;obsDist/30;0;max(0,1-obsDist/8);1;0;0;phase;state.battery;obsBearing/pi];
X(:,12)=[double(s.camera.padVisible||s.uwb.valid); ...
    max(s.camera.quality,double(s.uwb.valid));1-max(s.camera.quality,double(s.uwb.valid)); ...
    padDist/30;norm(w.pad.velocityNow-est.x(4:6))/5;0;double(s.camera.padVisible); ...
    1-s.camera.quality;0;phase;state.battery;0];
X(:,13)=[1;1;min(1,covTrace/10);norm(est.x(1:3))/30;speed/10;0;1;0;0;phase;state.battery;0];

% Mission compatibility of each policy. Explore is compatible while
% inspection points are left (0.7 at the start, 0 when none is left).
% Landing depends on pad proximity and pad sensing as before, but counts in
% full only once the inspection is complete.
landingStage=0.2+0.8*double(mission.surveyDone);
compat=[max(0,1-abs(t-5)/12), ...
    max(0,1-abs(ct)/8)*s.camera.quality, ...
    max(0,1-obsDist/10), ...
    (0.4+0.3*surveyLeft)*double(~mission.surveyDone), ...
    max(0,1-padDist/15)*max(s.camera.quality,double(s.uwb.valid)*0.7)*landingStage, ...
    max(0,1-speed/5)];
for k=1:6
    col=O.policyNodeIdx(k);
    X(:,col)=[1;compat(k);min(1,covTrace/10);padDist/30; ...
        speed/10;1-compat(k);compat(k);1-compat(k);curv;phase;state.battery;0];
end
X=max(-1,min(1,X));

% Diagonal approximation of sensor-derived feature uncertainty.
varX(3,4)=max(1e-5,min(0.25,norm(s.gps.sigma)^2/25));
varX(3,6)=max(1e-5,(1-s.camera.quality)^2*0.08);
varX(3,7)=max(1e-5,(1-s.lidar.quality)^2*0.08);
varX(3,8)=0.01;
varX(3,9)=max(1e-5,0.04*(1-double(s.uwb.valid)));
varX(3,12)=max(1e-5,(1-s.camera.quality)^2*0.08);
varX(3,13)=min(0.25,covTrace/20);
end

function [ct,he,kappa]=roadGeometry(p,yaw,road)
best=inf; closest=road(1,1:2); tangent=[1 0]; kappa=0;
for i=1:size(road,1)-1
    a=road(i,1:2); b=road(i+1,1:2); d=b-a;
    u=max(0,min(1,dot(p(1:2)'-a,d)/(dot(d,d)+eps)));
    c=a+u*d; e=norm(p(1:2)'-c);
    if e<best, best=e; closest=c; tangent=d/norm(d); end
end
sg=sign(tangent(1)*(p(2)-closest(2))-tangent(2)*(p(1)-closest(1)));
ct=best*sg;
he=uavrl.wrapPi(atan2(tangent(2),tangent(1))-yaw);
if size(road,1)>2
    d1=road(2,1:2)-road(1,1:2); d2=road(end,1:2)-road(end-1,1:2);
    kappa=abs(uavrl.wrapPi(atan2(d2(2),d2(1))-atan2(d1(2),d1(1))))/max(1,norm(road(end,1:2)-road(1,1:2)));
end
end

function ss = initSensorState(cfg)
ss.accBias=0.025*randn(3,1);
ss.gyroBias=deg2rad(0.15)*randn(3,1);
ss.gpsBias=zeros(3,1);
ss.baroBias=0.15*randn;
ss.magBias=deg2rad(1.5)*randn;
ss.baroDrift=0;
ss.vioDrift=zeros(3,1);
ss.lioDrift=zeros(3,1);
ss.last=struct();
ss.last.gps=struct("new",false,"valid",false,"pos",nan(3,1),"vel",nan(3,1),"sigma",inf(3,1),"quality",0);
ss.last.camera=struct("new",false,"valid",false,"quality",0,"padVisible",false, ...
    "padRel",nan(3,1),"roadCrossTrack",0,"roadHeadingError",0,"featureCount",0, ...
    "vioValid",false,"vioPos",nan(3,1),"vioVel",nan(3,1),"vioSigma",inf);
ss.last.lidar=struct("new",false,"valid",false,"ranges",nan(cfg.sensor.lidarRays,1), ...
    "points",zeros(0,3),"minRange",cfg.sensor.lidarMaxRange,"quality",0, ...
    "lioValid",false,"lioPos",nan(3,1),"lioVel",nan(3,1),"lioSigma",inf);
ss.last.baro=struct("new",false,"valid",false,"altitude",nan,"sigma",inf);
ss.last.mag=struct("new",false,"valid",false,"yaw",nan);
ss.last.uwb=struct("new",false,"valid",false,"range",nan);
end

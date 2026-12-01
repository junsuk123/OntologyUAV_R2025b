% Replay the latest base-simulator trajectory in UAV Toolbox uavScenario.
% This is a cuboid/mesh scenario visualization and sensor-model bridge.
if ~exist("lastUAVLog","var")
    if isfile("results/latestRun.mat")
        S=load("results/latestRun.mat"); lastUAVLog=S.logData; lastUAVWorld=S.world;
    else
        error("Run run_demo first, or load lastUAVLog and lastUAVWorld.");
    end
end
if exist("uavScenario","class")~=8
    error("UAV Toolbox is not available.");
end

logData=lastUAVLog;
world=lastUAVWorld;
% Round the rate: the logged times carry floating-point round-off, and
% uavSensor requires the scenario rate to be an exact multiple of each
% sensor rate (1/0.1 evaluated to 10.000000000000002 and was rejected).
updateRate=round(1/median(diff(logData.t)));
dt=1/updateRate;
scene=uavScenario(UpdateRate=updateRate,StopTime=logData.t(end),ReferenceLocation=[0 0 0]);

addMesh(scene,"polygon",{[-30 -25;30 -25;30 25;-30 25],[-0.2 0]},[0.25 0.25 0.25]);
for i=1:size(world.buildings,1)
    b=world.buildings(i,:);
    poly=[b(1) b(3);b(2) b(3);b(2) b(4);b(1) b(4)];
    addMesh(scene,"polygon",{poly,[b(5) b(6)]},[0.45 0.48 0.52]);
end
for i=1:size(world.staticObstacles,1)
    b=world.staticObstacles(i,:);
    poly=[b(1) b(3);b(2) b(3);b(2) b(4);b(1) b(4)];
    addMesh(scene,"polygon",{poly,[b(5) b(6)]},[0.85 0.35 0.15]);
end
% Inspection points of the mission as small floating markers.
for i=1:size(world.frontiers,1)
    f=world.frontiers(i,:); r=0.4;
    poly=[f(1)-r f(2)-r;f(1)+r f(2)-r;f(1)+r f(2)+r;f(1)-r f(2)+r];
    addMesh(scene,"polygon",{poly,[f(3)-r f(3)+r]},[0 0.75 0.75]);
end

plat=uavPlatform("UAV",scene,ReferenceFrame="ENU", ...
    InitialPosition=logData.p(1,:));
% R2025b updateMesh needs the mesh-to-body offset (4x4 transform, or
% position + orientation); the 4-argument call errors.
updateMesh(plat,"quadrotor",{1.6},[0.9 0.15 0.1],eye(4));

% Attach UAV Toolbox statistical GPS and LiDAR sensor models.
gpsModel=gpsSensor;
gpsObj=uavSensor("GPS",plat,gpsModel,MountingLocation=[0 0 0]);
lidarModel=uavLidarPointCloudGenerator( ...
    AzimuthResolution=2,ElevationLimits=[-15 15], ...
    ElevationResolution=5,MaxRange=60,UpdateRate=10);
lidarObj=uavSensor("LiDAR",plat,lidarModel,MountingLocation=[0 0 0]); %#ok<NASGU>
gpsObj=gpsObj; %#ok<NASGU>

setup(scene);
% Own figure: show3D draws into the current axes, which after run_demo is the
% last tile of its metrics figure (the cumulative-reward plot was replaced).
figure("Name","UAV Toolbox Scenario Replay","Color","w");
ax=show3D(scene);
axis(ax,"equal"); view(ax,[-35 25]);
stride=max(1,round(0.1/dt));
for i=1:stride:numel(logData.t)
    if i>1, advance(scene); end
    q=uavrl.quatFromEuler(logData.euler(i,:));
    motion=[logData.p(i,:),logData.v(i,:),logData.acc(i,:),q,logData.omega(i,:)];
    move(plat,motion);
    updateSensors(scene);
    show3D(scene,"Parent",ax,"FastUpdate",true);
    drawnow limitrate;
end

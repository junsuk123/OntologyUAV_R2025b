function perc = perceptionInit(cfg,scenario)
% State of the perception pipeline that turns sensor data into the landing
% observation: navigation sample history, camera frames being processed, the
% pad tracking filter and the time stamps that define the observation status.
L=cfg.landing; S=uavrl.landing.statusCodes();
n=ceil(L.nav.historyLength*L.nav.rate)+1;
perc.nav=struct("stamp",-inf(1,n),"p",zeros(3,n),"v",zeros(3,n), ...
    "euler",zeros(3,n),"gyro",zeros(3,n),"valid",false(1,n),"head",0);
perc.tracker=struct("initialised",false,"x",zeros(6,1),"P",eye(6),"stamp",0);
perc.queue={};                 % received frames whose result is not ready yet
perc.lastImageStamp=nan;       % capture time of the last received frame
perc.lastProcessedStamp=nan;   % capture time of the last processed frame
perc.lastAcceptedStamp=nan;    % capture time of the last measurement the filter used
perc.status=S.NONE;            % result of the last processed frame
perc.outage=scenario.outage;
end

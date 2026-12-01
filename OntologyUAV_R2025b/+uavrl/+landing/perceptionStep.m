function perc = perceptionStep(perc,state,est,s,world,t,cfg)
% Advance the perception pipeline to time t (called every simulation step).
%   navigation   est (position/velocity EKF, attitude) and the gyro are kept
%                as time-stamped samples, like VehicleLocalPosition,
%                VehicleAttitude and VehicleAngularVelocity.
%   camera       a frame is captured at the camera rate unless it is lost; its
%                detection/PnP result is ready one processing latency later.
%   tracking     each result is aligned with the navigation sample of its
%                capture time, turned into a pad position in ENU and offered
%                to the tracking filter.
% The ways a processed frame can end are the measurement_status codes.
L=cfg.landing; C=L.camera; dt=cfg.sim.dt;
tick=round(t/dt);

if mod(tick,max(1,round(1/(L.nav.rate*dt))))==0
    P=est.P;
    h=mod(perc.nav.head,numel(perc.nav.stamp))+1;
    perc.nav.head=h;
    perc.nav.stamp(h)=t;
    perc.nav.p(:,h)=est.x(1:3);
    perc.nav.v(:,h)=est.x(4:6);
    perc.nav.euler(:,h)=est.euler;
    perc.nav.gyro(:,h)=s.imu.gyro;
    % xy_valid, z_valid, v_xy_valid, v_z_valid and a finite attitude.
    perc.nav.valid(h)=all(isfinite(est.x)) && all(isfinite(est.euler)) && ...
        sqrt(P(1,1)+P(2,2))<=L.nav.eph && sqrt(P(3,3))<=L.nav.epv && ...
        sqrt(P(4,4)+P(5,5))<=L.nav.evh && sqrt(P(6,6))<=L.nav.evv;
end

perc.tracker=uavrl.landing.trackerPredict(perc.tracker,t,cfg);

if mod(tick,max(1,round(1/(C.rate*dt))))==0
    inOutage=t>=perc.outage(1) && t<perc.outage(2);
    if ~inOutage && rand>=C.frameDropProbability
        perc.queue{end+1}=uavrl.landing.markerCamera(state,world,t,cfg);
        perc.lastImageStamp=t;
    end
end

while ~isempty(perc.queue) && perc.queue{1}.ready<=t+1e-9
    frame=perc.queue{1};
    perc.queue(1)=[];
    perc=processFrame(perc,frame,t,cfg);
end
end

function perc = processFrame(perc,frame,t,cfg)
L=cfg.landing; C=L.camera; S=uavrl.landing.statusCodes();
perc.lastProcessedStamp=frame.stamp;
if ~frame.detected, perc.status=S.NO_MARKER; return; end
if ~frame.pnpValid, perc.status=S.PNP_INVALID; return; end
% Navigation sample of the capture time (the nearest one).
[gap,i]=min(abs(perc.nav.stamp-frame.stamp));
if gap>1.5/L.nav.rate || ~perc.nav.valid(i) || rand<C.syncFailProbability
    perc.status=S.SYNC_INVALID; return
end
Rwb=uavrl.rotationZYX(perc.nav.euler(:,i));
A=Rwb*C.R_CB';                                   % optical frame -> ENU
z=perc.nav.p(:,i)+Rwb*(C.R_CB'*frame.padCamera+C.t_BC);
% Measurement covariance: PnP error, the attitude error acting over the
% range, and the error of the own position the measurement is attached to.
sigma=frame.sigmaCamera;
sigma(1:2)=sqrt(sigma(1:2).^2+(C.attitudeSigma*frame.padCamera(3))^2);
Rm=A*diag(sigma.^2)*A'+L.tracker.navPositionSigma^2*eye(3);
restart=perc.tracker.initialised && ~uavrl.landing.trackValid(perc,t,cfg);
[perc.tracker,accepted]=uavrl.landing.trackerUpdate(perc.tracker,z,Rm,frame.stamp,restart,cfg);
if accepted
    perc.status=S.ACCEPTED;
    perc.lastAcceptedStamp=frame.stamp;
else
    perc.status=S.FILTER_REJECTED;
end
end

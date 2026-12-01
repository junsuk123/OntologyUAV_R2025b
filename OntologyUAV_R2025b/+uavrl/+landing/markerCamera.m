function frame = markerCamera(state,world,t,cfg)
% One frame of the downward marker camera, captured at time t: what ArUco
% detection and PnP would return for it. Simulated from the true geometry.
%   frame.stamp       capture time (sensor_msgs/Image header.stamp)
%   frame.detected    all four marker corners in the image and found
%   frame.pnpValid    PnP gave a usable pose
%   frame.padCamera   marker centre in the optical frame (m), with noise
%   frame.sigmaCamera its 1-sigma per optical axis
L=cfg.landing; C=L.camera;
w=uavrl.worldAtTime(world,t);
Rwb=uavrl.rotationZYX(state.euler);
centre=C.R_CB*(Rwb'*(w.pad.position-state.p)-C.t_BC);
half=L.pad.markerSize/2;
corners=w.pad.position+[-half half half -half;half half -half -half;0 0 0 0];
inImage=false(1,4);
for i=1:4
    pc=C.R_CB*(Rwb'*(corners(:,i)-state.p)-C.t_BC);
    inImage(i)=pc(3)>C.zNear && abs(C.fx*pc(1)/pc(3))<=C.width/2 && ...
        abs(C.fy*pc(2)/pc(3))<=C.height/2;
end
sidePx=0;
if centre(3)>C.zNear, sidePx=C.fx*L.pad.markerSize/centre(3); end

frame.stamp=t;
frame.ready=t+C.latency;
frame.cornersInImage=nnz(inImage);
frame.sidePx=sidePx;
frame.detected=false;
frame.pnpValid=false;
frame.padCamera=nan(3,1);
frame.sigmaCamera=nan(3,1);

% Detection: the whole marker must be in the image; small markers and poor
% visibility lower the chance.
weather=w.weather.light*(1-w.weather.fog)*(1-0.7*w.weather.rain);
sizeFactor=max(0,min(1,(sidePx-C.minSidePx)/(C.fullSidePx-C.minSidePx)));
frame.detected=all(inImage) && rand<sizeFactor*min(1,weather/0.7);
if ~frame.detected, return; end

frame.pnpValid=sidePx>=C.pnpMinSidePx && rand>=C.pnpFailProbability;
if ~frame.pnpValid, return; end
% PnP error: lateral error grows with range, depth error with range squared.
Z=centre(3);
frame.sigmaCamera=C.pixelNoise*[Z/C.fx;Z/C.fx;Z^2/(C.fx*L.pad.markerSize)];
frame.padCamera=centre+frame.sigmaCamera.*randn(3,1);
if rand<C.outlierProbability
    frame.padCamera(1:2)=frame.padCamera(1:2)+C.outlierMagnitude*randn(2,1);
end
end

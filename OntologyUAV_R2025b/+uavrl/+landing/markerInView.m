function inView = markerInView(state,w,cfg)
% True when the marker centre is inside the camera image (simulator truth).
%   w  world at the current time (uavrl.worldAtTime)
C=cfg.landing.camera;
pc=C.R_CB*(uavrl.rotationZYX(state.euler)'*(w.pad.position-state.p)-C.t_BC);
inView=pc(3)>C.zNear && abs(C.fx*pc(1)/pc(3))<=C.width/2 && ...
    abs(C.fy*pc(2)/pc(3))<=C.height/2;
end

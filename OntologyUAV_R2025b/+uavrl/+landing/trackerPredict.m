function tr = trackerPredict(tr,t,cfg)
% Propagate the pad tracking filter to time t (constant-velocity model).
% State: pad position and velocity in ENU. A prediction changes the state
% time, never the time of the last accepted measurement.
if ~tr.initialised, tr.stamp=t; return; end
dt=t-tr.stamp;
if dt<=0, return; end
F=[eye(3),dt*eye(3);zeros(3),eye(3)];
G=[0.5*dt^2*eye(3);dt*eye(3)];
q=cfg.landing.tracker.accelNoise(:).^2;
tr.x=F*tr.x;
tr.P=F*tr.P*F'+G*diag(q)*G';
tr.stamp=t;
end

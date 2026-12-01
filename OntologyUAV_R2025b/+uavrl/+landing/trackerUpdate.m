function [tr,accepted] = trackerUpdate(tr,z,Rm,stamp,restart,cfg)
% Measurement update of the pad tracking filter.
%   z, Rm    pad position in ENU and its covariance, valid at time stamp
%            (the capture time of the frame)
%   restart  true when the track is not usable any more: the filter is then
%            started again from this measurement
% accepted is false when the gate rejected the measurement.
T=cfg.landing.tracker;
if ~tr.initialised || restart
    tr.initialised=true;
    tr.x=[z;zeros(3,1)];
    tr.P=blkdiag(Rm,T.initVelocitySigma^2*eye(3));
    accepted=true;
    return
end
% The filter state is at tr.stamp; the frame is a little older. Move the
% measurement forward with the estimated pad velocity.
z=z+tr.x(4:6)*(tr.stamp-stamp);
H=[eye(3),zeros(3)];
innovation=z-H*tr.x;
S=H*tr.P*H'+Rm;
accepted=innovation'*(S\innovation)<=T.gate;
if ~accepted, return; end
K=(tr.P*H')/S;
tr.x=tr.x+K*innovation;
I=eye(6);
tr.P=(I-K*H)*tr.P*(I-K*H)'+K*Rm*K';
tr.P=(tr.P+tr.P')/2;
end

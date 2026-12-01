function a = referenceController(msg,cfg)
% Hand-written landing controller that reads the same LandingObservation
% message as the policy. It shows what the observation allows and gives a
% reference row in the evaluation. It is not used to train the policy.
aMax=cfg.control.actionScale(1:3);
L=cfg.landing;
vu=[msg.uav_velocity.x;msg.uav_velocity.y;msg.uav_velocity.z];
if ~msg.track_valid
    % No usable relative state: keep the horizontal velocity and climb slowly
    % so that the marker can come back into the image.
    a=[0;0;1.5*(0.3-vu(3))];
else
    e=[msg.relative_position.x;msg.relative_position.y;msg.relative_position.z];
    vr=msg.relative_velocity_xy(:);
    d=norm(e(1:2));
    h=e(3)-L.pad.contactHeight;
    axy=-1.6*e(1:2)-2.2*vr;
    if d<0.25+0.08*max(0,h)
        % Over the pad: track a sink rate that slows down towards touchdown.
        sink=max(0.3,min(1.2,0.7*h));
        az=2.5*(-sink-vu(3));
    else
        % Otherwise stay on a cone above the pad that keeps it in the image.
        az=1.2*((0.5+1.2*d)-h)-1.8*vu(3);
        az=min(az,0.8);
    end
    a=[axy;az];
end
a=max(-aMax,min(aMax,a));
end

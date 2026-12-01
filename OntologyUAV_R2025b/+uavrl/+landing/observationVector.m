function o = observationVector(msg,cfg)
% 26-D policy input from a LandingObservation message (see observationSchema).
%   1-14  physical estimates, each B(x;s) = x/(|x|+s)
%   15-18 ages of the four source stamps, tau/(tau+s); 1 when the stamp does
%         not exist. tau = header.stamp - source stamp.
%   19-24 measurement_status, one-hot
%   25-26 track_valid, navigation_valid
% Absolute time stamps are not policy inputs.
S=cfg.landing.obs;
B=@uavrl.landing.signedScale;
tk=uavrl.landing.stampToSeconds(msg.header.stamp);
stamps=[msg.last_image_stamp,msg.last_processed_image_stamp, ...
    msg.last_accepted_image_stamp,msg.navigation_sample_stamp];
age=ones(4,1);
for i=1:4
    if msg.stamp_valid(i)
        tau=max(0,tk-uavrl.landing.stampToSeconds(stamps(i)));
        age(i)=tau/(tau+S.ageScale);
    end
end
status=zeros(6,1);
status(double(msg.measurement_status)+1)=1;
e=msg.relative_position; v=msg.uav_velocity;
o=[B(e.x,S.positionScale);
   B(e.y,S.positionScale);
   B(e.z,S.heightScale);
   B(msg.relative_velocity_xy(1),S.relativeVelocityScale);
   B(msg.relative_velocity_xy(2),S.relativeVelocityScale);
   B(v.x,S.uavVelocityScale);
   B(v.y,S.uavVelocityScale);
   B(v.z,S.verticalVelocityScale);
   B(msg.attitude_plane(1),S.tiltScale);
   B(msg.attitude_plane(2),S.tiltScale);
   B(msg.attitude_plane_rate(1),S.tiltRateScale);
   B(msg.attitude_plane_rate(2),S.tiltRateScale);
   B(msg.attitude_plane(3),S.yawScale);
   B(msg.attitude_plane_rate(3),S.yawRateScale);
   age;
   status;
   double(msg.track_valid);
   double(msg.navigation_valid)];
end

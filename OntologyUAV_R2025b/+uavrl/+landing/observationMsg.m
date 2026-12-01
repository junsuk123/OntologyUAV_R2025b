function msg = observationMsg(perc,t,cfg)
% The landing observation at policy time t, with the fields of the proposed
% ROS 2 message LandingObservation.msg:
%
%   std_msgs/Header header                  stamp: time of this snapshot; frame_id: ENU frame
%   geometry_msgs/Vector3 relative_position      e   = p_uav - p_pad   (tracker + navigation)
%   float32[2] relative_velocity_xy              v_r = v_uav - v_pad   (tracker + navigation)
%   geometry_msgs/Vector3 uav_velocity           v_u                   (navigation)
%   float32[3] attitude_plane                    beta_x, beta_y, yaw   (navigation)
%   float32[3] attitude_plane_rate               their rates           (attitude + body rates)
%   builtin_interfaces/Time last_image_stamp             capture time of the last received frame
%   builtin_interfaces/Time last_processed_image_stamp   ... of the last processed frame
%   builtin_interfaces/Time last_accepted_image_stamp    ... of the last measurement the filter used
%   builtin_interfaces/Time navigation_sample_stamp      time of the navigation sample used
%   bool[4] stamp_valid                          whether each of the four stamps exists
%   uint8 measurement_status                     see uavrl.landing.statusCodes
%   bool track_valid
%   bool navigation_valid
%
% The platform velocity is not a field: it is v_p = v_u - v_r. Before the
% tracker has started the relative fields are zero and track_valid is false.
L=cfg.landing;
h=perc.nav.head;
hasNav=h>0;
p=zeros(3,1); v=zeros(3,1); euler=zeros(3,1); gyro=zeros(3,1); navStamp=nan;
navValid=false;
if hasNav
    p=perc.nav.p(:,h); v=perc.nav.v(:,h);
    euler=perc.nav.euler(:,h); gyro=perc.nav.gyro(:,h);
    navStamp=perc.nav.stamp(h);
    navValid=perc.nav.valid(h) && t-navStamp<=L.nav.maxAge;
end
tr=perc.tracker;
e=zeros(3,1); vr=zeros(2,1);
if tr.initialised && hasNav
    e=p-tr.x(1:3);
    vr=v(1:2)-tr.x(4:5);
end
[beta,betaRate,yaw,yawRate]=uavrl.landing.attitudePlane(euler,gyro);

msg.header.stamp=uavrl.landing.stampFromSeconds(t);
msg.header.frame_id="map";
msg.relative_position=struct("x",e(1),"y",e(2),"z",e(3));
msg.relative_velocity_xy=[vr(1) vr(2)];
msg.uav_velocity=struct("x",v(1),"y",v(2),"z",v(3));
msg.attitude_plane=[beta(1) beta(2) yaw];
msg.attitude_plane_rate=[betaRate(1) betaRate(2) yawRate];
msg.last_image_stamp=uavrl.landing.stampFromSeconds(perc.lastImageStamp);
msg.last_processed_image_stamp=uavrl.landing.stampFromSeconds(perc.lastProcessedStamp);
msg.last_accepted_image_stamp=uavrl.landing.stampFromSeconds(perc.lastAcceptedStamp);
msg.navigation_sample_stamp=uavrl.landing.stampFromSeconds(navStamp);
msg.stamp_valid=[isfinite(perc.lastImageStamp),isfinite(perc.lastProcessedStamp), ...
    isfinite(perc.lastAcceptedStamp),isfinite(navStamp)];
msg.measurement_status=uint8(perc.status);
msg.track_valid=hasNav && uavrl.landing.trackValid(perc,t,cfg);
msg.navigation_valid=navValid;
end

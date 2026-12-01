function U = graphInputs(obs,cfg)
% Inputs of the policy graph from the 26-D observation (one column each).
% The observation goes to the node of its concept, once; what can be
% computed from it by a known relation is computed here, inside the graph,
% instead of being observed again:
%
%   rows   node                    content
%   1-12   Q  ObservationStatus    observation 15-26
%   13-14  Z  VerticalState        e_z, v_uz
%   15-16  H  HeadingState         psi, psi_dot
%   17,18  Gx,Gy RelativePosition  e_x | e_y
%   19-22  Mx,My MotionState       v_rx, v_ux | v_ry, v_uy
%   23-26  Ax,Ay AttitudeState     beta_x, beta_x_dot | beta_y, beta_y_dot
%   27-40  Vx,Vy ViewGeometry      camera projection of the marker centre
%          (fixed operation): own-axis and other-axis image coordinate, their
%          rates, the two border margins and the projection-valid flag
%   41-44  Cx,Cy ContactCondition  e_p and v_rp relative to the touchdown
%          tolerances (fixed operation)
%
% The Y-plane nodes get their own axis first, so that the X- and Y-plane
% modules can share parameters.
L=cfg.landing; S=L.obs;
B=@uavrl.landing.signedScale;
inv=@uavrl.landing.signedScaleInverse;
n=size(obs,2);
U=zeros(44,n);
U(1:12,:)=obs(15:26,:);
U(13:14,:)=obs([3 8],:);
U(15:16,:)=obs([13 14],:);
U(17,:)=obs(1,:);
U(18,:)=obs(2,:);
U(19:20,:)=obs([4 6],:);
U(21:22,:)=obs([5 7],:);
U(23:24,:)=obs([9 11],:);
U(25:26,:)=obs([10 12],:);
for k=1:n
    o=obs(:,k);
    e=[inv(o(1),S.positionScale);inv(o(2),S.positionScale);inv(o(3),S.heightScale)];
    vr=[inv(o(4),S.relativeVelocityScale);inv(o(5),S.relativeVelocityScale)];
    % The platform does not move vertically: the relative vertical velocity
    % is the vehicle's own.
    vz=inv(o(8),S.verticalVelocityScale);
    [c,cDot,valid]=uavrl.landing.viewGeometry(e,[vr;vz], ...
        inv(o(9),S.tiltScale),inv(o(10),S.tiltScale),inv(o(13),S.yawScale), ...
        inv(o(11),S.tiltRateScale),inv(o(12),S.tiltRateScale),inv(o(14),S.yawRateScale),cfg);
    margin=valid*max(-1,1-abs(c));
    U(27:33,k)=[B(c(1),S.imageScale);B(c(2),S.imageScale); ...
        B(cDot(1),S.imageRateScale);B(cDot(2),S.imageRateScale);margin(1);margin(2);valid];
    U(34:40,k)=[B(c(2),S.imageScale);B(c(1),S.imageScale); ...
        B(cDot(2),S.imageRateScale);B(cDot(1),S.imageRateScale);margin(2);margin(1);valid];
    U(41:42,k)=[B(e(1),L.contact.position);B(vr(1),L.contact.horizontalSpeed)];
    U(43:44,k)=[B(e(2),L.contact.position);B(vr(2),L.contact.horizontalSpeed)];
end
end

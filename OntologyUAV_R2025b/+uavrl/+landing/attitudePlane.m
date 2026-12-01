function [beta,betaRate,yaw,yawRate] = attitudePlane(euler,omegaBody)
% Attitude coordinates of the policy observation.
%   beta(1), beta(2): tilt of the body z-axis in the world X-Z and Y-Z planes,
%                     beta_x = atan2(bz_x,bz_z), beta_y = atan2(bz_y,bz_z),
%                     with bz the body z-axis in ENU. They belong to the world
%                     planes whatever the yaw; roll and pitch do not.
%   yaw:              ZYX Euler yaw.
% The rates follow from the body angular velocity. Body rates are not Euler
% rates once the vehicle is tilted.
R=uavrl.rotationZYX(euler);
bz=R(:,3);
beta=[atan2(bz(1),bz(3));atan2(bz(2),bz(3))];
bzDot=R*[omegaBody(2);-omegaBody(1);0];          % d/dt(R*e3) = R*(omega x e3)
betaRate=[(bzDot(1)*bz(3)-bz(1)*bzDot(3))/(bz(1)^2+bz(3)^2); ...
          (bzDot(2)*bz(3)-bz(2)*bzDot(3))/(bz(2)^2+bz(3)^2)];
yaw=euler(3);
yawRate=(sin(euler(1))*omegaBody(2)+cos(euler(1))*omegaBody(3))/cos(euler(2));
end

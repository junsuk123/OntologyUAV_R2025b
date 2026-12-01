function [c,cDot,valid] = viewGeometry(e,vRel,betaX,betaY,yaw,betaRateX,betaRateY,yawRate,cfg)
% Where the marker centre is in the camera image, and how fast it moves
% there, from the quantities of the observation. A fixed operation of the
% policy graph: pinhole projection, no learned parameter.
%   e      relative position p_uav - p_pad in ENU (m)
%   vRel   relative velocity v_uav - v_pad in ENU (m/s)
%   beta*, yaw and their rates: attitude coordinates of the observation
%   c      [c_x;c_y], normalised image coordinates of the marker centre along
%          the body x- and y-axis; +-1 is the image border, so 1-|c| is the
%          margin to the nearer border (negative: outside the image)
%   cDot   their rates (1/s)
%   valid  false when the pad is not in front of the camera; c and cDot are
%          then zero
C=cfg.landing.camera;
R=uavrl.landing.rotationFromPlane(betaX,betaY,yaw);          % body -> ENU
rW=-e(:);                                                    % pad seen from the vehicle
b=R'*rW;
pC=C.R_CB*(b-C.t_BC);
c=zeros(2,1); cDot=zeros(2,1);
valid=pC(3)>C.zNear;
if ~valid, return; end
% Rate of the rotation along the measured attitude rates (central difference).
h=1e-4;
Rp=uavrl.landing.rotationFromPlane(betaX+h*betaRateX,betaY+h*betaRateY,yaw+h*yawRate);
Rm=uavrl.landing.rotationFromPlane(betaX-h*betaRateX,betaY-h*betaRateY,yaw-h*yawRate);
Rdot=(Rp-Rm)/(2*h);
pCdot=C.R_CB*(Rdot'*rW-R'*vRel(:));
tanH=tan(C.hfov/2);
tanV=(C.height/2)/C.fy;
image=[pC(1)/pC(3)/tanH;pC(2)/pC(3)/tanV];
imageDot=[(pCdot(1)*pC(3)-pC(1)*pCdot(3))/pC(3)^2/tanH; ...
          (pCdot(2)*pC(3)-pC(2)*pCdot(3))/pC(3)^2/tanV];
% Optical x is the body x-axis, optical y the negative body y-axis (R_CB).
s=diag(C.R_CB(1:2,1:2));
c=s.*image;
cDot=s.*imageDot;
end

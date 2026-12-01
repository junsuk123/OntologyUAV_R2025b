function R = rotationFromPlane(betaX,betaY,yaw)
% Body-to-world rotation from the observation's attitude coordinates
% (inverse of attitudePlane for tilts below 90 deg).
bz=[tan(betaX);tan(betaY);1];
bz=bz/norm(bz);
theta=atan2(cos(yaw)*bz(1)+sin(yaw)*bz(2),bz(3));
bx=[cos(yaw)*cos(theta);sin(yaw)*cos(theta);-sin(theta)];
by=cross(bz,bx);
R=[bx by bz];
end

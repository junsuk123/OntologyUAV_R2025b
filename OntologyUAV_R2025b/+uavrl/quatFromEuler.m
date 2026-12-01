function q=quatFromEuler(e)
% ZYX Euler to scalar-first quaternion [w x y z].
phi=e(1); theta=e(2); psi=e(3);
cr=cos(phi/2); sr=sin(phi/2);
cp=cos(theta/2); sp=sin(theta/2);
cy=cos(psi/2); sy=sin(psi/2);
q=[cy*cp*cr+sy*sp*sr, ...
   cy*cp*sr-sy*sp*cr, ...
   cy*sp*cr+sy*cp*sr, ...
   sy*cp*cr-cy*sp*sr];
q=q/norm(q);
end

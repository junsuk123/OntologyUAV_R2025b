function x = signedScaleInverse(u,s)
% Inverse of signedScale: x = s*u/(1-|u|). A value at the bound is not
% invertible; it is treated as the largest representable magnitude.
u=max(-0.999999,min(0.999999,u));
x=s.*u./(1-abs(u));
end

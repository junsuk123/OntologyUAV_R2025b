function u = signedScale(x,s)
% Signed, bounded normalisation B(x;s) = x/(|x|+s), in (-1,1). |B| = 0.5 at |x| = s.
u=x./(abs(x)+s);
end

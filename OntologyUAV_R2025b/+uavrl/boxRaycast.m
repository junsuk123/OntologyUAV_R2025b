function t = boxRaycast(o,d,b,tMax)
% Ray-AABB intersection. b=[xmin xmax ymin ymax zmin zmax].
tmin=0; tmax=tMax;
bmin=[b(1);b(3);b(5)]; bmax=[b(2);b(4);b(6)];
for k=1:3
    if abs(d(k))<1e-10
        if o(k)<bmin(k) || o(k)>bmax(k), t=inf; return; end
    else
        t1=(bmin(k)-o(k))/d(k);
        t2=(bmax(k)-o(k))/d(k);
        tn=min(t1,t2); tf=max(t1,t2);
        tmin=max(tmin,tn); tmax=min(tmax,tf);
        if tmax<tmin, t=inf; return; end
    end
end
if tmax<0, t=inf; else, t=max(0,tmin); end
if t>tMax, t=inf; end
end

function p = mapParameters(fun,p)
% Apply fun to every array in a nested parameter struct/cell (e.g. to turn
% numeric parameters into dlarrays and back).
if isstruct(p)
    f=fieldnames(p);
    for i=1:numel(f)
        p.(f{i})=uavrl.landing.mapParameters(fun,p.(f{i}));
    end
elseif iscell(p)
    for i=1:numel(p)
        p{i}=uavrl.landing.mapParameters(fun,p{i});
    end
else
    p=fun(p);
end
end

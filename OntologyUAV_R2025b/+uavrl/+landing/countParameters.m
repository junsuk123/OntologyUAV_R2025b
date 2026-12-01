function n = countParameters(p)
% Number of scalars in a nested parameter struct/cell.
n=0;
if isstruct(p)
    f=fieldnames(p);
    for i=1:numel(f), n=n+uavrl.landing.countParameters(p.(f{i})); end
elseif iscell(p)
    for i=1:numel(p), n=n+uavrl.landing.countParameters(p{i}); end
else
    n=numel(p);
end
end

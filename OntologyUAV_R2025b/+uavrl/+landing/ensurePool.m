function n = ensurePool(cfg)
% Parallel pool for episode collection. Returns the number of workers to
% hand to parfor (0: run serially). An existing pool is used as it is.
% "auto" and "threads" use a thread pool, which shares memory with the
% session; "processes" starts separate MATLAB workers.
% cfg.landing.ppo.workers is an upper limit: the pool is never larger than
% the cluster profile allows.
%
% No pool is started when less than cfg.landing.ppo.minFreeMemoryGB of
% physical memory is free. A thread pool starts its workers inside this
% MATLAB process; on 2026-12-01 a session that did so with under 1 GB free
% was closed by Windows (heap corruption inside the MATLAB runtime, see
% README). Collecting serially is several times slower but leaves the
% session alone.
H=cfg.landing.ppo;
n=0;
if H.parallel=="off" || isempty(ver("parallel")) || ~license("test","Distrib_Computing_Toolbox")
    return
end
pool=gcp("nocreate");
if isempty(pool)
    freeGB=freePhysicalMemoryGB();
    if freeGB<H.minFreeMemoryGB
        warning("uavrl:landing:lowMemory", ...
            "Only %.1f GB of physical memory is free (limit cfg.landing.ppo.minFreeMemoryGB = %.1f). "+ ...
            "No parallel pool is started: episodes are collected serially, which is several times slower. "+ ...
            "Close other programs and run again to use the pool.",freeGB,H.minFreeMemoryGB);
        return
    end
    if H.parallel=="processes", profile="Processes"; else, profile="Threads"; end
    workers=max(1,min(H.workers,feature("numcores")));
    try
        try
            pool=parpool(profile,workers);
        catch
            pool=parpool(profile);       % the profile's own default size
        end
    catch err
        warning("uavrl:landing:noPool", ...
            "No parallel pool (%s). Episodes are collected serially.",err.message);
        return
    end
end
n=pool.NumWorkers;
end

function g = freePhysicalMemoryGB
% Free physical memory in GB; Inf where it cannot be read (not Windows).
g=inf;
if ispc
    try
        [~,system]=memory;
        g=system.PhysicalMemory.Available/2^30;
    catch
    end
end
end

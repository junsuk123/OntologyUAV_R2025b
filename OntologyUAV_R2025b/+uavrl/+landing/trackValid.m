function valid = trackValid(perc,t,cfg)
% Whether the relative-state track can be used at time t: started, finite,
% a measurement accepted recently enough and a bounded position uncertainty.
T=cfg.landing.tracker; tr=perc.tracker;
valid=tr.initialised && all(isfinite(tr.x)) && ...
    isfinite(perc.lastAcceptedStamp) && t-perc.lastAcceptedStamp<=T.maxAge && ...
    sqrt(max(diag(tr.P(1:3,1:3))))<=T.maxPositionSigma;
end

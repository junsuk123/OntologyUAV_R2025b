function [chosen,prob,value,meta] = routePolicy(X,varX,O,p,world,state,t,prev,cfg,sampleAction)
names=uavrl.skillNames();
meta=struct("mode","rule","confidence",1,"scoreCov",zeros(6));
if cfg.router.fixedPolicy~=0
    % Single-skill baseline: no routing at all.
    assert(any(cfg.router.fixedPolicy==1:numel(names)), ...
        "cfg.router.fixedPolicy must be 0 or a skill index from 1 to %d.",numel(names));
    chosen=cfg.router.fixedPolicy;
    prob=zeros(6,1); prob(chosen)=1; value=0;
    meta.mode="fixed"; meta.selectedName=names{chosen};
    return
end
if isempty(p)
    % Rule-based reference router for the inspect-then-land mission.
    [d,~]=uavrl.minObstacleDistance(state.p,world,t);
    w=uavrl.worldAtTime(world,t);
    padDist=norm(w.pad.position-state.p);
    mission=uavrl.missionStatus(state,world,t);
    if d<cfg.router.ruleAvoidDistance
        chosen=3;                       % too close to something: avoid
    elseif ~mission.surveyDone
        chosen=4;                       % inspection points left: explore
    elseif padDist<7.5
        chosen=5;                       % inspection done, pad near: land
    else
        chosen=1;                       % inspection done, pad far: cruise to it
    end
    prob=zeros(6,1); prob(chosen)=1; value=0;
    meta.selectedName=names{chosen};
    return
end

[logits,v]=uavrl.rgatForward(p,dlarray(single(X)),O);
q=double(extractdata(logits(:)));
value=double(extractdata(v));
q=q/max(cfg.router.temperature,1e-3);
q=q-max(q);
prob=exp(q); prob=prob/(sum(prob)+eps);

if cfg.router.computeUncertainty
    U=uavrl.estimatePolicyUncertainty(p,X,varX,O);
    meta.mode="R-GAT+covariance";
    meta.scoreCov=U.Pq;
    [~,ord]=sort(U.q,"descend");
    if numel(ord)>1
        meta.confidence=U.rankConfidence(ord(1),ord(2));
    end
    meta.rankConfidence=U.rankConfidence;
end

if sampleAction
    c=cumsum(prob);
    chosen=find(rand<=c,1,"first");
    if isempty(chosen), chosen=numel(prob); end
else
    [~,chosen]=max(prob);
end

if cfg.router.useConfidenceGate && meta.confidence<cfg.router.confidenceThreshold
    [d,~]=uavrl.minObstacleDistance(state.p,world,t);
    if d<5, chosen=3; else, chosen=6; end
    meta.mode=meta.mode+"-fallback";
end
meta.selectedName=names{chosen};
end

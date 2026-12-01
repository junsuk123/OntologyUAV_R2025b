function [policy,history,finalPolicy] = train(cfg,options)
% PPO training of the landing policy selected by cfg.landing.policy.actor.
%   policy       the policy with the best validation result (deterministic
%                episodes on fixed seeds that are never used for training)
%   finalPolicy  the policy after the last iteration
%   history      one row per iteration
%   options.iterations      overrides cfg.landing.ppo.iterations
%   options.verbose         print one line per iteration (default true)
%   options.checkpointFile  MAT-file rewritten after every validation with
%                           the best policy so far and the history, so that
%                           a session that ends early leaves them behind
%
% Episodes are collected with sampled actions, in parallel when a pool is
% available. The actor is updated with the clipped surrogate on the stored
% latent actions, the critic with the squared error on returns; they are two
% networks with two optimisers. A time-limit end is not a terminal state:
% its value is bootstrapped from the critic.
if nargin<2, options=struct(); end
H=cfg.landing.ppo;
if isfield(options,"iterations"), H.iterations=options.iterations; end
verbose=~isfield(options,"verbose") || options.verbose;
checkpointFile="";
if isfield(options,"checkpointFile"), checkpointFile=string(options.checkpointFile); end

rng(H.seed,"twister");
O=uavrl.landing.ontology(cfg);
toDl=@(x)dlarray(x);
actor=uavrl.landing.mapParameters(toDl,uavrl.landing.actorInit(cfg,O));
critic=uavrl.landing.mapParameters(toDl,uavrl.landing.criticInit(cfg));
nWorkers=uavrl.landing.ensurePool(cfg);
validationSeeds=9000000+(1:H.evalEpisodes);

aAvg=[]; aAvgSq=[]; cAvg=[]; cAvgSq=[]; aCount=0; cCount=0;
bestScore=-inf; policy=[];
totalSteps=0; tStart=tic;
history=table();
if verbose
    fprintf("Actor ""%s"": %d parameters, critic %d. Workers: %d.\n",O.actor, ...
        uavrl.landing.countParameters(actor),uavrl.landing.countParameters(critic),nWorkers);
end

for it=1:H.iterations
    pol=makePolicy(actor,critic,O,cfg,it-1);
    % Whole episodes, in parallel batches, until the iteration has its steps.
    % Every episode seeds the generator it runs with. Without a pool that is
    % the generator of this session, which also shuffles the minibatches, so
    % it is put back afterwards: training gives the same result with and
    % without a pool.
    generator=rng;
    trajs={}; collected=0; batch=0;
    while collected<H.stepsPerIteration
        seeds=H.seed*1e7+it*1e4+batch*H.episodesPerBatch+(1:H.episodesPerBatch);
        part=cell(1,numel(seeds));
        parfor (e=1:numel(seeds),nWorkers)
            part{e}=uavrl.landing.runEpisode(cfg,pol,seeds(e),false);
        end
        trajs=[trajs,part]; %#ok<AGROW>
        collected=collected+sum(cellfun(@(t)t.steps,part));
        batch=batch+1;
    end
    rng(generator);
    nE=numel(trajs);

    % ---- Advantages and return targets (GAE), episode by episode ---------
    adv=cell(1,nE); ret=cell(1,nE); val=cell(1,nE);
    for e=1:nE
        tr=trajs{e};
        v=H.valueScale*uavrl.landing.criticForward(pol.critic,tr.obs);
        vLast=0;
        if ~tr.terminal
            vLast=H.valueScale*uavrl.landing.criticForward(pol.critic,tr.lastObs);
        end
        [adv{e},ret{e}]=gae(tr.reward,v,vLast,H.gamma,H.lambda);
        val{e}=v;
    end
    T=[trajs{:}];
    obs=[T.obs]; z=[T.z]; oldLogp=[T.logp];
    if O.actor=="mlp", in=obs; else, in=[T.U]; end
    adv=[adv{:}]; ret=[ret{:}]; val=[val{:}];
    N=numel(adv);
    advN=(adv-mean(adv))/(std(adv)+1e-8);
    target=ret/H.valueScale;

    % ---- Updates -----------------------------------------------------------
    actorActive=true; klEpoch=0; entropy=0; valueLoss=0;
    for epoch=1:H.epochs
        order=randperm(N);
        klSum=0; nBatch=0; lossSum=0;
        for first=1:H.miniBatch:N
            idx=order(first:min(first+H.miniBatch-1,N));
            if numel(idx)<32, continue; end
            if actorActive
                [~,g,kl,entropy]=dlfeval(@uavrl.landing.actorLoss,actor, ...
                    in(:,idx),z(:,idx),oldLogp(idx),advN(idx),O,cfg);
                g=clipGradients(g,H.maxGradNorm);
                aCount=aCount+1;
                [actor,aAvg,aAvgSq]=adamupdate(actor,g,aAvg,aAvgSq,aCount,H.actorLearnRate);
                klSum=klSum+double(extractdata(kl));
            end
            [lossC,g]=dlfeval(@uavrl.landing.criticLoss,critic,obs(:,idx),target(idx));
            g=clipGradients(g,H.maxGradNorm);
            cCount=cCount+1;
            [critic,cAvg,cAvgSq]=adamupdate(critic,g,cAvg,cAvgSq,cCount,H.criticLearnRate);
            lossSum=lossSum+double(extractdata(lossC));
            nBatch=nBatch+1;
        end
        valueLoss=lossSum/max(1,nBatch);
        if actorActive
            klEpoch=klSum/max(1,nBatch);
            % Stop moving the policy away from the one that collected the data.
            if klEpoch>1.5*H.targetKL, actorActive=false; end
        end
    end

    % ---- Bookkeeping -------------------------------------------------------
    reasons=[T.reason];
    totalSteps=totalSteps+N;
    row.Iteration=it;
    row.Steps=N;
    row.Episodes=nE;
    row.TotalSteps=totalSteps;
    row.MeanReturn=mean([T.return]);
    row.SuccessRate=mean([T.success]);
    row.Unsafe=mean(reasons=="unsafe_contact");
    row.Ground=mean(reasons=="ground_contact");
    row.Lost=mean(reasons=="lost");
    row.TimeLimit=mean(reasons=="time_limit");
    row.KL=klEpoch;
    row.Sigma=mean(exp(double(extractdata(actor.logStd))));
    row.Entropy=double(extractdata(entropy));
    row.ValueLoss=valueLoss;
    row.ExplainedVariance=1-var(ret-val)/max(var(ret),1e-12);
    row.ValidationSuccess=nan;
    row.ValidationReturn=nan;
    if mod(it,H.evalEvery)==0 || it==H.iterations
        candidate=makePolicy(actor,critic,O,cfg,it);
        generator=rng;
        summary=uavrl.landing.evaluate(cfg,candidate,validationSeeds,true,nWorkers);
        rng(generator);
        row.ValidationSuccess=summary.successRate;
        row.ValidationReturn=summary.meanReturn;
        score=summary.successRate+1e-3*summary.meanReturn;
        if score>bestScore
            bestScore=score;
            policy=candidate;
            policy.validation=summary;
        end
    end
    row.Seconds=toc(tStart);
    history=[history;struct2table(row)]; %#ok<AGROW>
    if checkpointFile~="" && ~isnan(row.ValidationSuccess)
        % What has been learned so far survives if the session ends early.
        save(checkpointFile,"policy","history","cfg");
    end
    if verbose
        fprintf("it %3d | steps %8d | episodes %3d | return %7.2f | success %5.1f %% | unsafe %3.0f %% ground %3.0f %% lost %3.0f %% timeout %3.0f %% | KL %.4f | sigma %.2f | EV %5.2f", ...
            it,totalSteps,nE,row.MeanReturn,100*row.SuccessRate,100*row.Unsafe,100*row.Ground, ...
            100*row.Lost,100*row.TimeLimit,row.KL,row.Sigma,row.ExplainedVariance);
        if ~isnan(row.ValidationSuccess)
            fprintf(" | validation %5.1f %% (return %.2f)",100*row.ValidationSuccess,row.ValidationReturn);
        end
        fprintf(" | %.0f s\n",row.Seconds);
    end
end
finalPolicy=makePolicy(actor,critic,O,cfg,H.iterations);
if isempty(policy), policy=finalPolicy; end
end

function pol = makePolicy(actor,critic,O,cfg,iteration)
toNum=@(x)double(extractdata(x));
pol.type=O.actor;
pol.O=O;
pol.actor=uavrl.landing.mapParameters(toNum,actor);
pol.critic=uavrl.landing.mapParameters(toNum,critic);
pol.iteration=iteration;
pol.cfg=cfg;
end

function [adv,ret] = gae(r,v,vLast,gamma,lambda)
n=numel(r);
adv=zeros(1,n);
next=vLast; acc=0;
for t=n:-1:1
    delta=r(t)+gamma*next-v(t);
    acc=delta+gamma*lambda*acc;
    adv(t)=acc;
    next=v(t);
end
ret=adv+v;
end

function g = clipGradients(g,maxNorm)
total=sqrt(sumSquares(g));
if total>maxNorm
    s=maxNorm/total;
    g=uavrl.landing.mapParameters(@(x)x*s,g);
end
end

function s = sumSquares(g)
s=0;
if isstruct(g)
    f=fieldnames(g);
    for i=1:numel(f), s=s+sumSquares(g.(f{i})); end
elseif iscell(g)
    for i=1:numel(g), s=s+sumSquares(g{i}); end
else
    s=double(extractdata(sum(g.^2,"all")));
end
end

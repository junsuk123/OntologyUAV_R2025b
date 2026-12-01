function [summary,T,trajs] = evaluate(cfg,pol,seeds,deterministic,nWorkers)
% Fly one landing episode per seed and summarise the outcomes.
%   deterministic  true: the policy mean; false: sampled actions
%   T        one row per episode
%   summary  success rate, outcome counts and touchdown statistics
if nargin<4, deterministic=true; end
if nargin<5, nWorkers=0; end
n=numel(seeds);
trajs=cell(1,n);
parfor (i=1:n,nWorkers)
    trajs{i}=uavrl.landing.runEpisode(cfg,pol,seeds(i),deterministic);
end
reason=strings(n,1); success=false(n,1); duration=zeros(n,1); ret=zeros(n,1);
position=nan(n,1); horizontalSpeed=nan(n,1); sinkRate=nan(n,1); tiltDeg=nan(n,1);
for i=1:n
    tr=trajs{i};
    reason(i)=tr.reason; success(i)=tr.success;
    duration(i)=tr.steps*cfg.sim.controlDt; ret(i)=tr.return;
    if isfield(tr.touch,"position")
        position(i)=tr.touch.position; horizontalSpeed(i)=tr.touch.horizontalSpeed;
        sinkRate(i)=tr.touch.sinkRate; tiltDeg(i)=rad2deg(tr.touch.tilt);
    end
end
seed=seeds(:);
T=table(seed,reason,success,duration,ret,position,horizontalSpeed,sinkRate,tiltDeg, ...
    'VariableNames',["Seed","Outcome","Success","Duration_s","Return", ...
    "TouchPosition_m","TouchHorizontalSpeed_mps","TouchSinkRate_mps","TouchTilt_deg"]);
summary.episodes=n;
summary.successRate=mean(success);
summary.meanReturn=mean(ret);
for name=["landing_success","unsafe_contact","ground_contact","lost","time_limit"]
    summary.(name)=sum(reason==name);
end
summary.meanDurationSuccess=mean(duration(success));
summary.meanTouchPosition=mean(position(success));
summary.meanTouchSinkRate=mean(sinkRate(success));
end

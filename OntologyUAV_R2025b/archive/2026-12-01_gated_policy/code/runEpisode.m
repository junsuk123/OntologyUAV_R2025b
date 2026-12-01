function [traj,log] = runEpisode(cfg,pol,seed,deterministic)
% One landing episode with a policy (see uavrl.landing.act for pol).
%   traj  what PPO needs: obs (26xT), U (44xT), z (3xT), logp and reward
%         (1xT), lastObs (observation after the last step), terminal, plus
%         the outcome: reason, success, steps, return, touch
%   log   (optional) time histories for evaluation and figures; row k is the
%         decision at time log.t(k) and the control step that followed
if nargin<4, deterministic=true; end
wantLog=nargout>1;
env=uavrl.landing.envReset(cfg,seed);
N=env.maxSteps;
traj.obs=zeros(26,N); traj.U=zeros(44,N); traj.z=zeros(3,N);
traj.logp=zeros(1,N); traj.reward=zeros(1,N);
if wantLog
    log.t=zeros(N,1); log.p=zeros(N,3); log.v=zeros(N,3); log.euler=zeros(N,3);
    log.padP=zeros(N,3); log.padV=zeros(N,3);
    log.eEst=zeros(N,3); log.vrEst=zeros(N,2); log.vuEst=zeros(N,3);
    log.action=zeros(N,3); log.mu=zeros(N,3); log.components=nan(N,7);
    log.status=zeros(N,1); log.age=nan(N,4);
    log.trackValid=false(N,1); log.navValid=false(N,1); log.inView=false(N,1);
    log.reward=zeros(N,1);
    log.terms=struct("progress",cell(N,1),"time",[],"control",[],"actionRate",[], ...
        "relativeSpeed",[],"sink",[],"view",[],"terminal",[]);
end
for k=1:N
    if wantLog
        [a,z,logp,mu,aux]=uavrl.landing.act(pol,env,cfg,deterministic);
        w=uavrl.worldAtTime(env.world,env.t);
        msg=env.msg;
        log.t(k)=env.t-env.t0;
        log.p(k,:)=env.state.p'; log.v(k,:)=env.state.v'; log.euler(k,:)=env.state.euler';
        log.padP(k,:)=w.pad.position'; log.padV(k,:)=w.pad.velocityNow';
        log.eEst(k,:)=[msg.relative_position.x,msg.relative_position.y,msg.relative_position.z];
        log.vrEst(k,:)=msg.relative_velocity_xy;
        log.vuEst(k,:)=[msg.uav_velocity.x,msg.uav_velocity.y,msg.uav_velocity.z];
        log.action(k,:)=a'; log.mu(k,:)=mu';
        if isfield(aux,"components"), log.components(k,:)=aux.components'; end
        log.status(k)=double(msg.measurement_status);
        stamps=[msg.last_image_stamp,msg.last_processed_image_stamp, ...
            msg.last_accepted_image_stamp,msg.navigation_sample_stamp];
        for i=1:4
            if msg.stamp_valid(i)
                log.age(k,i)=env.t-uavrl.landing.stampToSeconds(stamps(i));
            end
        end
        log.trackValid(k)=msg.track_valid; log.navValid(k)=msg.navigation_valid;
        log.inView(k)=uavrl.landing.markerInView(env.state,w,cfg);
    else
        [a,z,logp]=uavrl.landing.act(pol,env,cfg,deterministic);
    end
    traj.obs(:,k)=env.obs; traj.U(:,k)=env.U; traj.z(:,k)=z; traj.logp(k)=logp;
    [env,r,done,info]=uavrl.landing.envStep(env,a,cfg);
    traj.reward(k)=r;
    if wantLog
        log.reward(k)=r; log.terms(k)=info.terms;
    end
    if done, break; end
end
traj.obs=traj.obs(:,1:k); traj.U=traj.U(:,1:k); traj.z=traj.z(:,1:k);
traj.logp=traj.logp(1:k); traj.reward=traj.reward(1:k);
traj.lastObs=env.obs;
traj.terminal=info.terminal;
traj.reason=info.reason;
traj.success=info.reason=="landing_success";
traj.steps=k;
traj.return=sum(traj.reward);
traj.touch=info.touch;
traj.seed=seed;
if wantLog
    f=fieldnames(log);
    for i=1:numel(f), log.(f{i})=log.(f{i})(1:k,:); end
    log.final.t=env.t-env.t0;
    w=uavrl.worldAtTime(env.world,env.t);
    log.final.p=env.state.p'; log.final.padP=w.pad.position';
    log.reason=info.reason;
    log.touch=info.touch;
    log.scenario=env.scenario;
    log.world=env.world;
    log.seed=seed;
end
end

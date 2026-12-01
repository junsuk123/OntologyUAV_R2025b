% Fast checks of the landing pipeline: coordinates, camera geometry,
% observation semantics, ontology structure, policy network, closed loop.
% No training required.
clear; clc;
cfg = uavrl.defaultConfig();
L = cfg.landing;
S = uavrl.landing.statusCodes();
rng(7,"twister");

% ---- 1. Attitude coordinates and normalisation ------------------------------
for k = 1:50
    euler = [deg2rad(35)*(2*rand(2,1)-1);pi*(2*rand-1)];
    omega = 0.8*randn(3,1);
    [beta,betaRate,yaw,yawRate] = uavrl.landing.attitudePlane(euler,omega);
    R = uavrl.landing.rotationFromPlane(beta(1),beta(2),yaw);
    assert(norm(R-uavrl.rotationZYX(euler)) < 1e-9,"rotationFromPlane does not invert attitudePlane.");
    % Rates against a finite difference along the Euler kinematics.
    E = [1 sin(euler(1))*tan(euler(2)) cos(euler(1))*tan(euler(2)); ...
         0 cos(euler(1)) -sin(euler(1)); ...
         0 sin(euler(1))/cos(euler(2)) cos(euler(1))/cos(euler(2))];
    h = 1e-6;
    [beta2,~,yaw2] = uavrl.landing.attitudePlane(euler+h*E*omega,omega);
    assert(norm([(beta2-beta)/h;(yaw2-yaw)/h]-[betaRate;yawRate]) < 1e-4,"Attitude rates are wrong.");
end
x = 5*randn(1,100);
assert(max(abs(uavrl.landing.signedScaleInverse(uavrl.landing.signedScale(x,2),2)-x)) < 1e-9);
fprintf("Attitude coordinates and normalisation: passed.\n");

% ---- 2. View geometry against the camera model ------------------------------
C = L.camera;
for k = 1:50
    euler = [deg2rad(20)*(2*rand(2,1)-1);0.3*randn];
    omega = 0.5*randn(3,1);
    e = [2*randn(2,1);3+3*rand];                 % p_uav - p_pad
    vRel = randn(3,1);
    [beta,betaRate,yaw,yawRate] = uavrl.landing.attitudePlane(euler,omega);
    [c,cDot,valid] = uavrl.landing.viewGeometry(e,vRel,beta(1),beta(2),yaw, ...
        betaRate(1),betaRate(2),yawRate,cfg);
    project = @(eul,rel) C.R_CB*(uavrl.rotationZYX(eul)'*(-rel)-C.t_BC);
    pc = project(euler,e);
    pixel = [C.fx*pc(1)/pc(3)+C.cx;C.fy*pc(2)/pc(3)+C.cy];
    expected = [(pixel(1)-C.cx)/(C.width/2);-(pixel(2)-C.cy)/(C.height/2)];
    assert(valid && norm(c-expected) < 1e-9,"viewGeometry disagrees with the pinhole projection.");
    h = 1e-5;                                    % and its rate with the motion
    E = [1 sin(euler(1))*tan(euler(2)) cos(euler(1))*tan(euler(2)); ...
         0 cos(euler(1)) -sin(euler(1)); ...
         0 sin(euler(1))/cos(euler(2)) cos(euler(1))/cos(euler(2))];
    pc2 = project(euler+h*E*omega,e+h*vRel);
    c2 = [pc2(1)/pc2(3)/tan(C.hfov/2);-pc2(2)/pc2(3)/((C.height/2)/C.fy)];
    assert(norm((c2-c)/h-cDot) < 1e-3*(1+norm(cDot)),"Image rate is wrong.");
end
[~,~,valid] = uavrl.landing.viewGeometry([0;0;-2],zeros(3,1),0,0,0,0,0,0,cfg);
assert(~valid,"A pad above the camera must not project.");
fprintf("Camera projection inside the graph: passed.\n");

% ---- 3. Observation message and status semantics ----------------------------
schema = uavrl.landing.observationSchema(cfg);
assert(height(schema) == 26 && sum(schema.group=="physical") == 14 && sum(schema.group=="status") == 12);
% Nothing received yet.
perc = uavrl.landing.perceptionInit(cfg,struct("outage",[inf inf]));
msg = uavrl.landing.observationMsg(perc,0,cfg);
o = uavrl.landing.observationVector(msg,cfg);
assert(msg.measurement_status == S.NONE && ~any(msg.stamp_valid) && ~msg.track_valid && ~msg.navigation_valid);
assert(all(o(1:5) == 0) && all(o(15:18) == 1) && isequal(o(19:24)',[1 0 0 0 0 0]));

env = uavrl.landing.envReset(cfg,11);
assert(env.msg.track_valid && env.msg.navigation_valid && all(env.msg.stamp_valid));
assert(numel(env.obs) == 26 && all(isfinite(env.obs)) && all(abs(env.obs) <= 1) && sum(env.obs(19:24)) == 1);
assert(isequal(size(env.U),[44 1]) && all(isfinite(env.U)));
% The platform velocity is not observed: it is v_u - v_r, the tracker's estimate.
vp = [env.msg.uav_velocity.x;env.msg.uav_velocity.y]-env.msg.relative_velocity_xy(:);
assert(norm(vp-env.perc.tracker.x(4:5)) < 1e-12);
w = uavrl.worldAtTime(env.world,env.t);
eTrue = env.state.p-w.pad.position;
eEst = [env.msg.relative_position.x;env.msg.relative_position.y;env.msg.relative_position.z];
assert(norm(eEst-eTrue) < 0.6,"Relative position estimate is off by %.2f m.",norm(eEst-eTrue));

% Image outage: frames stop, the filter only predicts. The image and
% accepted-measurement ages grow, the status keeps the last result.
env.perc.outage = [env.t,env.t+1.0];
acceptedBefore = env.perc.lastAcceptedStamp;
for i = 1:90
    env = uavrl.landing.simStep(env,[0;0;0],cfg);
end
env = uavrl.landing.observe(env,cfg);
tk = uavrl.landing.stampToSeconds(env.msg.header.stamp);
ageImage = tk-uavrl.landing.stampToSeconds(env.msg.last_image_stamp);
ageAccepted = tk-uavrl.landing.stampToSeconds(env.msg.last_accepted_image_stamp);
assert(ageImage > 0.85 && ageAccepted > 0.85,"Ages did not grow during the image outage.");
assert(env.perc.lastAcceptedStamp <= acceptedBefore+L.camera.latency+1e-9, ...
    "A prediction must not refresh the accepted-measurement stamp.");
assert(abs(env.perc.tracker.stamp-env.t) < 1e-9,"The filter state time must follow the prediction.");
assert(env.msg.track_valid,"A 0.9 s gap is inside cfg.landing.tracker.maxAge.");
assert(env.obs(15) > 0.6 && env.obs(17) > 0.6);
for i = 1:40
    env = uavrl.landing.simStep(env,[0;0;0],cfg);
end
env = uavrl.landing.observe(env,cfg);
assert(env.obs(15) < 0.2,"The image age did not recover after the outage.");

% Marker outside the image: frames arrive, nothing is detected, the track
% expires.
w = uavrl.worldAtTime(env.world,env.t);
env.state.p = w.pad.position+[9;0;5];
env.state.v = w.pad.velocityNow;
for i = 1:round((L.tracker.maxAge+0.5)/cfg.sim.dt)
    env = uavrl.landing.simStep(env,[0;0;0],cfg);
end
env = uavrl.landing.observe(env,cfg);
assert(env.msg.measurement_status == S.NO_MARKER && env.obs(20) == 1);
assert(env.obs(15) < 0.2 && env.obs(17) > 0.8,"Images arrive but no measurement is accepted.");
assert(~env.msg.track_valid && env.msg.navigation_valid);
fprintf("Observation message, time stamps and status codes: passed.\n");

% ---- 4. Ontology -------------------------------------------------------------
O = uavrl.landing.ontology(cfg);
assert(numel(O.node) == 19 && numel(O.edge) == 42);
relation = string({O.edge.relation});
expected = struct("qualifiesEstimate",6,"informsApproach",4,"affectsVisibility",10, ...
    "conditionsContact",8,"informsLanding",6,"informsDescent",5,"informsVertical",3);
for r = string(fieldnames(expected))'
    assert(sum(relation==r) == expected.(r),"Relation %s has the wrong number of edges.",r);
end
assert(all([O.edge.src] < [O.edge.dst]),"The graph must be acyclic and in execution order.");
dims = struct("Q",12,"Z",2,"H",2,"G",1,"M",2,"A",2,"S",12,"V",31,"C",22,"L",12,"E",20,"D",12);
for i = 1:numel(O.node)
    assert(O.node(i).inputDim == dims.(O.node(i).class));
end
assert(isequal(sort([O.node.inputRows]),1:44),"Every graph input belongs to exactly one node.");
% The control nodes end the graph and output one action mean each; every
% other node outputs a feature vector for the relations that leave it.
control = O.actionNodes;
assert(isequal([O.node(control).symbol],["Lx","Ly","D"]));
assert(all([O.node(control).outputDim] == 1) && ~any(ismember([O.edge.src],control)));
others = setdiff(1:numel(O.node),control);
assert(all([O.node(others).outputDim] == L.policy.featureDim) && all(ismember(others,[O.edge.src])), ...
    "Every node that is not a control node must feed at least one relation.");
fprintf("Ontology: 19 nodes, 42 relations, DAG, MLP widths, control nodes: passed.\n");

% ---- 5. Policy network ---------------------------------------------------------
A = uavrl.landing.actorInit(cfg,O);
policy = struct("type","reference");
traj = uavrl.landing.runEpisode(cfg,policy,21,true);
U = traj.U; obs = traj.obs;
[mu,aux] = uavrl.landing.actorForward(A,U,O);
assert(isequal(size(mu),[3 size(U,2)]) && all(isfinite(mu),"all"));
% The actor is the node MLPs and the relation MLPs, nothing else: one
% parameter set per node and relation key, and the action mean is the output
% of the control nodes as it is.
assert(isequal(sort(string(fieldnames(A)))',["edge","logStd","node"]));
assert(isequal(sort(string(fieldnames(A.node)))',unique(string(O.nodeKey))) && ...
    isequal(sort(string(fieldnames(A.edge)))',unique(string(O.edgeKey))));
h = aux.nodeFeatures;
assert(isequal(mu,[h{O.index.Lx};h{O.index.Ly};h{O.index.D}]), ...
    "The action mean is not the output of the control nodes.");
% Information only flows along the relations: the Y-plane position input
% reaches mu_y and mu_z, never mu_x.
U2 = U; U2(O.node(O.index.Gy).inputRows,:) = U2(O.node(O.index.Gy).inputRows,:)+0.3;
mu2 = uavrl.landing.actorForward(A,U2,O);
assert(max(abs(mu2(1,:)-mu(1,:))) == 0 && max(abs(mu2(2,:)-mu(2,:))) > 0 && ...
    max(abs(mu2(3,:)-mu(3,:))) > 0);
% Shared plane modules: exchanging the X- and Y-plane inputs exchanges mu_x and mu_y.
swap = 1:44; swap([17 18]) = [18 17]; swap(19:22) = [21 22 19 20]; swap(23:26) = [25 26 23 24];
swap(27:40) = [34:40 27:33]; swap(41:44) = [43 44 41 42];
mu3 = uavrl.landing.actorForward(A,U(swap,:),O);
assert(max(abs(mu3(1,:)-mu(2,:))) < 1e-12 && max(abs(mu3(2,:)-mu(1,:))) < 1e-12);
for actor = ["semantic_mlp","mlp"]
    c2 = cfg; c2.landing.policy.actor = actor;
    O2 = uavrl.landing.ontology(c2); A2 = uavrl.landing.actorInit(c2,O2);
    if actor == "mlp", in = obs; else, in = U; end
    assert(all(isfinite(uavrl.landing.actorForward(A2,in,O2)),"all"));
end
assert(isequal(size(uavrl.landing.criticForward(uavrl.landing.criticInit(cfg),obs)),[1 size(obs,2)]));
fprintf("Policy network: only node and relation MLPs, relation paths, plane sharing: passed.\n");

if exist("dlarray","file") == 2
    toDl = @(x)dlarray(x);
    n = size(U,2);
    [loss,g] = dlfeval(@uavrl.landing.actorLoss,uavrl.landing.mapParameters(toDl,A), ...
        U,mu+0.3*randn(3,n),zeros(1,n),randn(1,n),O,cfg);
    assert(isfinite(extractdata(loss)));
    for part = ["node","edge"]
        for key = string(fieldnames(g.(part)))'
            gn = extractdata(sum(g.(part).(key).W1.^2,"all"));
            assert(isfinite(gn) && gn > 0,"No policy gradient reaches %s.%s.",part,key);
        end
    end
    fprintf("PPO policy loss reaches every node and relation MLP: passed.\n");
else
    fprintf("Deep Learning Toolbox not found: gradient test skipped.\n");
end

% ---- 6. Touchdown judgement and reward ---------------------------------------
env = uavrl.landing.envReset(cfg,31);
w = uavrl.worldAtTime(env.world,env.t);
st = env.state; st.euler = [0;0;0];
onPad = @(offset,vRel,euler) placeOnPad(st,w,offset,vRel,euler,cfg);
judge = @(s,before) uavrl.landing.contactCheck(s,before,env.world,env.t,cfg);
assert(judge(onPad(0.2,[0.1;0;-0.3],[0;0;0]),0.01) == "landing_success");
assert(judge(onPad(0.55,[0;0;-0.3],[0;0;0]),0.01) == "unsafe_contact","Offset beyond the tolerance.");
assert(judge(onPad(0.2,[0.6;0;-0.3],[0;0;0]),0.01) == "unsafe_contact","Horizontal speed beyond the tolerance.");
assert(judge(onPad(0.2,[0;0;-0.9],[0;0;0]),0.01) == "unsafe_contact","Sink rate beyond the tolerance.");
assert(judge(onPad(0.2,[0;0;-0.3],[deg2rad(15);0;0]),0.01) == "unsafe_contact","Tilt beyond the tolerance.");
assert(judge(onPad(0.2,[0;0;-0.1],[0;0;0]),-0.10) == "unsafe_contact","Reaching the pad from its side.");
beside = st; beside.p = w.pad.position+[2;0;0]; beside.p(3) = 0.18;
assert(judge(beside,1) == "ground_contact");
far = st; far.p = w.pad.position+[L.scenario.maxRange+1;0;5];
assert(judge(far,5) == "lost");
above = st; above.p = w.pad.position+[0;0;3];
assert(judge(above,3) == "");
% Progress: approaching counts; descending away from the pad axis does not.
% (3 m from the axis the funnel is 4.05 m high.)
p0 = progressAt(st,env,3,4,cfg); p1 = progressAt(st,env,2,4,cfg);
p2 = progressAt(st,env,3,2,cfg); p3 = progressAt(st,env,0,2,cfg);
assert(p1.d+p1.he < p0.d+p0.he-0.5,"Approaching the pad axis must be progress.");
assert(abs((p2.d+p2.he)-(p0.d+p0.he)) < 1e-9,"Descending off the pad axis must not be progress.");
assert(abs(p3.he-2) < 1e-9,"Above the pad the height itself counts.");
[rSuccess,~] = uavrl.landing.reward(onPad(0.2,[0;0;-0.3],[0;0;0]),env.world,env.t,[0;0;0],[0;0;0], ...
    "landing_success",struct("position",0.2,"excess",0.5),p3,cfg);
[rGround,~] = uavrl.landing.reward(beside,env.world,env.t,[0;0;0],[0;0;0],"ground_contact",struct(),p3,cfg);
assert(rSuccess > 0 && rGround < 0);
fprintf("Touchdown judgement and reward: passed.\n");

% ---- 7. Comparison conditions ------------------------------------------------------
conditions = uavrl.landing.comparisonConditions(cfg);
assert(conditions(1).name == "nominal" && isequal(conditions(1).cfg,cfg));
for c = conditions(2:end)
    assert(~isequal(c.cfg,cfg),"Condition %s does not differ from the training distribution.",c.name);
    % What the policy input means must stay as trained.
    assert(isequal(c.cfg.landing.obs,L.obs) && isequal(c.cfg.landing.contact,L.contact) && ...
        isequal(c.cfg.landing.pad,L.pad) && isequal(c.cfg.landing.policy,L.policy) && ...
        isequal(c.cfg.control,cfg.control),"Condition %s changes the policy interface.",c.name);
    for field = ["width","height","fx","fy","cx","cy","R_CB","t_BC","rate","latency"]
        assert(isequal(c.cfg.landing.camera.(field),L.camera.(field)));
    end
end
outage = conditions([conditions.name] == "long_outage").cfg;
envOutage = uavrl.landing.envReset(outage,41);
assert(envOutage.scenario.outage(1) <= envOutage.t0+3.0+1e-9 && diff(envOutage.scenario.outage) >= 1.0, ...
    "The long outage must fall inside the approach.");
fprintf("Comparison conditions leave the policy interface as trained: passed.\n");

% ---- 8. Closed loop --------------------------------------------------------------
assert(traj.success,"The reference controller did not land on the test seed (%s).",traj.reason);
randomPolicy = struct("type","ontology","O",O,"actor",A);
traj = uavrl.landing.runEpisode(cfg,randomPolicy,22,false);
assert(all(isfinite(traj.obs),"all") && all(isfinite(traj.reward)) && traj.reason ~= "");
fprintf("Closed loop: reference controller lands, untrained policy episode ends (%s): passed.\n",traj.reason);

function s = placeOnPad(s,w,offset,vRel,euler,cfg)
% Vehicle state just in contact with the pad, offset along x from its centre.
s.p = w.pad.position+[offset;0;cfg.landing.pad.contactHeight-0.001];
s.v = w.pad.velocityNow+vRel;
s.euler = euler;
end

function progress = progressAt(s,env,d,h,cfg)
% Progress measure of the reward at horizontal distance d and height h.
w = uavrl.worldAtTime(env.world,env.t);
s.p = w.pad.position+[d;0;h+cfg.landing.pad.contactHeight];
[~,~,progress] = uavrl.landing.reward(s,env.world,env.t,[0;0;0],[0;0;0],"",struct(),[],cfg);
end

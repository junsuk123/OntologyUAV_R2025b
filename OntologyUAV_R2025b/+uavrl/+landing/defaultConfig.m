function L = defaultConfig(cfg)
% Parameters of the moving-platform landing task and of the policy network
% made of local MLPs placed on the landing ontology. Returned as cfg.landing by uavrl.defaultConfig; cfg
% supplies the simulator settings the landing task builds on.
%
% All frames follow ROS REP-103: world "map" is ENU, body "base_link" is FLU,
% the camera frame is the optical frame (x right, y down, z forward).

% ---- Scenario: one landing episode ---------------------------------------
L.scenario.duration = 25;                 % s, time limit of the policy phase
L.scenario.warmup = 0.6;                  % s of hover before the policy starts,
                                          % so the estimators have settled
L.scenario.height = [4 7];                % initial height above the pad (m)
L.scenario.offsetFraction = 0.6;          % initial horizontal offset as a fraction
                                          % of the camera half-footprint at that height
L.scenario.relativeSpeed = 0.6;           % largest initial horizontal speed
                                          % relative to the platform (m/s)
L.scenario.padSpeed = [0 1.0];            % platform speed (m/s); heading is random
                                          % and fixed during an episode
L.scenario.padSwayAmplitude = [0 0.4];    % sinusoidal sway on each axis (m)
L.scenario.padSwayFrequency = [0.3 0.8];  % rad/s
L.scenario.outageProbability = 0.25;      % chance that an episode has an image outage
L.scenario.outageDuration = [0.2 0.8];    % s without received images
L.scenario.outageStart = [1 L.scenario.duration-3];   % s after the policy starts
L.scenario.maxRange = 12;                 % horizontal distance (m) and ...
L.scenario.maxHeight = 14;                % ... height (m) at which the episode ends as "lost"

% ---- Landing pad and touchdown --------------------------------------------
L.pad.height = 0.25;                      % pad surface above the ground (m)
L.pad.halfSize = 0.60;                    % square pad, half side (m)
L.pad.markerSize = 0.40;                  % ArUco marker side (m), centred on the pad
L.pad.contactHeight = 0.12;               % body origin above the surface at touchdown (m)
% A touchdown on the pad is a success when all four hold at first contact.
L.contact.position = 0.50;                % horizontal offset from the pad centre (m)
L.contact.horizontalSpeed = 0.45;         % horizontal speed relative to the pad (m/s)
L.contact.sinkRate = 0.60;                % sink rate relative to the pad (m/s)
L.contact.tilt = deg2rad(10);             % vehicle tilt (rad)

% ---- Downward marker camera (sensor_msgs/Image + CameraInfo) ---------------
L.camera.rate = cfg.sensor.cameraRate;    % Hz
L.camera.width = 640;
L.camera.height = 480;
L.camera.hfov = deg2rad(90);
L.camera.fx = (L.camera.width/2)/tan(L.camera.hfov/2);
L.camera.fy = L.camera.fx;                % square pixels: VFOV = 73.74 deg
L.camera.cx = (L.camera.width-1)/2;
L.camera.cy = (L.camera.height-1)/2;
L.camera.R_CB = diag([1 -1 -1]);          % base_link (FLU) -> optical, nadir mount
L.camera.t_BC = [0;0;-0.05];              % camera centre in base_link (m)
L.camera.zNear = 0.05;                    % m, nearer points are not projected
L.camera.latency = 0.05;                  % s from capture to the processed result
L.camera.frameDropProbability = 0.01;     % a frame is not received
L.camera.pixelNoise = 1.0;                % px, marker corner localisation
L.camera.minSidePx = 8;                   % marker side below which it is never detected
L.camera.fullSidePx = 24;                 % ... and above which detection is certain in good weather
L.camera.pnpMinSidePx = 14;               % smaller markers do not give a usable PnP pose
L.camera.pnpFailProbability = 0.02;
L.camera.syncFailProbability = 0.005;     % no transform for the capture time
L.camera.outlierProbability = 0.01;       % gross PnP error, meant for the tracker gate
L.camera.outlierMagnitude = 1.5;          % m
L.camera.attitudeSigma = deg2rad(1.5);    % attitude uncertainty in the measurement covariance

% ---- Pad tracking filter ---------------------------------------------------
L.tracker.accelNoise = [0.6;0.6;0.1];     % m/s^2, constant-velocity model of the pad
L.tracker.navPositionSigma = 0.05;        % m, own-position error carried by a measurement
L.tracker.initVelocitySigma = 1.5;        % m/s
L.tracker.gate = 16.27;                   % chi-square(3) 0.999: larger NIS is rejected
L.tracker.maxAge = 2.0;                   % s since the last accepted measurement
L.tracker.maxPositionSigma = 1.5;         % m

% ---- Own navigation (px4_msgs/VehicleLocalPosition, VehicleAttitude) -------
L.nav.rate = 50;                          % Hz, navigation samples kept for the policy
L.nav.historyLength = 0.6;                % s of samples kept for capture-time alignment
L.nav.maxAge = 0.10;                      % s, older samples are not valid
L.nav.eph = 2.0;                          % horizontal position 1-sigma limit (m)
L.nav.epv = 2.0;                          % vertical position
L.nav.evh = 1.0;                          % horizontal velocity (m/s)
L.nav.evv = 1.0;                          % vertical velocity

% ---- Policy observation: scales of B(x;s) = x/(|x|+s) -----------------------
L.obs.positionScale = 3.0;                % m
L.obs.heightScale = 3.0;                  % m
L.obs.relativeVelocityScale = 1.0;        % m/s
L.obs.uavVelocityScale = 2.0;             % m/s
L.obs.verticalVelocityScale = 1.0;        % m/s
L.obs.tiltScale = 0.2;                    % rad
L.obs.tiltRateScale = 1.0;                % rad/s
L.obs.yawScale = 0.5;                     % rad
L.obs.yawRateScale = 1.0;                 % rad/s
L.obs.ageScale = 0.5;                     % s: age/(age+scale), 1 when there is no stamp
% Fixed operations inside the graph (computed from the observation).
L.obs.imageScale = 0.5;                   % normalised image coordinate (1 = image border)
L.obs.imageRateScale = 1.0;               % 1/s

% ---- Policy networks -------------------------------------------------------
% actor "ontology":     node and relation MLPs wired by the landing ontology;
%                       the control nodes output the action mean. No other
%                       operation (no gate, no fixed action rule, no head).
%       "semantic_mlp": one MLP on the same 44 graph inputs.
%       "mlp":          one MLP on the 26-D observation.
L.policy.actor = "ontology";
L.policy.sharePlanes = true;              % X- and Y-plane modules share parameters
L.policy.featureDim = 4;                  % output width of the node and relation MLPs
                                          % (a control node outputs 1: its action mean)
L.policy.primitiveHidden = 8;             % hidden width of observation-node MLPs
L.policy.situationHidden = 16;            % ... of situation and control nodes
L.policy.edgeHidden = 8;                  % ... of relation MLPs
% The plain MLP actors are not smaller than the ontology actor (4,329
% parameters): "mlp" has 4,736 and "semantic_mlp" 4,662.
L.policy.mlpHidden = [55 55];
L.policy.semanticHidden = [48 48];
L.policy.criticHidden = [64 64];          % critic: MLP on the 26-D observation
L.policy.initLogStd = log(0.5);           % state-independent, latent (pre-tanh) space
L.policy.minLogStd = log(0.05);
L.policy.maxLogStd = log(1.0);
L.policy.yawHoldGain = 0.8;               % yaw is held by a fixed loop, not by the policy

% ---- PPO --------------------------------------------------------------------
L.ppo.iterations = 60;
L.ppo.stepsPerIteration = 8192;           % control steps collected per iteration (at least)
L.ppo.episodesPerBatch = 16;              % episodes are collected in parallel batches of this size
L.ppo.gamma = 0.99;
L.ppo.lambda = 0.95;
L.ppo.clip = 0.2;
L.ppo.epochs = 5;
L.ppo.miniBatch = 1024;
L.ppo.actorLearnRate = 3e-4;
L.ppo.criticLearnRate = 1e-3;
L.ppo.entropyWeight = 1e-3;
L.ppo.maxGradNorm = 1.0;
L.ppo.valueScale = 10;                    % the critic learns return/valueScale
L.ppo.targetKL = 0.03;                    % stop the actor epochs of an iteration above 1.5x
L.ppo.evalEvery = 5;                      % iterations between validation runs
L.ppo.evalEpisodes = 48;
L.ppo.seed = 1;
L.ppo.parallel = "auto";                  % "auto" | "threads" | "processes" | "off"
L.ppo.workers = 8;                       % upper limit of the pool size
L.ppo.minFreeMemoryGB = 1.5;             % with less free physical memory no pool is
                                         % started and episodes are collected serially
                                         % (a pool worked at 1.3 GB free; the session
                                         % that crashed had under 1 GB)

% ---- Comparison of the proposed actor with an ordinary PPO policy ------------
% The proposed actor is cfg.landing.policy.actor. The baseline is trained
% with the same task, reward, critic and PPO settings, and differs only in
% the actor: "mlp" is one MLP on the 26-D observation, no graph.
% Both are flown on the same episodes under the conditions listed in
% uavrl.landing.comparisonConditions.
L.comparison.baseline = "mlp";
L.comparison.episodes = 100;              % per condition and controller

% ---- Reward (from simulator truth; not available to the policy) ------------
% Progress is the decrease of d + he, with d the horizontal distance to the
% pad centre and he = max(h, funnelSlope*max(0,d-funnelRadius)) the height
% that still counts: descending below the funnel earns nothing until the
% vehicle is closer to the pad axis.
L.reward.distance = 1.0;
L.reward.height = 1.0;
L.reward.funnelSlope = 1.5;
L.reward.funnelRadius = 0.3;
L.reward.time = 0.02;                     % per control step
L.reward.control = 0.02;                  % times the mean squared normalised action
L.reward.actionRate = 0.2;                % times the mean squared change of the
                                          % normalised action since the last step
L.reward.relativeSpeed = 0.05;            % horizontal speed mismatch close to the pad
L.reward.relativeSpeedRef = 1.0;          % m/s
L.reward.nearHeight = 1.0;                % m, e-folding height of that term
L.reward.sinkExcess = 0.3;                % per m/s above the allowed sink rate
L.reward.sinkAllowed = [0.35 0.5];        % allowed sink rate = a + b*h (m/s)
L.reward.outOfView = 0.03;                % marker centre outside the image
L.reward.viewMinHeight = 0.6;             % ... counted only above this height (m)
L.reward.success = 10;
L.reward.precision = 3;                   % extra for a centred touchdown
L.reward.unsafeBase = 2;                  % touchdown on the pad outside the tolerances:
L.reward.unsafeScale = 6;                 % base - scale*min(1, worst excess ratio - 1)
L.reward.groundContact = 8;               % penalty: ground beside the pad
L.reward.lost = 8;                        % penalty: left the task volume
end

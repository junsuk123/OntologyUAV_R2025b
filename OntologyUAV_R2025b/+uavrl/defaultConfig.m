function cfg = defaultConfig
% Default parameters are generic small-quadrotor assumptions, not a
% calibrated representation of a specific commercial airframe.
cfg.sim.dt = 0.01;
cfg.sim.controlDt = 0.10;
cfg.sim.duration = 35;
cfg.sim.maxControlSteps = round(cfg.sim.duration/cfg.sim.controlDt);
cfg.sim.seed = 17;
% Sink rate at ground contact above which an episode ends as "ground_impact"
% instead of being eligible for landing success.
cfg.sim.maxTouchdownSpeed = 1.0;
cfg.gravity = 9.80665;

% Mission: inspect every point in world.frontiers (createWorld), then land on
% the moving pad. A landing counts only once all points have been inspected.
% name: identifies the mission. It is saved with a trained router, so that a
%   router trained on another mission is reported when it is loaded.
% inspectRadius (m): a point is inspected once the vehicle's true position
%   has been within this 3-D distance of it.
% inspectBonus: router reward for each newly inspected point.
cfg.mission.name = "inspect-then-land";
cfg.mission.inspectRadius = 1.5;
cfg.mission.inspectBonus = 15;

cfg.vehicle.mass = 1.60;
cfg.vehicle.J = diag([0.030 0.030 0.052]);
cfg.vehicle.arm = 0.23;
cfg.vehicle.kYaw = 0.018;
cfg.vehicle.maxRotorThrust = 8.5;
cfg.vehicle.motorTau = 0.045;
cfg.vehicle.drag = [0.22;0.22;0.30];
cfg.vehicle.KpAtt = [7.5;7.5;3.5];
cfg.vehicle.KdAtt = [0.85;0.85;0.50];
cfg.vehicle.maxTilt = deg2rad(32);
cfg.vehicle.maxSpeed = 9;
cfg.vehicle.maxRate = 4.0;

cfg.control.actionScale = [3.0;3.0;2.2;1.2];
cfg.control.substeps = round(cfg.sim.controlDt/cfg.sim.dt);

cfg.sensor.imuRate = 100;
cfg.sensor.gpsRate = 5;
cfg.sensor.cameraRate = 20;
cfg.sensor.lidarRate = 10;
cfg.sensor.baroRate = 20;
cfg.sensor.magRate = 50;
cfg.sensor.uwbRate = 10;
cfg.sensor.accNoise = 0.055;
cfg.sensor.gyroNoise = deg2rad(0.035);
cfg.sensor.accBiasRW = 0.0015;
cfg.sensor.gyroBiasRW = deg2rad(0.006);
cfg.sensor.gpsSigma = [0.55;0.55;0.95];
cfg.sensor.gpsVelSigma = [0.12;0.12;0.18];
cfg.sensor.baroSigma = 0.18;
cfg.sensor.magSigma = deg2rad(2.0);
cfg.sensor.lidarSigma = 0.025;
cfg.sensor.lidarRays = 48;
cfg.sensor.lidarMaxRange = 55;
cfg.sensor.cameraFOV = deg2rad(92);
cfg.sensor.cameraMaxRange = 45;
cfg.sensor.uwbSigma = 0.08;

cfg.env.weather.fog = 0.08;
cfg.env.weather.rain = 0.03;
cfg.env.weather.light = 0.88;
cfg.env.weather.windMean = [0.9;0.25;0.0];
cfg.env.weather.turbulence = 0.28;
cfg.env.weather.gnssBlock = 0.05;

cfg.estimator.accelNoise = 0.12;
cfg.estimator.gpsUpdate = true;
cfg.estimator.baroUpdate = true;
% Complementary attitude filter. attitudeAlpha is the per-sample gyro weight
% (0.998 at 100 Hz = 5 s levelling time constant, 10 s for the 50 Hz
% magnetometer). levelGate (m/s^2) skips accelerometer levelling while
% | |specific force| - g | exceeds it, i.e. while the vehicle is manoeuvring.
% Chosen by sweep: 0.985 with no gate gave ~11 deg RMS roll/pitch error on the
% baseline mission, these values give ~2 deg.
cfg.estimator.attitudeAlpha = 0.998;
cfg.estimator.levelGate = 0.25;

cfg.learning.skillObservationDim = 24;
% Low-level skills used under the router, in router training and in missions.
% "baseline": the deterministic controllers in skillController.m.
% "ppo":      the agents in models/skillAgents.mat (run train_skill_agents).
% The baseline controllers can fly the mission (rule-based routing lands
% 10/10), whereas with the default training budget the PPO agents do not
% learn to fly. The same setting must be used to train and to evaluate.
cfg.learning.skillSource = "baseline";
cfg.training.skillEpisodes = 80;
cfg.training.stepsPerEpisode = 300;
cfg.training.experienceHorizon = 512;
cfg.training.miniBatchSize = 128;
cfg.training.numEpoch = 3;
cfg.training.gamma = 0.99;
cfg.training.gaeLambda = 0.95;
cfg.training.routerEpisodes = 120;
cfg.training.routerEpochs = 3;
cfg.training.routerMiniBatch = 64;
cfg.training.routerLearnRate = 2e-4;

cfg.router.hiddenDim = 20;
% R-GAT graph options, read by buildOntology. A router trained with one
% setting cannot be used with another (rgatForward reports the mismatch).
% attentionScope "across": one softmax per node over all incoming relations.
%                "within": one softmax per relation; with this ontology
%                almost every weight is then fixed at 1 and cannot learn.
% inverseRelations: also pass messages against each relation's direction.
% valueReadout "global": value head reads the UAV node plus the mean of all
%              node embeddings, so the critic sees every node.
%              "uav": UAV node only (it reaches just its 2-hop neighbourhood).
% Original behaviour: attentionScope="within", inverseRelations=false,
% valueReadout="uav".
cfg.router.attentionScope = "across";
cfg.router.inverseRelations = true;
cfg.router.valueReadout = "global";
% fixedPolicy 0: route normally (trained router, or the rule-based router).
%             1-6: always select that skill (uavrl.skillNames order), for
%             single-skill baselines.
cfg.router.fixedPolicy = 0;
% Obstacle clearance (m) below which the rule-based router selects
% obstacleAvoid whatever the mission phase.
cfg.router.ruleAvoidDistance = 1.2;
cfg.router.temperature = 1.0;
cfg.router.sampleAction = false;
cfg.router.computeUncertainty = false;
cfg.router.useConfidenceGate = false;
cfg.router.confidenceThreshold = 0.90;
cfg.router.entropyWeight = 0.01;
cfg.router.valueWeight = 0.5;
cfg.router.clip = 0.2;

cfg.visual.show = true;
cfg.visual.animate = false;

% Moving-platform landing with the ontology-structured modular policy
% (package +uavrl/+landing). Its parameters are in uavrl.landing.defaultConfig.
cfg.landing = uavrl.landing.defaultConfig(cfg);
end

% One landing episode with figures.
% Uses the trained policy of cfg.landing.policy.actor from models/ when there
% is one, otherwise the hand-written reference controller.
clearvars -except lastLandingLog;
clc;

cfg = uavrl.defaultConfig();
[policy,file] = uavrl.landing.loadPolicy(cfg);
if isempty(policy)
    policy = struct("type","reference");
    fprintf("No trained policy (%s). Using the reference controller.\n",file);
else
    fprintf("Loaded the ""%s"" policy from %s (iteration %d).\n",policy.type,file,policy.iteration);
end

[traj,logData] = uavrl.landing.runEpisode(cfg,policy,cfg.sim.seed,true);

fprintf("\nOutcome: %s after %.1f s, return %.2f\n",traj.reason,traj.steps*cfg.sim.controlDt,traj.return);
if isfield(traj.touch,"position")
    fprintf("Touchdown: offset %.2f m, horizontal speed %.2f m/s, sink rate %.2f m/s, tilt %.1f deg\n", ...
        traj.touch.position,traj.touch.horizontalSpeed,traj.touch.sinkRate,rad2deg(traj.touch.tilt));
end
uavrl.landing.visualize(logData,cfg);

if ~isfolder("results"), mkdir("results"); end
save(fullfile("results","latestLanding.mat"),"logData","traj","cfg");
lastLandingLog = logData;
assignin("base","lastLandingLog",lastLandingLog);

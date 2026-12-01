function C = comparisonConditions(cfg)
% Evaluation conditions for comparing trained landing policies.
%   C(i).name         short identifier
%   C(i).description  what differs from the training distribution
%   C(i).cfg          the configuration to fly the episodes with
% "nominal" is the training distribution. The others each move one group of
% scenario factors outside the range the policies were trained on; "combined"
% moves all of them. Policies are not retrained for any of these.
% None of them changes what the policy input means (observation scales,
% camera geometry, touchdown tolerances stay as trained).
C=struct("name","nominal","description","training distribution","cfg",cfg);

fast=cfg;
fast.landing.scenario.padSpeed=[1.0 1.8];
fast.landing.scenario.padSwayAmplitude=[0.4 0.8];
C(end+1)=struct("name","fast_platform", ...
    "description","platform speed 1.0-1.8 m/s (trained 0-1.0), sway 0.4-0.8 m (trained 0-0.4)","cfg",fast);

outage=cfg;
outage.landing.scenario.outageProbability=1;
outage.landing.scenario.outageDuration=[1.0 2.0];
outage.landing.scenario.outageStart=[0.5 3.0];
C(end+1)=struct("name","long_outage", ...
    "description","every episode loses the image for 1-2 s during the approach (trained: 25 % of episodes, 0.2-0.8 s, any time)","cfg",outage);

noisy=cfg;
noisy.landing.camera.pixelNoise=3*cfg.landing.camera.pixelNoise;
noisy.landing.camera.outlierProbability=0.05;
noisy.landing.camera.pnpFailProbability=0.10;
noisy.landing.camera.frameDropProbability=0.10;
C(end+1)=struct("name","noisy_vision", ...
    "description","PnP noise x3, outliers 5 %, PnP failures 10 %, lost frames 10 % (trained 1 %, 2 %, 1 %)","cfg",noisy);

windy=cfg;
windy.env.weather.windMean=[2.5;1.0;0];
windy.env.weather.turbulence=0.7;
C(end+1)=struct("name","strong_wind", ...
    "description","mean wind 2.7 m/s, turbulence 0.7 (trained 0.9 m/s, 0.28)","cfg",windy);

combined=fast;
combined.landing.scenario.outageProbability=outage.landing.scenario.outageProbability;
combined.landing.scenario.outageDuration=outage.landing.scenario.outageDuration;
combined.landing.scenario.outageStart=outage.landing.scenario.outageStart;
combined.landing.camera=noisy.landing.camera;
combined.env.weather=windy.env.weather;
C(end+1)=struct("name","combined","description","all four at once","cfg",combined);
end

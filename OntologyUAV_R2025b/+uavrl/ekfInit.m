function est = ekfInit(state,cfg)
est.x=[state.p;state.v]+[0.4*randn(3,1);0.15*randn(3,1)];
est.P=diag([0.8 0.8 1.2 0.25 0.25 0.35].^2);
est.euler=state.euler+deg2rad([2;2;4]).*randn(3,1);
est.accWorld=zeros(3,1);
est.lastGPSAge=0;
est.lastBaroAge=0;
end

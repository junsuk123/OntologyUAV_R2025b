function [loss,gradients] = criticLoss(C,obs,target)
% Squared error of the critic on normalised return targets (call through
% dlfeval). The critic is a separate network: this loss does not touch the actor.
v=uavrl.landing.criticForward(C,obs);
loss=mean((v-target).^2);
gradients=dlgradient(loss,C);
end

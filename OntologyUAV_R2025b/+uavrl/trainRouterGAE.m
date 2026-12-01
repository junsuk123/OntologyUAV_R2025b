function [adv,ret]=trainRouterGAE(reward,value,done,gamma,lambda)
n=numel(reward); adv=zeros(1,n); gae=0; nextV=0;
for t=n:-1:1
    nt=1-double(done(t));
    delta=reward(t)+gamma*nextV*nt-value(t);
    gae=delta+gamma*lambda*nt*gae;
    adv(t)=gae;
    nextV=value(t);
end
ret=adv+value;
end

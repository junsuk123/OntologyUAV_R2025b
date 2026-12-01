function [loss,gradients] = routerLoss(params,batch,O,cfg)
B=numel(batch.action);
logp=cell(1,B); values=cell(1,B); ent=cell(1,B);
for i=1:B
    [logits,v]=uavrl.rgatForward(params,dlarray(single(batch.X{i})),O);
    z=logits-max(logits,[],2);
    pp=exp(z); pp=pp/(sum(pp,2)+1e-8);
    logp{i}=log(pp(batch.action(i))+1e-8);
    values{i}=v;
    ent{i}=-sum(pp.*log(pp+1e-8));
end
logp=cat(2,logp{:});
values=cat(2,values{:});
entropy=cat(2,ent{:});
oldLogp=dlarray(single(batch.oldLogp));
adv=dlarray(single(batch.advantage));
ret=dlarray(single(batch.returns));
ratio=exp(logp-oldLogp);
s1=ratio.*adv;
s2=max(1-cfg.router.clip,min(1+cfg.router.clip,ratio)).*adv;
policyLoss=-mean(min(s1,s2));
valueLoss=mean((values-ret).^2);
entropyBonus=mean(entropy);
loss=policyLoss+cfg.router.valueWeight*valueLoss-cfg.router.entropyWeight*entropyBonus;
gradients=dlgradient(loss,params);
end

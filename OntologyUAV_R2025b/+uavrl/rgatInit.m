function p = rgatInit(cfg,O)
% Two-layer relation-aware graph attention network as a differentiable model function.
rng(cfg.sim.seed+333,"twister");
F=12; H=cfg.router.hiddenDim; R=numel(O.relations); K=numel(O.policyNodeIdx);
p.Wself1=dlarray(single(0.08*randn(H,F)));
p.Wrel1=cell(R,1); p.aSrc1=cell(R,1); p.aDst1=cell(R,1);
p.Wself2=dlarray(single(0.06*randn(H,H)));
p.Wrel2=cell(R,1); p.aSrc2=cell(R,1); p.aDst2=cell(R,1);
for r=1:R
    p.Wrel1{r}=dlarray(single(0.08*randn(H,F)));
    p.aSrc1{r}=dlarray(single(0.05*randn(H,1)));
    p.aDst1{r}=dlarray(single(0.05*randn(H,1)));
    p.Wrel2{r}=dlarray(single(0.06*randn(H,H)));
    p.aSrc2{r}=dlarray(single(0.05*randn(H,1)));
    p.aDst2{r}=dlarray(single(0.05*randn(H,1)));
end
p.WPolicy=dlarray(single(0.05*randn(1,H)));
p.bPolicy=dlarray(single(zeros(1,K)));
p.WValue=dlarray(single(0.05*randn(1,H)));
p.bValue=dlarray(single(0));
% Graph-level term of the value head (see rgatForward). Created last so the
% random draws of every other parameter are the same with or without it.
if cfg.router.valueReadout=="global"
    p.WValueGlobal=dlarray(single(0.05*randn(1,H)));
end
end

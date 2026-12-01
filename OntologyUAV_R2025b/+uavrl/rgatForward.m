function [logits,value,H] = rgatForward(p,X,O)
% X: feature x node. A_r(dst,src)=1.
if ~isa(X,"dlarray"), X=dlarray(single(X)); end
if numel(p.Wrel1)~=numel(O.A)
    error("uavrl:rgatForward:relationMismatch", ...
        "Router parameters were created for %d relations but the ontology has %d. "+ ...
        "Re-run train_router_rgat (or rgatInit) with the current cfg.router settings.", ...
        numel(p.Wrel1),numel(O.A));
end
across=~isfield(O,"attentionScope") || O.attentionScope=="across";
H=graphLayer(p,X,O.A,1,across);
H=graphLayer(p,H,O.A,2,across);
policyH=H(:,O.policyNodeIdx);
logits=p.WPolicy*policyH+p.bPolicy;
value=p.WValue*H(:,O.uavNodeIdx)+p.bValue;
if isfield(p,"WValueGlobal")
    % The state value belongs to the whole situation, not to one node: add
    % the mean embedding of all nodes. The UAV node alone only reaches its
    % 2-hop neighbourhood, which leaves out Mission and Policy_Hover.
    value=value+p.WValueGlobal*mean(H,2);
end
end

function Hout=graphLayer(p,H,A,layerNo,across)
if layerNo==1
    Wself=p.Wself1; Wr=p.Wrel1; as=p.aSrc1; ad=p.aDst1;
else
    Wself=p.Wself2; Wr=p.Wrel2; as=p.aSrc2; ad=p.aDst2;
end
R=numel(A); N=size(H,2);
Z=cell(R,1); E=cell(R,1);
for r=1:R
    Z{r}=Wr{r}*H;
    e=(ad{r}'*Z{r})'+as{r}'*Z{r};              % e(dst,src)
    e=max(e,0)+0.01*min(e,0);                  % leaky ReLU
    E{r}=e+(1-dlarray(single(A{r})))*(-1e4);   % mask non-edges
end
Hout=Wself*H;
if across
    % Across-relation attention (ARGAT): one softmax per destination node
    % over all of its incoming edges, whatever their relation. The weights
    % of different relations compete, so they depend on the node features.
    % A per-relation softmax is constant (=1) wherever a node has a single
    % neighbour in that relation, which is almost everywhere in this graph.
    alpha=rowSoftmax(cat(2,E{:}));
    alpha=alpha.*dlarray(single(sum(cat(2,A{:}),2)>0));
    for r=1:R
        Hout=Hout+Z{r}*alpha(:,(r-1)*N+(1:N))';
    end
else
    % Within-relation attention (WIRGAT): softmax inside each relation.
    for r=1:R
        alpha=rowSoftmax(E{r}).*dlarray(single(sum(A{r},2)>0));
        Hout=Hout+Z{r}*alpha';
    end
end
Hout=tanh(Hout);
end

function alpha=rowSoftmax(E)
E=E-max(E,[],2);
alpha=exp(E);
alpha=alpha./(sum(alpha,2)+1e-8);
end

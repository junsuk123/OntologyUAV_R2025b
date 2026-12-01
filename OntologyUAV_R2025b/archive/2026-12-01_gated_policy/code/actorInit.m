function A = actorInit(cfg,O)
% Parameters of the actor, as plain numeric arrays (see actorForward).
%   "ontology"      A.node.<key>, A.edge.<key>, A.head.<key>: one MLP each
%                   (W1,b1,W2,b2: linear - tanh - linear)
%   "semantic_mlp"  A.mlp on the 44 graph inputs
%   "mlp"           A.mlp on the 26-D observation
% A.logStd is the state-independent log standard deviation of the latent
% (pre-tanh) action. Uses the current random generator.
P=cfg.landing.policy;
d=O.featureDim;
switch O.actor
    case "ontology"
        A.node=struct(); A.edge=struct(); A.head=struct();
        for i=1:numel(O.node)
            nd=O.node(i);
            if ~isfield(A.node,nd.key)
                A.node.(nd.key)=mlpInit(nd.inputDim,nd.hidden,d,1);
            else
                assert(size(A.node.(nd.key).W1,2)==nd.inputDim, ...
                    "Nodes sharing the parameter set %s have different inputs.",nd.key);
            end
        end
        for j=1:numel(O.edge)
            if ~isfield(A.edge,O.edge(j).key)
                A.edge.(O.edge(j).key)=mlpInit(d,P.edgeHidden,d,1);
            end
        end
        % Action components start near zero, so the first policy mean is a
        % hover: the two horizontal components of a plane cancel, and the hold
        % bias cancels gate*descend = sigmoid(0)*softplus(0).
        keys=unique(string(struct2cell(O.headKey)))';
        for k=keys
            A.head.(k)=mlpInit(d,P.headHidden,1,0.1);
        end
        A.head.hold=mlpInit(d,P.headHidden,1,0.1);
        A.head.hold.b2=0.5*log(2);
        A.head.descend=mlpInit(d,P.headHidden,1,0.1);
        A.head.gate=mlpInit(d,P.headHidden,1,0.1);
    case "semantic_mlp"
        A.mlp=deepInit([O.graphInputDim,P.semanticHidden,3]);
    case "mlp"
        A.mlp=deepInit([O.observationDim,P.mlpHidden,3]);
    otherwise
        error("cfg.landing.policy.actor must be ""ontology"", ""semantic_mlp"" or ""mlp"".");
end
A.logStd=P.initLogStd*ones(3,1);
end

function p = mlpInit(nIn,nHidden,nOut,outGain)
p.W1=randn(nHidden,nIn)/sqrt(nIn);
p.b1=zeros(nHidden,1);
p.W2=outGain*randn(nOut,nHidden)/sqrt(nHidden);
p.b2=zeros(nOut,1);
end

function p = deepInit(sizes)
n=numel(sizes)-1;
p.W=cell(1,n); p.b=cell(1,n);
for i=1:n
    gain=1; if i==n, gain=0.1; end
    p.W{i}=gain*randn(sizes(i+1),sizes(i))/sqrt(sizes(i));
    p.b{i}=zeros(sizes(i+1),1);
end
end

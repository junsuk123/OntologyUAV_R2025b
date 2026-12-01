function A = actorInit(cfg,O)
% Parameters of the actor, as plain numeric arrays (see actorForward).
%   "ontology"      A.node.<key>, A.edge.<key>: one MLP each
%                   (W1,b1,W2,b2: linear - tanh - linear)
%   "semantic_mlp"  A.mlp on the 44 graph inputs
%   "mlp"           A.mlp on the 26-D observation
% A.logStd is the state-independent log standard deviation of the latent
% (pre-tanh) action. Uses the current random generator.
P=cfg.landing.policy;
d=O.featureDim;
switch O.actor
    case "ontology"
        A.node=struct(); A.edge=struct();
        for i=1:numel(O.node)
            nd=O.node(i);
            % A control node outputs an action mean. Its output layer starts
            % small, so the first policy mean is close to zero (a hover),
            % like the last layer of the plain MLP actors.
            gain=1; if any(O.actionNodes==i), gain=0.1; end
            if ~isfield(A.node,nd.key)
                A.node.(nd.key)=mlpInit(nd.inputDim,nd.hidden,nd.outputDim,gain);
            else
                assert(isequal(size(A.node.(nd.key).W1,2),nd.inputDim) && ...
                    isequal(size(A.node.(nd.key).W2,1),nd.outputDim), ...
                    "Nodes sharing the parameter set %s have different sizes.",nd.key);
            end
        end
        for j=1:numel(O.edge)
            if ~isfield(A.edge,O.edge(j).key)
                A.edge.(O.edge(j).key)=mlpInit(O.node(O.edge(j).src).outputDim,P.edgeHidden,d,1);
            end
        end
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

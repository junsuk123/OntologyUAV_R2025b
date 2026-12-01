function [mu,aux] = actorForward(A,in,O)
% Mean of the latent (pre-tanh) action, one column per sample.
%   in   graph inputs (44xB, uavrl.landing.graphInputs) for the "ontology"
%        and "semantic_mlp" actors, observations (26xB) for "mlp"
% Works on numeric arrays and on dlarrays.
%
% "ontology": the policy is the composition the ontology prescribes.
%   message of relation i->j   m_ij = g_ij(h_i)                 (edge MLP)
%   node j                     h_j  = f_j([x_j; m_ij ...])      (node MLP)
% in the order of the DAG, so a node only ever sees its own inputs and the
% nodes the ontology connects to it. The action is put together by fixed
% rules; the MLPs only supply magnitudes:
%   mu_x = q_x+ - q_x-,  mu_y = q_y+ - q_y-          q = softplus(.) >= 0
%   mu_z = hold - E*q_descend                        E = sigmoid(.) in (0,1)
% with q_p+- from HorizontalControl_p, hold and q_descend from
% VerticalControl and the gate E from DescentSuitability. ENU: up is positive.
%
% aux (optional): the action components and the node features.
if O.actor~="ontology"
    h=in;
    n=numel(A.mlp.W);
    for i=1:n-1
        h=tanh(A.mlp.W{i}*h+A.mlp.b{i});
    end
    mu=A.mlp.W{n}*h+A.mlp.b{n};
    aux=struct();
    return
end

n=numel(O.nodeKey);
h=cell(1,n);
for i=1:n
    rows=O.nodeRows{i};
    first=true;
    if ~isempty(rows)
        x=in(rows,:);
        first=false;
    end
    for j=O.nodeIn{i}
        m=mlp(A.edge.(O.edgeKey{j}),h{O.edgeSrc(j)});
        if first, x=m; first=false; else, x=[x;m]; end %#ok<AGROW>
    end
    h{i}=mlp(A.node.(O.nodeKey{i}),x);
end

K=O.headKey; I=O.index;
qxp=softplus(mlp(A.head.(K.xPositive),h{I.Lx}));
qxn=softplus(mlp(A.head.(K.xNegative),h{I.Lx}));
qyp=softplus(mlp(A.head.(K.yPositive),h{I.Ly}));
qyn=softplus(mlp(A.head.(K.yNegative),h{I.Ly}));
hover=mlp(A.head.hold,h{I.D});
qd=softplus(mlp(A.head.descend,h{I.D}));
gate=sigmoid(mlp(A.head.gate,h{I.E}));
mu=[qxp-qxn;qyp-qyn;hover-gate.*qd];
if nargout>1
    aux.components=[qxp;qxn;qyp;qyn;hover;gate;qd];
    aux.componentNames=["q_x+","q_x-","q_y+","q_y-","hold","E","q_descend"];
    aux.nodeFeatures=h;
end
end

function y = mlp(p,x)
y=p.W2*tanh(p.W1*x+p.b1)+p.b2;
end

function y = softplus(x)
y=max(x,0)+log(1+exp(-abs(x)));
end

function y = sigmoid(x)
y=1./(1+exp(-x));
end
